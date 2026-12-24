// UDP streaming: extends reference/image_server.cpp with an image_id header field.
//
// Each frame is fragmented into UDP packets: 24-byte header + up to 1400-byte payload (avoids IP fragmentation):
//   offset  0  uint64  frame_id       Per-stream frame sequence number starting at 0
//   offset  8  uint32  total_packets  Total packets in this frame
//   offset 12  uint32  packet_index   Zero-based packet index within this frame
//   offset 16  uint32  payload_len    Payload byte length of this packet
//   offset 20  uint8   image_id       Image identifier, see include/image_id.h
//   offset 21  uint8   encoding       0: raw payload format, 1: Zstd (depth only)
//   offset 22  uint8   reserved[2]    Reserved, always 0
//   offset 24  payload
// All fields are little-endian.
//
// Payload format by image_id:
//   0x01 / 0x02 / 0x04  JPEG
//   0x03 / 0x05         Depth Z16 (little-endian uint16, row-major, W*H*2 bytes), optional lossless Zstd
//
// Defaults to subnet broadcast so any LAN host listening on the port can subscribe.
#pragma once

#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/uio.h>

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "image_wire.h"

namespace nxis {

class UdpSender {
public:
    static constexpr uint32_t kHeaderSize = 24;
    static constexpr uint32_t kMaxPayload = 1400;

    UdpSender() = default;
    ~UdpSender() { close(); }
    UdpSender(const UdpSender&) = delete;
    UdpSender& operator=(const UdpSender&) = delete;

    // Each target is "IP", "IP:port", or "auto".
    //   - IP may be broadcast (e.g. 192.168.123.255), unicast, or multicast;
    //   - "auto" broadcasts to all physical NIC subnets (periodically re-enumerated for late-up NICs).
    // Targets without a port use defaultPort.
    // When fixedTargetsOnLink is true, fixed targets use MSG_DONTROUTE so unconfigured links fail
    // immediately instead of routing over the default gateway (e.g. WiFi).
    // Use fixedTargetsOnLink only for known on-link broadcast targets (e.g. built-in default).
    bool open(const std::vector<std::string>& targets, uint16_t defaultPort, bool fixedTargetsOnLink, std::string& err);
    void close();

    // Send one frame with imageId and per-stream frameId in every packet header.
    // Returns true if all packets for all targets were handed to the kernel.
    // Each target uses its own non-blocking socket:
    //   - Temporary link outage: fails this frame (returns false) and retries on the next frame;
    //   - Sends in batches of 64 packets, waiting for the kernel send queue to drop below 64 KB
    //     between batches (~155 KB max in flight). Receivers should still raise net.core.rmem_max.
    //     (Applies only to real NICs; loopback does not account in-flight bytes.)
    //   - Slow link: waits within the frame budget (100 ms + 1 ms/KB) until the whole frame is queued,
    //     letting intermediate frames drop cleanly so receivers see complete frames at lower FPS;
    //   - Budget exceeded: drops remaining packets and returns false.
    // Not thread-safe: use one UdpSender instance per output stream.
    bool sendFrame(uint8_t imageId, uint64_t frameId, const uint8_t* data, size_t size,
                   uint8_t encoding = wire::kUncompressed);

    // Format active target addresses for logging.
    std::string describeTargets() const;

private:
    struct Target {
        sockaddr_in addr;
        int fd = -1;
        bool onLink = false;  // Send with MSG_DONTROUTE
    };

    bool openTarget(Target& t, std::string& err);
    static void closeTargets(std::vector<Target>& v);
    void refreshAutoTargets(bool force);
    bool sendToTarget(Target& t, size_t packetCount, size_t frameBytes);
    void reportProblem(const Target& t, const char* what);

    uint16_t defaultPort_ = 0;
    bool autoMode_ = false;
    bool opened_ = false;
    std::vector<Target> fixedTargets_;
    std::vector<Target> autoTargets_;
    int64_t lastAutoRefreshNs_ = 0;
    bool autoEmptyLogged_ = false;

    // Reused send buffers to avoid allocations in steady state.
    std::vector<uint8_t> headers_;
    std::vector<iovec> iov_;
    std::vector<mmsghdr> msgs_;

    int64_t lastProblemLogNs_ = 0;
    uint64_t problemsSinceLog_ = 0;
};

}  // namespace nxis
