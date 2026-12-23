// UDP test receiver for image_server streams.
//
// Listens on a UDP port and reassembles packetized frames per image_id:
//   0x01 / 0x02 / 0x04  JPEG (quality 100, 4:2:0)
//   0x03 / 0x05         Depth Z16 (raw or Zstd-compressed little-endian uint16)
// Prints per-stream stats every second and optionally saves frames to disk.
// Multiple receivers may run on the same host (SO_REUSEADDR / SO_REUSEPORT).
//
// The receive thread only receives and reassembles packets; decoding and disk
// I/O run on a separate thread to avoid packet drops at high bitrates (e.g.
// ~500 Mbit/s, >40k packets/s). Only the latest complete frame per stream is
// analyzed; skipped frames still count toward reassembly stats.
//
// Packet header (little-endian): frame_id(uint64) + total_packets(uint32)
//   + packet_index(uint32) + payload_len(uint32) + image_id(uint8)
//   + encoding(uint8) + reserved(2 bytes) + payload(<=1400 bytes)
//
// Note: depth frames (~614 KB) arrive in bursts; enlarge the kernel receive
// buffer to avoid drops: sudo sysctl -w net.core.rmem_max=8388608

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <zstd.h>

#include "common.h"
#include "config.h"
#include "image_id.h"
#include "image_wire.h"
#include "turbojpeg.h"

namespace {

constexpr size_t kHeaderSize = 24;
constexpr size_t kMaxPayload = 1400;
constexpr uint32_t kMaxPackets = 20000;  // ~28 MB, well above any normal frame
constexpr int kMaxImageId = 7;  // 1..5 legacy streams + 6/7 D435i head RGB/depth
// Batch size for recvmmsg to reduce syscall overhead.
constexpr int kRecvBatch = 64;
// Max UDP packet size: 24-byte header + 1400-byte payload.
constexpr size_t kPacketBufSize = 2048;

volatile std::sig_atomic_t g_stop = 0;
void onSignal(int) { g_stop = 1; }

uint32_t getLe32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}
uint64_t getLe64(const uint8_t* p) { return static_cast<uint64_t>(getLe32(p)) | (static_cast<uint64_t>(getLe32(p + 4)) << 32); }

void usage(const char* prog) {
    std::printf(
        "Usage: %s [options]\n"
        "  -p, --port <port>         UDP port to listen on (default 8823)\n"
        "  -n, --count <frames>      exit after this many complete frames, all streams added up (default: run forever)\n"
        "  -d, --duration <seconds>  exit after this many seconds (default: run forever)\n"
        "      --save <dir>          periodically save received pictures as <dir>/<stream>_NNNN.jpg (JPEG streams)\n"
        "                             or <dir>/<stream>_NNNN.bin (depth streams, raw little-endian Z16)\n"
        "      --save-interval <ms>  interval between saved pictures, per stream (default 1000)\n"
        "      --config <path>       camera config, used to check the size of depth frames\n"
        "                             (default: configs/camera.config, see nxis::findConfigPath)\n"
        "  -h, --help\n",
        prog);
}

bool writeFile(const std::string& path, const uint8_t* data, size_t size) {
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    const bool ok = std::fwrite(data, 1, size, f) == size;
    return std::fclose(f) == 0 && ok;
}

// Shared state between receive and analysis threads.
struct Shared {
    std::mutex mutex;
    std::condition_variable cv;
    bool stop = false;
};

// In-progress frame reassembly (receive thread only).
struct Assembly {
    bool active = false;
    uint64_t frameId = 0;
    uint32_t totalPackets = 0;
    uint8_t encoding = nxis::wire::kUncompressed;
    uint32_t received = 0;
    size_t lastPacketLen = 0;
    int64_t lastPacketNs = 0;
    std::vector<uint8_t> data;
    std::vector<uint8_t> got;

    void begin(uint64_t id, uint32_t total, uint8_t frameEncoding) {
        active = true;
        frameId = id;
        totalPackets = total;
        encoding = frameEncoding;
        received = 0;
        lastPacketLen = 0;
        data.resize(static_cast<size_t>(total) * kMaxPayload);
        got.assign(total, 0);
    }
};

// Per-frame analysis result (produced by analysis thread).
struct FrameStats {
    bool ok = false;
    int width = 0;
    int height = 0;
    double luma = 0;   // JPEG: mean luminance
    double valid = 0;  // Depth: ratio of non-zero pixels
    double lo = 0, hi = 0, mean = 0;
};

// Per-stream receive state and statistics.
struct Stream {
    uint8_t id = 0;
    const char* name = "";
    bool isDepth = false;

    // Expected depth frame size from config; unchecked when dimsKnown is false.
    bool dimsKnown = false;
    size_t expectBytes = 0;

    // ---- Receive thread ----
    Assembly cur;
    bool haveLastId = false;
    uint64_t lastCompleteId = 0;
    bool haveSender = false;
    sockaddr_in lastSender;
    uint64_t sComplete = 0, sIncomplete = 0, sSkipped = 0, sBytes = 0, sPackets = 0;
    uint64_t totalComplete = 0, totalIncomplete = 0, totalSkipped = 0;
    // Latest complete frame handed to analysis thread (guarded by shared.mutex).
    std::vector<uint8_t> pending;  // Allocated to whole packets; larger than pendingSize
    size_t pendingSize = 0;        // Actual payload length
    uint8_t pendingEncoding = nxis::wire::kUncompressed;
    bool hasPending = false;

    // ---- Analysis thread ----
    tjhandle tj = nullptr;  // One decoder handle per JPEG stream
    std::vector<uint8_t> gray;
    int64_t lastSaveNs = 0;
    unsigned saveIndex = 0;

    // ---- Analysis results (guarded by shared.mutex; read and reset every second) ----
    int lastW = 0;
    int lastH = 0;
    uint64_t sBad = 0;
    double lumaSum = 0;  // JPEG: sum of mean luminance
    uint64_t lumaCount = 0;
    double validSum = 0;  // Depth: sum of valid pixel ratios
    double minSum = 0, maxSum = 0, meanSum = 0;
    uint64_t depthCount = 0;

    void finishIncomplete() {
        if (cur.active) {
            ++sIncomplete;
            ++totalIncomplete;
            cur.active = false;
        }
    }

    // Decode to grayscale to verify JPEG integrity and compute mean luminance.
    FrameStats analyzeJpeg(const uint8_t* jpeg, size_t size) {
        FrameStats r;
        if (!tj) tj = tj3Init(TJINIT_DECOMPRESS);
        if (tj && tj3DecompressHeader(tj, jpeg, size) == 0) {
            const int w = tj3Get(tj, TJPARAM_JPEGWIDTH);
            const int h = tj3Get(tj, TJPARAM_JPEGHEIGHT);
            if (w > 0 && h > 0 && static_cast<int64_t>(w) * h <= 64LL * 1000 * 1000) {
                gray.resize(static_cast<size_t>(w) * h);
                if (tj3Decompress8(tj, jpeg, size, gray.data(), w, TJPF_GRAY) == 0) {
                    r.ok = true;
                    r.width = w;
                    r.height = h;
                    uint64_t sum = 0, cnt = 0;
                    for (int y = 0; y < h; y += 4) {  // Sample every 4th pixel
                        const uint8_t* row = gray.data() + static_cast<size_t>(y) * w;
                        for (int x = 0; x < w; x += 4) {
                            sum += row[x];
                            ++cnt;
                        }
                    }
                    r.luma = cnt ? static_cast<double>(sum) / cnt : 0.0;
                    return r;
                }
            }
        }
        // TurboJPEG does not reset internal state after a header error; recreate it so subsequent valid frames are not rejected.
        if (tj) tj3Destroy(tj);
        tj = nullptr;
        return r;
    }

    // Validate depth frame size and compute valid pixel ratio and range (in camera depth units, typically 0.1 mm for D405).
    FrameStats analyzeDepth(const uint8_t* data, size_t size) {
        FrameStats r;
        if (dimsKnown && size != expectBytes) return r;
        if (size == 0 || (size & 1)) return r;
        const size_t pixels = size / 2;
        uint64_t valid = 0, sum = 0;
        uint16_t lo = 0xffff, hi = 0;
        for (size_t i = 0; i < pixels; ++i) {
            const uint16_t v = static_cast<uint16_t>(data[2 * i] | (data[2 * i + 1] << 8));
            if (v == 0) continue;  // 0 indicates invalid depth
            ++valid;
            sum += v;
            lo = std::min(lo, v);
            hi = std::max(hi, v);
        }
        r.ok = true;
        r.valid = static_cast<double>(valid) / pixels;
        r.lo = lo;
        r.hi = hi;
        r.mean = valid ? static_cast<double>(sum) / valid : 0.0;
        return r;
    }
};

// Analysis thread: processes the latest complete frame per stream.
void analyzeLoop(std::vector<Stream>& streams, Shared& shared, const std::string& saveDir, long saveIntervalMs) {
    std::unique_lock<std::mutex> lk(shared.mutex);
    size_t next = 1;
    std::vector<uint8_t> frame;
    std::vector<uint8_t> rawDepth;
    for (;;) {
        // Round-robin to prevent lower-ID streams from starving higher-ID ones.
        int pick = -1;
        for (size_t k = 0; k < streams.size(); ++k) {
            const size_t i = (next + k) % streams.size();
            if (i != 0 && streams[i].hasPending) {
                pick = static_cast<int>(i);
                break;
            }
        }
        if (pick < 0) {
            if (shared.stop) return;
            shared.cv.wait(lk);
            continue;
        }
        next = static_cast<size_t>(pick) + 1;

        Stream& s = streams[static_cast<size_t>(pick)];
        frame.swap(s.pending);  // Swap buffers without copying
        size_t frameSize = s.pendingSize;
        const auto encoding = s.pendingEncoding;
        s.hasPending = false;
        lk.unlock();

        const uint8_t* pixels = frame.data();
        if (encoding == nxis::wire::kDepthZstd) {
            const auto size = ZSTD_getFrameContentSize(frame.data(), frameSize);
            if (size > 0 && size <= kMaxPackets * kMaxPayload && (!s.dimsKnown || size == s.expectBytes)) {
                rawDepth.resize(static_cast<size_t>(size));
                const auto decoded = ZSTD_decompress(rawDepth.data(), rawDepth.size(), frame.data(), frameSize);
                frameSize = decoded == rawDepth.size() ? decoded : 0;
                pixels = rawDepth.data();
            } else {
                frameSize = 0;
            }
        }
        const FrameStats r = s.isDepth ? s.analyzeDepth(pixels, frameSize) : s.analyzeJpeg(pixels, frameSize);

        if (!saveDir.empty() && r.ok) {
            const int64_t now = nxis::nowNs();
            if (now - s.lastSaveNs >= saveIntervalMs * 1000000LL) {
                char tail[64];
                std::snprintf(tail, sizeof(tail), "_%04u.%s", s.saveIndex++, s.isDepth ? "bin" : "jpg");
                const std::string path = saveDir + "/" + s.name + tail;
                if (!writeFile(path, pixels, frameSize)) {
                    std::fprintf(stderr, "failed to write %s\n", path.c_str());
                }
                s.lastSaveNs = now;
            }
        }

        lk.lock();
        if (r.ok) {
            if (s.isDepth) {
                s.validSum += r.valid;
                s.minSum += r.lo;
                s.maxSum += r.hi;
                s.meanSum += r.mean;
                ++s.depthCount;
            } else {
                s.lastW = r.width;
                s.lastH = r.height;
                s.lumaSum += r.luma;
                ++s.lumaCount;
            }
        } else {
            ++s.sBad;
        }
    }
}

}  // namespace

int main(int argc, char** argv) {
    int port = 8823;
    long maxFrames = -1;
    long durationSec = -1;
    std::string saveDir;
    long saveIntervalMs = 1000;
    std::string configPath;

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto value = [&]() -> const char* {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "option %s requires a value\n", a.c_str());
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "-h" || a == "--help") {
            usage(argv[0]);
            return 0;
        } else if (a == "-p" || a == "--port") {
            port = std::atoi(value());
        } else if (a == "-n" || a == "--count") {
            maxFrames = std::atol(value());
        } else if (a == "-d" || a == "--duration") {
            durationSec = std::atol(value());
        } else if (a == "--save") {
            saveDir = value();
        } else if (a == "--save-interval") {
            saveIntervalMs = std::atol(value());
        } else if (a == "--config") {
            configPath = value();
        } else {
            std::fprintf(stderr, "unknown option: %s\n", a.c_str());
            usage(argv[0]);
            return 2;
        }
    }
    if (port < 1 || port > 65535) {
        std::fprintf(stderr, "invalid port\n");
        return 2;
    }

    std::vector<Stream> streams(kMaxImageId + 1);
    for (int id = 1; id <= kMaxImageId; ++id) {
        Stream& s = streams[id];
        s.id = static_cast<uint8_t>(id);
        s.name = nxis::imageIdName(s.id);
        s.isDepth = (id == static_cast<int>(nxis::ImageId::LeftDepth) ||
                     id == static_cast<int>(nxis::ImageId::RightDepth) ||
                     id == static_cast<int>(nxis::ImageId::HeadDepth));
        std::memset(&s.lastSender, 0, sizeof(s.lastSender));
    }

    {
        if (configPath.empty()) configPath = nxis::findConfigPath();
        nxis::AppConfig cfg;
        std::string err;
        if (nxis::loadConfig(configPath, cfg, err)) {
            const nxis::CameraSettings* cams[3] = {&cfg.left, &cfg.right, &cfg.head};
            const int ids[3] = {static_cast<int>(nxis::ImageId::LeftDepth),
                                static_cast<int>(nxis::ImageId::RightDepth),
                                static_cast<int>(nxis::ImageId::HeadDepth)};
            for (int k = 0; k < 3; ++k) {
                Stream& s = streams[ids[k]];
                s.expectBytes = static_cast<size_t>(cams[k]->depthWidth) * cams[k]->depthHeight * 2;
                s.dimsKnown = true;
                s.lastW = cams[k]->depthWidth;
                s.lastH = cams[k]->depthHeight;
            }
        } else {
            std::printf("note: cannot read %s (%s); the size of depth frames is not checked\n", configPath.c_str(),
                        err.c_str());
        }
    }

    struct sigaction sa;
    std::memset(&sa, 0, sizeof(sa));
    sa.sa_handler = onSignal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);

    int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd < 0) {
        std::perror("socket");
        return 1;
    }
    int on = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
    setsockopt(fd, SOL_SOCKET, SO_REUSEPORT, &on, sizeof(on));
    // Depth frames arrive in bursts; use a large receive buffer (capped by net.core.rmem_max).
    int rcvbuf = 8 * 1024 * 1024;
    setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
    int actualRcvbuf = 0;
    socklen_t optLen = sizeof(actualRcvbuf);
    getsockopt(fd, SOL_SOCKET, SO_RCVBUF, &actualRcvbuf, &optLen);

    sockaddr_in addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);  // Required to receive broadcast packets
    addr.sin_port = htons(static_cast<uint16_t>(port));
    if (bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        std::perror("bind");
        return 1;
    }
    std::printf("listening on UDP port %d (receive buffer %d bytes)\n", port, actualRcvbuf);
    std::fflush(stdout);

    Shared shared;
    std::thread analyzer(analyzeLoop, std::ref(streams), std::ref(shared), std::cref(saveDir), saveIntervalMs);

    std::vector<std::vector<uint8_t>> packetBufs(kRecvBatch, std::vector<uint8_t>(kPacketBufSize));
    std::vector<iovec> iovs(kRecvBatch);
    std::vector<sockaddr_in> senders(kRecvBatch);
    std::vector<mmsghdr> msgs(kRecvBatch);
    for (int i = 0; i < kRecvBatch; ++i) {
        iovs[i].iov_base = packetBufs[i].data();
        iovs[i].iov_len = packetBufs[i].size();
        std::memset(&msgs[i], 0, sizeof(mmsghdr));
        msgs[i].msg_hdr.msg_name = &senders[i];
        msgs[i].msg_hdr.msg_namelen = sizeof(senders[i]);
        msgs[i].msg_hdr.msg_iov = &iovs[i];
        msgs[i].msg_hdr.msg_iovlen = 1;
    }

    uint64_t unknownIdPackets = 0;
    const int64_t startNs = nxis::nowNs();
    int64_t lastStatNs = startNs;

    auto handlePacket = [&](const uint8_t* packet, size_t n, const sockaddr_in& src) {
        if (n < kHeaderSize) return;

        const uint64_t frameId = getLe64(packet);
        const uint32_t total = getLe32(packet + 8);
        const uint32_t index = getLe32(packet + 12);
        const uint32_t len = getLe32(packet + 16);
        const uint8_t imageId = packet[20];
        const uint8_t encoding = packet[21];
        if (total == 0 || total > kMaxPackets || index >= total || len > kMaxPayload || n != kHeaderSize + len) {
            return;  // Not a packet for this protocol
        }
        if (imageId < 1 || imageId > kMaxImageId) {
            ++unknownIdPackets;
            return;
        }
        if (!nxis::wire::validEncoding(imageId, encoding) || packet[22] || packet[23]) return;
        // All packets except the last must have a full 1400-byte payload.
        if (index + 1 < total && len != kMaxPayload) return;

        Stream& s = streams[imageId];
        s.lastSender = src;
        s.haveSender = true;
        ++s.sPackets;

        Assembly& cur = s.cur;
        if (!cur.active && s.haveLastId && frameId == s.lastCompleteId) return;  // Duplicate packet for last completed frame
        const int64_t rxNs = nxis::nowNs();
        if (!cur.active || frameId != cur.frameId) {
            // Drop late packets from older frames unless the current frame has stalled for 200 ms (e.g. sender restart resetting frame_id).
            if (cur.active && frameId < cur.frameId && cur.frameId - frameId < 1000 && rxNs - cur.lastPacketNs < 200000000LL) {
                return;
            }
            s.finishIncomplete();
            cur.begin(frameId, total, encoding);
            cur.lastPacketNs = rxNs;
        }
        if (total != cur.totalPackets || encoding != cur.encoding || cur.got[index]) return;

        std::memcpy(cur.data.data() + static_cast<size_t>(index) * kMaxPayload, packet + kHeaderSize, len);
        cur.got[index] = 1;
        ++cur.received;
        cur.lastPacketNs = rxNs;
        if (index + 1 == total) cur.lastPacketLen = len;

        if (cur.received == cur.totalPackets) {
            const size_t size = static_cast<size_t>(total - 1) * kMaxPayload + cur.lastPacketLen;
            ++s.sComplete;
            ++s.totalComplete;
            s.sBytes += size;
            if (s.haveLastId && frameId > s.lastCompleteId + 1) {
                // Entire intermediate frame(s) were lost.
                const uint64_t gap = frameId - s.lastCompleteId - 1;
                s.sSkipped += gap;
                s.totalSkipped += gap;
            }
            s.haveLastId = true;
            s.lastCompleteId = frameId;
            cur.active = false;

            // Hand frame to analysis thread via buffer swap, overwriting any unprocessed frame.
            {
                std::lock_guard<std::mutex> lk(shared.mutex);
                s.pending.swap(cur.data);
                s.pendingSize = size;
                s.pendingEncoding = encoding;
                s.hasPending = true;
            }
            shared.cv.notify_one();
        }
    };

    while (!g_stop) {
        const int64_t now = nxis::nowNs();
        if (now - lastStatNs >= 1000000000LL) {
            const double sec = (now - lastStatNs) / 1e9;
            // Snapshot and reset analysis stats under lock; print outside to avoid blocking the receive thread on terminal I/O.
            struct Snap {
                int w = 0, h = 0;
                uint64_t bad = 0;
                double lumaSum = 0;
                uint64_t lumaCount = 0;
                double validSum = 0, minSum = 0, maxSum = 0, meanSum = 0;
                uint64_t depthCount = 0;
            } snaps[kMaxImageId + 1];
            {
                std::lock_guard<std::mutex> lk(shared.mutex);
                for (int id = 1; id <= kMaxImageId; ++id) {
                    Stream& s = streams[id];
                    Snap& d = snaps[id];
                    d.w = s.lastW;
                    d.h = s.lastH;
                    d.bad = s.sBad;
                    d.lumaSum = s.lumaSum;
                    d.lumaCount = s.lumaCount;
                    d.validSum = s.validSum;
                    d.minSum = s.minSum;
                    d.maxSum = s.maxSum;
                    d.meanSum = s.meanSum;
                    d.depthCount = s.depthCount;
                    s.sBad = 0;
                    s.lumaSum = 0;
                    s.lumaCount = 0;
                    s.validSum = s.minSum = s.maxSum = s.meanSum = 0;
                    s.depthCount = 0;
                }
            }

            bool any = false;
            for (int id = 1; id <= kMaxImageId; ++id) {
                Stream& s = streams[id];
                const Snap& d = snaps[id];
                if (s.sPackets == 0) continue;
                any = true;
                char from[INET_ADDRSTRLEN] = "-";
                if (s.haveSender) inet_ntop(AF_INET, &s.lastSender.sin_addr, from, sizeof(from));

                std::printf("0x%02x %-10s %s %4dx%-4d %5.1f fps %7.1f KB/frame %6.1f Mbit/s | complete %llu incomplete %llu "
                            "missed %llu bad %llu | ",
                            s.id, s.name, s.isDepth ? "Z16 " : "JPEG", d.w, d.h, s.sComplete / sec,
                            s.sComplete ? s.sBytes / 1024.0 / s.sComplete : 0.0,
                            (s.sPackets * kHeaderSize + s.sBytes) * 8.0 / 1e6 / sec,
                            static_cast<unsigned long long>(s.sComplete),
                            static_cast<unsigned long long>(s.sIncomplete), static_cast<unsigned long long>(s.sSkipped),
                            static_cast<unsigned long long>(d.bad));
                if (s.isDepth) {
                    if (!d.depthCount) {
                        std::printf("no depth frame checked");
                    } else if (d.validSum <= 0) {
                        std::printf("all pixels invalid (checked %llu)", static_cast<unsigned long long>(d.depthCount));
                    } else {
                        std::printf("valid %.0f%% min %.0f max %.0f mean %.0f (checked %llu)", 100.0 * d.validSum / d.depthCount,
                                    d.minSum / d.depthCount, d.maxSum / d.depthCount, d.meanSum / d.depthCount,
                                    static_cast<unsigned long long>(d.depthCount));
                    }
                } else {
                    if (d.lumaCount) {
                        std::printf("luma %.0f (checked %llu)", d.lumaSum / d.lumaCount,
                                    static_cast<unsigned long long>(d.lumaCount));
                    } else {
                        std::printf("no JPEG checked");
                    }
                }
                std::printf(" | from %s\n", from);

                s.sComplete = s.sIncomplete = s.sSkipped = s.sBytes = s.sPackets = 0;
            }
            if (unknownIdPackets) {
                std::printf("ignored %llu packet(s) with an unknown image_id\n",
                            static_cast<unsigned long long>(unknownIdPackets));
                unknownIdPackets = 0;
            }
            if (!any && !unknownIdPackets) std::printf("no packets\n");
            std::fflush(stdout);
            lastStatNs = now;
        }

        uint64_t totalComplete = 0;
        for (int id = 1; id <= kMaxImageId; ++id) totalComplete += streams[id].totalComplete;
        if (durationSec >= 0 && now - startNs >= durationSec * 1000000000LL) break;
        if (maxFrames >= 0 && static_cast<long>(totalComplete) >= maxFrames) break;

        pollfd pfd;
        pfd.fd = fd;
        pfd.events = POLLIN;
        pfd.revents = 0;
        const int pr = poll(&pfd, 1, 100);
        if (pr <= 0) continue;

        const int got = recvmmsg(fd, msgs.data(), kRecvBatch, MSG_DONTWAIT, nullptr);
        for (int i = 0; i < got; ++i) {
            handlePacket(packetBufs[i].data(), msgs[i].msg_len, senders[i]);
            msgs[i].msg_hdr.msg_namelen = sizeof(senders[i]);  // Reset for next recvmmsg call
        }
    }

    {
        std::lock_guard<std::mutex> lk(shared.mutex);
        shared.stop = true;
    }
    shared.cv.notify_all();
    analyzer.join();

    std::printf("total:\n");
    for (int id = 1; id <= kMaxImageId; ++id) {
        Stream& s = streams[id];
        if (s.totalComplete == 0 && s.totalIncomplete == 0 && s.totalSkipped == 0) continue;
        std::printf("  0x%02x %-10s %llu complete frame(s), %llu incomplete, %llu missed entirely\n", s.id, s.name,
                    static_cast<unsigned long long>(s.totalComplete), static_cast<unsigned long long>(s.totalIncomplete),
                    static_cast<unsigned long long>(s.totalSkipped));
        if (s.tj) tj3Destroy(s.tj);
    }
    close(fd);
    return 0;
}
