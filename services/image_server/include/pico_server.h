// PICO XRobotoolkit-compatible streaming server matching legacy wbc_nx/image_server:
//   1. TCP control server listens on 0.0.0.0:13579 by default (configurable).
//   2. Control frame: [4B BE body_len] [4B LE cmd_len] [cmd] [4B LE data_len] [data].
//   3. Commands:
//        OPEN_CAMERA:  [0xCA 0xFE 0x01] + 7x int32 LE
//                      (width, height, fps, bitrate, enable_mv_hevc, render_mode, port)
//                      + compact_str(camera) + compact_str(ip)
//        CLOSE_CAMERA: stops the streaming session for the current control connection
//   4. Accepts camera="VR" or "PICO4U" (case-insensitive, matches --pico-camera-name).
//   5. Video channel: connects back via TCP to req.ip:req.port and sends H.264 Annex-B
//      (libx264 ultrafast/zerolatency/baseline, fallback AV_CODEC_ID_H264) packets as
//      [4B BE payload_len] [H.264 access unit].
//   6. Shares raw head camera frames with UDP recording; supports
//      multiple concurrent clients independently.
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "config.h"

namespace nxis {

struct PicoOptions {
    bool enabled = true;
    std::string host = "0.0.0.0";
    int port = 13579;
    std::string cameraName = "VR";
    bool headStereo = true;
    int statsIntervalSec = 5;
};

struct PicoCameraRequest {
    int32_t width = 1280;
    int32_t height = 480;
    int32_t fps = 30;
    int32_t bitrate = 4000000;
    int32_t enableMvHevc = 0;
    int32_t renderMode = 0;
    int32_t port = 0;
    std::string camera;
    std::string ip;
};

// Protocol helpers and local IPv4 enumeration.
PicoCameraRequest parsePicoCameraRequest(const std::vector<uint8_t>& data);
std::vector<uint8_t> buildPicoWrappedCommand(const std::string& cmd, const std::vector<uint8_t>& data);
std::vector<uint8_t> buildPicoCameraRequestPayload(const PicoCameraRequest& req);
std::vector<std::string> listLocalIPv4Addresses();

class PicoServer {
public:
    PicoServer();
    ~PicoServer();
    PicoServer(const PicoServer&) = delete;
    PicoServer& operator=(const PicoServer&) = delete;

    void setOptions(const PicoOptions& options);
    // Clockwise head rotation (0/90/180/270), applied directly to raw head frames
    // Set absolute head rotation angles (0/90/180/270) applied server-side to the PICO stream.
    void setRotations(const CameraRotations& rotations, bool headStereo);

    bool start(std::string& err);
    void stop();

    bool running() const;
    size_t activeSessionCount() const;
    int listenPort() const;

    // Called by StreamServer's head output thread with raw (unrotated) head JPEG.
    // Keeps only the latest frame and never blocks capture.
    void publishHeadJpeg(const uint8_t* data, size_t size);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace nxis
