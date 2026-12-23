// Legacy WBC-Toolbox/wbc_web ZMQ preview publisher.
// Reuses the same cameras and encoded frames as UDP streaming without reopening devices:
//   5555 combined mosaic (stereo head + wrists, legacy wbc_web; disabled by default)
//   5556 head JPEG (split into left/right by wbc_web for stereo; single RGB for D435i)
//   5557/5558 left/right wrist RGB JPEG
// Preview rotation affects ZMQ only, not UDP capture or recording. Port errors are logged only.
//
// When head is D435i, depth visualization (16-bit Z16 linearly mapped over nonzero min/max
// to grayscale JPEG) can also be sent on dedicated preview ports such as 5559 (head_depth).
// Depth visualization is display-only and never enters UDP or recording.
#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "config.h"
#include "image_id.h"

namespace nxis {

struct PreviewOptions {
    std::string bindHost = "127.0.0.1";
    int fps = 15;
    bool combined = false;
    bool individual = true;
    int combinedPort = 5555;
    int headPort = 5556;
    // Used when head is single-frame RGB (D435i) so clients do not split it as stereo.
    int headSinglePort = 5562;
    int leftPort = 5557;
    int rightPort = 5558;
    int jpegQuality = 80;
    // True for stereo USB head, false for single-frame D435i (skips left/right split rotation).
    bool headStereo = true;
    // Preview-only depth visualization (does not affect UDP depth). Port 0 disables it.
    bool depthPreview = false;
    int headDepthPort = 5559;
    int leftDepthPort = 5560;
    int rightDepthPort = 5561;
};

class PreviewPublisher {
public:
    PreviewPublisher();
    ~PreviewPublisher();
    PreviewPublisher(const PreviewPublisher&) = delete;
    PreviewPublisher& operator=(const PreviewPublisher&) = delete;

    // Thread-safe while running; port changes do not rebind sockets.
    void setOptions(const PreviewOptions& options);
    // Absolute clockwise rotations (0/90/180/270) for preview only.
    // rotationMode "preview" lets the viewer rotate; "service" rotates server-side.
    void setRotations(const CameraRotations& rotations, const std::string& rotationMode = "service");
    CameraRotations rotations() const;
    void setRotationMode(const std::string& rotationMode);
    // Optional callback invoked whenever rotations or headStereo change (e.g. for PICO H.264).
    using RotationCallback = std::function<void(const CameraRotations& rotations, bool headStereo)>;
    void setRotationCallback(RotationCallback cb);

    bool start(std::string& err);
    void stop();
    // Called by capture output threads with the final JPEG; keeps only the latest frame per stream.
    void publish(uint8_t imageId, const uint8_t* data, size_t size);

    // Publishes raw little-endian Z16 depth for preview-only grayscale JPEG mapping.
    // imageId must be HeadDepth, LeftDepth, or RightDepth.
    void publishDepth(uint8_t imageId, int width, int height, const uint8_t* z16, size_t size);

    // Returns the latest cached frame (rotated per rotationMode) for "head"/"left"/"right".
    // Shared with the HTTP preview endpoint.
    bool latestFrame(const std::string& channel, std::vector<uint8_t>& jpeg) const;

    bool running() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace nxis
