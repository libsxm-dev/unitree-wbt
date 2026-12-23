#include "preview_publisher.h"

#include <zmq.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <mutex>
#include <thread>
#include <utility>

#include "common.h"
#include "turbojpeg.h"

namespace nxis {
namespace {

constexpr int kMaxPixels = 4096 * 2304;

struct Image {
    int width = 0;
    int height = 0;
    std::vector<uint8_t> rgb;
};

bool decodeJpeg(const uint8_t* data, size_t size, Image& out) {
    tjhandle handle = tj3Init(TJINIT_DECOMPRESS);
    if (!handle) return false;
    tj3Set(handle, TJPARAM_MAXPIXELS, kMaxPixels);
    bool ok = false;
    if (tj3DecompressHeader(handle, data, size) == 0) {
        const int width = tj3Get(handle, TJPARAM_JPEGWIDTH);
        const int height = tj3Get(handle, TJPARAM_JPEGHEIGHT);
        if (width > 0 && height > 0 && width * height <= kMaxPixels) {
            out.width = width;
            out.height = height;
            out.rgb.resize(static_cast<size_t>(width) * height * 3);
            if (tj3Decompress8(handle, data, size, out.rgb.data(), width * 3, TJPF_RGB) == 0) ok = true;
        }
    }
    tj3Destroy(handle);
    return ok;
}

bool encodeJpeg(const Image& image, int quality, std::vector<uint8_t>& out) {
    if (image.width <= 0 || image.height <= 0 || image.rgb.empty()) return false;
    tjhandle handle = tj3Init(TJINIT_COMPRESS);
    if (!handle) return false;
    tj3Set(handle, TJPARAM_SUBSAMP, TJSAMP_420);
    tj3Set(handle, TJPARAM_QUALITY, std::max(1, std::min(100, quality)));
    unsigned char* buffer = nullptr;
    size_t size = 0;
    const int rc = tj3Compress8(handle, image.rgb.data(), image.width, image.width * 3, image.height, TJPF_RGB,
                                &buffer, &size);
    if (rc == 0 && buffer && size > 0) out.assign(buffer, buffer + size);
    if (buffer) tj3Free(buffer);
    tj3Destroy(handle);
    return rc == 0 && !out.empty();
}

// Clockwise rotation; 90/270 swap width and height.
Image rotateImage(const Image& src, int angle) {
    if (angle == 0) return src;
    Image dst;
    const int w = src.width;
    const int h = src.height;
    if (angle == 90 || angle == 270) {
        dst.width = h;
        dst.height = w;
    } else {
        dst.width = w;
        dst.height = h;
    }
    dst.rgb.resize(static_cast<size_t>(dst.width) * dst.height * 3);
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            int dx = x, dy = y;
            if (angle == 90) {
                dx = h - 1 - y;
                dy = x;
            } else if (angle == 180) {
                dx = w - 1 - x;
                dy = h - 1 - y;
            } else if (angle == 270) {
                dx = y;
                dy = w - 1 - x;
            }
            const uint8_t* s = src.rgb.data() + (static_cast<size_t>(y) * w + x) * 3;
            uint8_t* d = dst.rgb.data() + (static_cast<size_t>(dy) * dst.width + dx) * 3;
            d[0] = s[0];
            d[1] = s[1];
            d[2] = s[2];
        }
    }
    return dst;
}

// Nearest-neighbor resize.
Image scaleImage(const Image& src, int width, int height) {
    Image dst;
    dst.width = width;
    dst.height = height;
    dst.rgb.resize(static_cast<size_t>(width) * height * 3);
    for (int y = 0; y < height; ++y) {
        const int sy = std::min(src.height - 1, static_cast<int>((static_cast<long long>(y) * src.height) / height));
        for (int x = 0; x < width; ++x) {
            const int sx = std::min(src.width - 1, static_cast<int>((static_cast<long long>(x) * src.width) / width));
            const uint8_t* s = src.rgb.data() + (static_cast<size_t>(sy) * src.width + sx) * 3;
            uint8_t* d = dst.rgb.data() + (static_cast<size_t>(y) * width + x) * 3;
            d[0] = s[0];
            d[1] = s[1];
            d[2] = s[2];
        }
    }
    return dst;
}

// Letterbox image centered inside targetWidth x targetHeight with black padding.
Image fitImage(const Image& src, int targetWidth, int targetHeight) {
    double scale = 1.0;
    if (src.width > 0 && src.height > 0) {
        scale = std::min(static_cast<double>(targetWidth) / src.width,
                         static_cast<double>(targetHeight) / src.height);
    }
    Image scaled = scaleImage(src, std::max(1, static_cast<int>(src.width * scale)),
                              std::max(1, static_cast<int>(src.height * scale)));
    Image canvas;
    canvas.width = targetWidth;
    canvas.height = targetHeight;
    canvas.rgb.assign(static_cast<size_t>(targetWidth) * targetHeight * 3, 0);
    const int ox = (targetWidth - scaled.width) / 2;
    const int oy = (targetHeight - scaled.height) / 2;
    for (int y = 0; y < scaled.height; ++y) {
        const uint8_t* s = scaled.rgb.data() + static_cast<size_t>(y) * scaled.width * 3;
        uint8_t* d = canvas.rgb.data() +
                     (static_cast<size_t>(oy + y) * targetWidth + static_cast<size_t>(ox)) * 3;
        std::memcpy(d, s, static_cast<size_t>(scaled.width) * 3);
    }
    return canvas;
}

Image hconcatImages(const std::vector<Image>& images) {
    Image out;
    for (const Image& image : images) {
        out.height = std::max(out.height, image.height);
        out.width += image.width;
    }
    if (out.width <= 0 || out.height <= 0) return out;
    out.rgb.assign(static_cast<size_t>(out.width) * out.height * 3, 0);
    int xOffset = 0;
    for (const Image& image : images) {
        for (int y = 0; y < image.height; ++y) {
            std::memcpy(out.rgb.data() + (static_cast<size_t>(y) * out.width + xOffset) * 3,
                        image.rgb.data() + static_cast<size_t>(y) * image.width * 3,
                        static_cast<size_t>(image.width) * 3);
        }
        xOffset += image.width;
    }
    return out;
}

bool extractStereoHalf(const Image& image, int half, Image& out) {
    const int halfWidth = image.width / 2;
    if (halfWidth <= 0) return false;
    out.width = halfWidth;
    out.height = image.height;
    out.rgb.resize(static_cast<size_t>(halfWidth) * image.height * 3);
    for (int y = 0; y < image.height; ++y) {
        std::memcpy(out.rgb.data() + static_cast<size_t>(y) * halfWidth * 3,
                    image.rgb.data() + (static_cast<size_t>(y) * image.width + static_cast<size_t>(half) * halfWidth) * 3,
                    static_cast<size_t>(halfWidth) * 3);
    }
    return true;
}

// Rotate left/right stereo halves separately and re-concatenate at equal widths.
bool rotateStereoJpeg(const std::vector<uint8_t>& input, int leftAngle, int rightAngle, int quality,
                      std::vector<uint8_t>& output) {
    Image stereo;
    if (!decodeJpeg(input.data(), input.size(), stereo)) return false;
    Image left;
    Image right;
    if (!extractStereoHalf(stereo, 0, left) || !extractStereoHalf(stereo, 1, right)) return false;
    Image rotatedLeft = rotateImage(left, leftAngle);
    Image rotatedRight = rotateImage(right, rightAngle);
    if (rotatedLeft.width != rotatedRight.width || rotatedLeft.height != rotatedRight.height) {
        const int boxWidth = std::max(rotatedLeft.width, rotatedRight.width);
        const int boxHeight = std::max(rotatedLeft.height, rotatedRight.height);
        rotatedLeft = fitImage(rotatedLeft, boxWidth, boxHeight);
        rotatedRight = fitImage(rotatedRight, boxWidth, boxHeight);
    }
    const Image combined = hconcatImages({rotatedLeft, rotatedRight});
    return encodeJpeg(combined, quality, output);
}

}  // namespace

struct PreviewPublisher::Impl {
    PreviewOptions opts_;
    mutable std::mutex rotationMutex;
    CameraRotations rotation;
    std::string rotationMode = "service";
    RotationCallback rotationCallback;

    void notifyRotationCallback(const CameraRotations& rot, bool headStereo) const {
        RotationCallback cb;
        {
            std::lock_guard<std::mutex> lock(rotationMutex);
            cb = rotationCallback;
        }
        if (cb) cb(rot, headStereo);
    }

    void* context = nullptr;
    void* combined = nullptr;
    void* head = nullptr;
    void* headSingle = nullptr;
    void* left = nullptr;
    void* right = nullptr;
    void* headDepth = nullptr;
    void* leftDepth = nullptr;
    void* rightDepth = nullptr;
    std::mutex mutex;
    std::vector<uint8_t> latest[3];         // Raw head/left/right RGB JPEGs
    std::vector<uint8_t> preparedCache[3];  // Latest rotated JPEGs cached for preview
    uint64_t rawVersion[3] = {0, 0, 0};     // Per-channel raw frame version for incremental rotation
    bool has[3] = {false, false, false};
    std::vector<uint8_t> latestDepth[3];  // Z16 raw
    uint64_t depthVersion[3] = {0, 0, 0};
    int depthW[3] = {0, 0, 0};
    int depthH[3] = {0, 0, 0};
    bool hasDepth[3] = {false, false, false};
    std::atomic<bool> running{false};
    std::thread worker;

    void* openSocket(int port, const char* label) {
        void* socket = zmq_socket(context, ZMQ_PUB);
        if (!socket) return nullptr;
        // Keep only the newest queued frame to drop stale preview data under load.
        int hwm = 1;
        zmq_setsockopt(socket, ZMQ_SNDHWM, &hwm, sizeof(hwm));
        int linger = 0;
        zmq_setsockopt(socket, ZMQ_LINGER, &linger, sizeof(linger));
        const std::string host = opts_.bindHost.empty() ? "127.0.0.1" : opts_.bindHost;
        const std::string endpoint = "tcp://" + host + ":" + std::to_string(port);
        if (zmq_bind(socket, endpoint.c_str()) != 0) {
            NXIS_LOGW("[zmq:%s] bind %s failed: %s", label, endpoint.c_str(), zmq_strerror(zmq_errno()));
            zmq_close(socket);
            return nullptr;
        }
        NXIS_LOGI("[zmq:%s] bind at %s (ZMQ_PUB, fps=%d, JPEG quality=%d)", label, endpoint.c_str(),
                  std::max(1, opts_.fps), opts_.jpegQuality);
        return socket;
    }

    static bool send(void* socket, const std::vector<uint8_t>& data, const char* label = nullptr) {
        if (!socket || data.empty()) return false;
        zmq_msg_t msg;
        zmq_msg_init_size(&msg, data.size());
        std::memcpy(zmq_msg_data(&msg), data.data(), data.size());
        const int rc = zmq_msg_send(&msg, socket, ZMQ_DONTWAIT);
        const int err = zmq_errno();
        zmq_msg_close(&msg);
        if (rc < 0 && label && err != EAGAIN && err != ETERM) {
            NXIS_LOGW("[zmq:%s] send failed: %s", label, zmq_strerror(err));
        }
        return rc >= 0;
    }

    bool serviceRotation() const {
        return rotationMode == "service";
    }

    std::vector<uint8_t> rotateStream(int /*index*/, const std::vector<uint8_t>& input, int angle,
                                      const PreviewOptions& options) const {
        if (!serviceRotation() || angle == 0 || input.empty()) return input;
        Image image;
        if (!decodeJpeg(input.data(), input.size(), image)) return input;
        const Image rotated = rotateImage(image, angle);
        std::vector<uint8_t> output;
        if (!encodeJpeg(rotated, options.jpegQuality, output)) return input;
        return output;
    }

    std::vector<uint8_t> prepareHead(const std::vector<uint8_t>& input, const PreviewOptions& options) const {
        int leftAngle, rightAngle;
        {
            std::lock_guard<std::mutex> lock(rotationMutex);
            if (rotationMode != "service") return input;
            leftAngle = rotation.headLeft;
            rightAngle = rotation.headRight;
        }
        if (!options.headStereo) {
            // Single D435i RGB frame: rotate using the head_left angle.
            return rotateStream(0, input, leftAngle, options);
        }
        if (leftAngle == 0 && rightAngle == 0) return input;
        std::vector<uint8_t> output;
        if (!rotateStereoJpeg(input, leftAngle, rightAngle, options.jpegQuality, output)) return input;
        return output;
    }

    std::vector<uint8_t> composeCombined(const std::vector<uint8_t>& headFrame,
                                         const std::vector<uint8_t>& leftFrame,
                                         const std::vector<uint8_t>& rightFrame,
                                         const PreviewOptions& options) const {
        Image headImage, leftImage, rightImage;
        if (!decodeJpeg(headFrame.data(), headFrame.size(), headImage) ||
            !decodeJpeg(leftFrame.data(), leftFrame.size(), leftImage) ||
            !decodeJpeg(rightFrame.data(), rightFrame.size(), rightImage)) {
            return {};
        }
        Image images[3] = {std::move(headImage), std::move(leftImage), std::move(rightImage)};
        int targetHeight = images[0].height;
        for (const Image& image : images) targetHeight = std::min(targetHeight, image.height);
        if (targetHeight <= 0) return {};
        for (Image& image : images) {
            if (image.height != targetHeight) {
                const int width = std::max(1, static_cast<int>(static_cast<double>(image.width) * targetHeight / image.height));
                image = scaleImage(image, width, targetHeight);
            }
        }
        const Image combined = hconcatImages({images[0], images[1], images[2]});
        std::vector<uint8_t> output;
        if (!encodeJpeg(combined, options.jpegQuality, output)) return {};
        return output;
    }

    // Map raw Z16 depth linearly across non-zero min/max to grayscale JPEG for preview.
    // Zero is invalid (rendered black). In rotation_mode=service, rotate to match RGB
    // without altering raw UDP Z16 data, RGB-D alignment, or intrinsics.
    std::vector<uint8_t> visualizeDepth(const std::vector<uint8_t>& z16, int width, int height,
                                        int angle, const PreviewOptions& options) const {
        const size_t pixels = static_cast<size_t>(width) * height;
        if (z16.size() != pixels * 2) return {};
        std::vector<uint16_t> values(pixels);
        uint16_t lo = 0xffff, hi = 0;
        for (size_t i = 0; i < pixels; ++i) {
            const uint16_t v = static_cast<uint16_t>(z16[2 * i] | (z16[2 * i + 1] << 8));
            values[i] = v;
            if (v != 0) {
                if (v < lo) lo = v;
                if (v > hi) hi = v;
            }
        }
        if (lo > hi) lo = 0, hi = 0;  // all invalid
        Image gray;
        gray.width = width;
        gray.height = height;
        gray.rgb.resize(pixels * 3);
        const double span = hi > lo ? static_cast<double>(hi - lo) : 1.0;
        for (size_t i = 0; i < pixels; ++i) {
            uint8_t g = 0;
            if (values[i] != 0 && hi >= lo) {
                g = static_cast<uint8_t>(std::max(0.0, std::min(255.0, 255.0 * (values[i] - lo) / span)));
            }
            gray.rgb[3 * i] = g;
            gray.rgb[3 * i + 1] = g;
            gray.rgb[3 * i + 2] = g;
        }
        if (angle != 0) {
            gray = rotateImage(gray, angle);
        }
        std::vector<uint8_t> out;
        if (!encodeJpeg(gray, options.jpegQuality, out)) return {};
        return out;
    }

    void loop() {
        std::vector<uint8_t> snapshot[3];
        std::vector<uint8_t> prepared[3];
        std::vector<uint8_t> depthSnap[3];
        int depthWsnap[3] = {0, 0, 0};
        int depthHsnap[3] = {0, 0, 0};
        uint64_t seenVersion[3] = {0, 0, 0};
        uint64_t seenDepthVersion[3] = {0, 0, 0};
        int lastDepthAngles[3] = {-1, -1, -1};
        CameraRotations lastAngles{};
        bool lastServiceMode = true;
        bool lastHeadStereo = true;
        auto nextTick = std::chrono::steady_clock::now();
        while (running.load()) {
            PreviewOptions options;
            CameraRotations angles;
            bool isService = true;
            uint64_t curVersion[3] = {0, 0, 0};
            uint64_t curDepthVersion[3] = {0, 0, 0};
            {
                std::lock_guard<std::mutex> lock(mutex);
                options = opts_;
                for (int i = 0; i < 3; ++i) {
                    curVersion[i] = rawVersion[i];
                    if (has[i] && curVersion[i] != seenVersion[i]) {
                        snapshot[i] = latest[i];
                    }
                    curDepthVersion[i] = depthVersion[i];
                    if (options.depthPreview && hasDepth[i] && curDepthVersion[i] != seenDepthVersion[i]) {
                        depthSnap[i] = latestDepth[i];
                        depthWsnap[i] = depthW[i];
                        depthHsnap[i] = depthH[i];
                    }
                }
            }
            {
                std::lock_guard<std::mutex> lock(rotationMutex);
                isService = serviceRotation();
                angles = isService ? rotation : CameraRotations{};
            }
            const bool modeChanged = (isService != lastServiceMode);
            const bool headStereoChanged = (options.headStereo != lastHeadStereo);
            const bool headRotChanged = modeChanged || headStereoChanged ||
                                          angles.headLeft != lastAngles.headLeft ||
                                          angles.headRight != lastAngles.headRight;
            const bool leftRotChanged = modeChanged || angles.wristLeft != lastAngles.wristLeft;
            const bool rightRotChanged = modeChanged || angles.wristRight != lastAngles.wristRight;
            const bool chDirty[3] = {
                !snapshot[0].empty() && (curVersion[0] != seenVersion[0] || headRotChanged),
                !snapshot[1].empty() && (curVersion[1] != seenVersion[1] || leftRotChanged),
                !snapshot[2].empty() && (curVersion[2] != seenVersion[2] || rightRotChanged),
            };

            if (chDirty[0]) {
                prepared[0] = prepareHead(snapshot[0], options);
                seenVersion[0] = curVersion[0];
            }
            if (chDirty[1]) {
                prepared[1] = rotateStream(1, snapshot[1], angles.wristLeft, options);
                seenVersion[1] = curVersion[1];
            }
            if (chDirty[2]) {
                prepared[2] = rotateStream(2, snapshot[2], angles.wristRight, options);
                seenVersion[2] = curVersion[2];
            }
            lastAngles = angles;
            lastServiceMode = isService;
            lastHeadStereo = options.headStereo;

            {
                std::lock_guard<std::mutex> lock(mutex);
                for (int i = 0; i < 3; ++i) {
                    if (chDirty[i] && !prepared[i].empty()) preparedCache[i] = prepared[i];
                }
            }
            if (options.individual) {
                // Only push channels with a new frame or changed rotation; wrist rotation must not re-encode/resend head.
                if (chDirty[0]) send(options.headStereo ? head : headSingle, prepared[0], options.headStereo ? "head" : "head_single");
                if (chDirty[1]) send(left, prepared[1], "left");
                if (chDirty[2]) send(right, prepared[2], "right");
            }
            // Combined layout expects 4 equal quarters (head L/R + wrist L/R); stereo head only.
            if (options.headStereo && options.combined && (chDirty[0] || chDirty[1] || chDirty[2]) &&
                !prepared[0].empty() && !prepared[1].empty() && !prepared[2].empty()) {
                const std::vector<uint8_t> combinedFrame =
                    composeCombined(prepared[0], prepared[1], prepared[2], options);
                send(combined, combinedFrame, "combined");
            }
            if (options.depthPreview) {
                void* depthSockets[3] = {headDepth, leftDepth, rightDepth};
                const char* depthLabels[3] = {"head_depth", "left_depth", "right_depth"};
                const int depthAngles[3] = {angles.headLeft, angles.wristLeft, angles.wristRight};
                for (int i = 0; i < 3; ++i) {
                    if (!depthSockets[i] || depthSnap[i].empty()) continue;
                    // Re-encode depth preview only when a new frame arrives or rotation changes.
                    if (curDepthVersion[i] == seenDepthVersion[i] && depthAngles[i] == lastDepthAngles[i]) {
                        continue;
                    }
                    const std::vector<uint8_t> vis =
                        visualizeDepth(depthSnap[i], depthWsnap[i], depthHsnap[i], depthAngles[i], options);
                    send(depthSockets[i], vis, depthLabels[i]);
                    seenDepthVersion[i] = curDepthVersion[i];
                    lastDepthAngles[i] = depthAngles[i];
                }
            }
            const int previewFps = std::max(1, options.fps);
            const auto period = std::chrono::microseconds(1000000 / previewFps);
            nextTick += period;
            const auto now = std::chrono::steady_clock::now();
            if (nextTick <= now) {
                nextTick = now + period;
            }
            std::this_thread::sleep_until(nextTick);
        }
    }
};

PreviewPublisher::PreviewPublisher() : impl_(std::make_unique<Impl>()) {}

PreviewPublisher::~PreviewPublisher() { stop(); }

void PreviewPublisher::setOptions(const PreviewOptions& options) {
    CameraRotations rot;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        impl_->opts_ = options;
    }
    {
        std::lock_guard<std::mutex> lock(impl_->rotationMutex);
        rot = impl_->rotation;
    }
    impl_->notifyRotationCallback(rot, options.headStereo);
}

void PreviewPublisher::setRotations(const CameraRotations& rotations, const std::string& rotationMode) {
    bool headStereo = true;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        headStereo = impl_->opts_.headStereo;
    }
    bool changed = false;
    {
        std::lock_guard<std::mutex> lock(impl_->rotationMutex);
        const std::string normalized = (rotationMode == "service") ? "service" : "preview";
        if (impl_->rotationMode != normalized ||
            impl_->rotation.headLeft != rotations.headLeft ||
            impl_->rotation.headRight != rotations.headRight ||
            impl_->rotation.wristLeft != rotations.wristLeft ||
            impl_->rotation.wristRight != rotations.wristRight) {
            impl_->rotation = rotations;
            impl_->rotationMode = normalized;
            changed = true;
        }
    }
    if (changed) {
        impl_->notifyRotationCallback(rotations, headStereo);
    }
}

void PreviewPublisher::setRotationMode(const std::string& rotationMode) {
    CameraRotations rot;
    bool headStereo = true;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        headStereo = impl_->opts_.headStereo;
    }
    {
        std::lock_guard<std::mutex> lock(impl_->rotationMutex);
        const std::string normalized = (rotationMode == "service") ? "service" : "preview";
        if (impl_->rotationMode == normalized) return;
        impl_->rotationMode = normalized;
        rot = impl_->rotation;
    }
    impl_->notifyRotationCallback(rot, headStereo);
}

void PreviewPublisher::setRotationCallback(RotationCallback cb) {
    std::lock_guard<std::mutex> lock(impl_->rotationMutex);
    impl_->rotationCallback = std::move(cb);
}

CameraRotations PreviewPublisher::rotations() const {
    std::lock_guard<std::mutex> lock(impl_->rotationMutex);
    return impl_->rotation;
}

bool PreviewPublisher::running() const { return impl_->running.load(); }

bool PreviewPublisher::start(std::string& err) {
    if (impl_->running.load()) return true;
    impl_->context = zmq_ctx_new();
    if (!impl_->context) {
        err = "preview publisher: zmq_ctx_new failed";
        return false;
    }
    if (impl_->opts_.combined) impl_->combined = impl_->openSocket(impl_->opts_.combinedPort, "combined");
    if (impl_->opts_.individual) {
        // Bind both head ports so switching between stereo and d435i needs no restart.
        impl_->head = impl_->openSocket(impl_->opts_.headPort, "head");
        impl_->headSingle = impl_->openSocket(impl_->opts_.headSinglePort, "head_single");
        impl_->left = impl_->openSocket(impl_->opts_.leftPort, "left");
        impl_->right = impl_->openSocket(impl_->opts_.rightPort, "right");
        if (!impl_->head || !impl_->left || !impl_->right) {
            NXIS_LOGW("preview publisher: some preview ports unavailable; remaining streams still run");
        }
    }
    if (impl_->opts_.depthPreview) {
        impl_->headDepth = impl_->openSocket(impl_->opts_.headDepthPort, "head_depth");
        impl_->leftDepth = impl_->openSocket(impl_->opts_.leftDepthPort, "left_depth");
        impl_->rightDepth = impl_->openSocket(impl_->opts_.rightDepthPort, "right_depth");
    }
    if (!impl_->combined && !impl_->head && !impl_->headSingle && !impl_->left && !impl_->right &&
        !impl_->headDepth) {
        err = "preview publisher: no preview port could be bound";
        stop();
        return false;
    }
    impl_->running.store(true);
    impl_->worker = std::thread(&Impl::loop, impl_.get());
    return true;
}

void PreviewPublisher::stop() {
    if (impl_->running.exchange(false)) {
        if (impl_->worker.joinable()) impl_->worker.join();
    }
    for (void** socket : {&impl_->combined, &impl_->head, &impl_->headSingle, &impl_->left, &impl_->right,
                          &impl_->headDepth, &impl_->leftDepth, &impl_->rightDepth}) {
        if (*socket) {
            int linger = 0;
            zmq_setsockopt(*socket, ZMQ_LINGER, &linger, sizeof(linger));
            zmq_close(*socket);
            *socket = nullptr;
        }
    }
    if (impl_->context) {
        zmq_ctx_term(impl_->context);
        impl_->context = nullptr;
    }
}

void PreviewPublisher::publish(uint8_t imageId, const uint8_t* data, size_t size) {
    int index = -1;
    if (imageId == static_cast<uint8_t>(ImageId::HeadStereo) ||
        imageId == static_cast<uint8_t>(ImageId::HeadRgb)) index = 0;
    else if (imageId == static_cast<uint8_t>(ImageId::LeftRgb)) index = 1;
    else if (imageId == static_cast<uint8_t>(ImageId::RightRgb)) index = 2;
    if (index < 0 || !data || size == 0) return;
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->latest[index].assign(data, data + size);
    impl_->rawVersion[index]++;
    impl_->has[index] = true;
}

bool PreviewPublisher::latestFrame(const std::string& channel, std::vector<uint8_t>& jpeg) const {
    int index = channel == "head" ? 0 : (channel == "left" ? 1 : (channel == "right" ? 2 : -1));
    if (index < 0) return false;
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->preparedCache[index].empty()) {
        jpeg = impl_->preparedCache[index];
        return true;
    }
    if (!impl_->has[index]) return false;
    jpeg = impl_->latest[index];
    return true;
}

void PreviewPublisher::publishDepth(uint8_t imageId, int width, int height, const uint8_t* z16, size_t size) {
    if (!z16 || width <= 0 || height <= 0 || size != static_cast<size_t>(width) * height * 2) return;
    int index = -1;
    if (imageId == static_cast<uint8_t>(ImageId::HeadDepth)) index = 0;
    else if (imageId == static_cast<uint8_t>(ImageId::LeftDepth)) index = 1;
    else if (imageId == static_cast<uint8_t>(ImageId::RightDepth)) index = 2;
    if (index < 0) return;
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->latestDepth[index].assign(z16, z16 + size);
    impl_->depthVersion[index]++;
    impl_->depthW[index] = width;
    impl_->depthH[index] = height;
    impl_->hasDepth[index] = true;
}

}  // namespace nxis
