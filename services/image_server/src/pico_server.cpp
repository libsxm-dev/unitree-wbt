#include "pico_server.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <map>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "common.h"
#include "turbojpeg.h"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/avutil.h>
#include <libavutil/imgutils.h>
#include <libavutil/opt.h>
#include <libswscale/swscale.h>
}

namespace nxis {
namespace {

using Clock = std::chrono::steady_clock;

constexpr int kMaxPixels = 4096 * 2304;
constexpr uint32_t kMaxWrapperBodyBytes = 10u * 1024u * 1024u;
constexpr uint8_t kProtoMagic0 = 0xCA;
constexpr uint8_t kProtoMagic1 = 0xFE;
constexpr uint8_t kProtoVersion = 1;

std::string avError(int errnum) {
    char errbuf[AV_ERROR_MAX_STRING_SIZE] = {0};
    av_strerror(errnum, errbuf, sizeof(errbuf));
    return std::string(errbuf);
}

std::string toUpper(std::string s) {
    for (char& c : s) {
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    }
    return s;
}

std::string joinStrings(const std::vector<std::string>& values, const std::string& sep) {
    std::ostringstream oss;
    for (size_t i = 0; i < values.size(); ++i) {
        if (i > 0) oss << sep;
        oss << values[i];
    }
    return oss.str();
}

template <typename T>
T readLe(const std::vector<uint8_t>& data, size_t& offset) {
    if (offset + sizeof(T) > data.size()) {
        throw std::runtime_error("buffer too short");
    }
    T value{};
    std::memcpy(&value, data.data() + offset, sizeof(T));
    offset += sizeof(T);
    return value;
}

template <typename T>
void appendLe(std::vector<uint8_t>& out, T value) {
    const auto* p = reinterpret_cast<const uint8_t*>(&value);
    out.insert(out.end(), p, p + sizeof(T));
}

std::string readCompactString(const std::vector<uint8_t>& data, size_t& offset) {
    if (offset >= data.size()) {
        throw std::runtime_error("invalid compact string offset");
    }
    const uint8_t len = data[offset++];
    if (offset + len > data.size()) {
        throw std::runtime_error("compact string exceeds buffer");
    }
    std::string s(reinterpret_cast<const char*>(data.data() + offset), len);
    offset += len;
    return s;
}

void appendCompactString(std::vector<uint8_t>& out, const std::string& s) {
    if (s.size() > 255) {
        throw std::runtime_error("compact string too long");
    }
    out.push_back(static_cast<uint8_t>(s.size()));
    out.insert(out.end(), s.begin(), s.end());
}

bool waitForWritable(int fd, std::chrono::milliseconds timeout) {
    fd_set wfds;
    FD_ZERO(&wfds);
    FD_SET(fd, &wfds);

    timeval tv{};
    tv.tv_sec = static_cast<long>(timeout.count() / 1000);
    tv.tv_usec = static_cast<long>((timeout.count() % 1000) * 1000);

    const int rc = ::select(fd + 1, nullptr, &wfds, nullptr, &tv);
    return rc > 0 && FD_ISSET(fd, &wfds);
}

bool sendAll(int fd, const uint8_t* data, size_t len, const std::atomic<bool>& stopRequested,
             std::string* error = nullptr) {
    size_t sent = 0;
    const auto deadline = Clock::now() + std::chrono::seconds(8);

    while (sent < len) {
        if (stopRequested.load()) {
            if (error) *error = "stop requested";
            return false;
        }
        const ssize_t n = ::send(fd, data + sent, len - sent, MSG_NOSIGNAL);
        if (n < 0) {
            if (errno == EINTR) continue;
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                if (Clock::now() >= deadline) {
                    if (error) {
                        *error = "send timeout after " + std::to_string(sent) + "/" +
                                 std::to_string(len) + " bytes";
                    }
                    return false;
                }
                waitForWritable(fd, std::chrono::milliseconds(200));
                continue;
            }
            if (error) {
                *error = "send failed after " + std::to_string(sent) + "/" +
                         std::to_string(len) + " bytes: " + std::string(std::strerror(errno));
            }
            return false;
        }
        if (n == 0) {
            if (error) {
                *error = "send returned 0 after " + std::to_string(sent) + "/" +
                         std::to_string(len) + " bytes";
            }
            return false;
        }
        sent += static_cast<size_t>(n);
    }
    return true;
}

bool connectWithTimeout(int fd, const sockaddr* addr, socklen_t addrLen, int timeoutSec) {
    const int oldFlags = ::fcntl(fd, F_GETFL, 0);
    if (oldFlags < 0) return false;
    if (::fcntl(fd, F_SETFL, oldFlags | O_NONBLOCK) != 0) return false;

    int rc = ::connect(fd, addr, addrLen);
    if (rc == 0) {
        ::fcntl(fd, F_SETFL, oldFlags);
        return true;
    }
    if (errno != EINPROGRESS) {
        ::fcntl(fd, F_SETFL, oldFlags);
        return false;
    }

    fd_set wfds;
    FD_ZERO(&wfds);
    FD_SET(fd, &wfds);
    timeval tv{};
    tv.tv_sec = timeoutSec;
    tv.tv_usec = 0;

    rc = ::select(fd + 1, nullptr, &wfds, nullptr, &tv);
    if (rc <= 0) {
        ::fcntl(fd, F_SETFL, oldFlags);
        errno = (rc == 0) ? ETIMEDOUT : errno;
        return false;
    }

    int soError = 0;
    socklen_t soErrorLen = sizeof(soError);
    if (::getsockopt(fd, SOL_SOCKET, SO_ERROR, &soError, &soErrorLen) != 0 || soError != 0) {
        ::fcntl(fd, F_SETFL, oldFlags);
        errno = soError ? soError : ECONNREFUSED;
        return false;
    }

    ::fcntl(fd, F_SETFL, oldFlags);
    return true;
}

bool recvExact(int fd, uint8_t* data, size_t len) {
    size_t got = 0;
    while (got < len) {
        const ssize_t n = ::recv(fd, data + got, len - got, 0);
        if (n < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (n == 0) return false;
        got += static_cast<size_t>(n);
    }
    return true;
}

std::pair<std::string, std::vector<uint8_t>> readWrappedProtocol(int fd) {
    uint8_t header[4] = {0};
    if (!recvExact(fd, header, sizeof(header))) {
        throw std::runtime_error("socket closed while receiving wrapper header");
    }

    uint32_t bodyLenNet = 0;
    std::memcpy(&bodyLenNet, header, sizeof(bodyLenNet));
    const uint32_t bodyLen = ntohl(bodyLenNet);
    if (bodyLen == 0 || bodyLen > kMaxWrapperBodyBytes) {
        throw std::runtime_error("invalid wrapper body length: " + std::to_string(bodyLen));
    }

    std::vector<uint8_t> body(bodyLen);
    if (!recvExact(fd, body.data(), body.size())) {
        throw std::runtime_error("socket closed while receiving wrapper body");
    }

    size_t offset = 0;
    const uint32_t cmdLen = readLe<uint32_t>(body, offset);
    if (offset + cmdLen > body.size()) {
        throw std::runtime_error("invalid command length");
    }
    std::string command(reinterpret_cast<const char*>(body.data() + offset), cmdLen);
    offset += cmdLen;

    const uint32_t dataLen = readLe<uint32_t>(body, offset);
    if (offset + dataLen > body.size()) {
        throw std::runtime_error("invalid data length");
    }
    const auto dataBegin = body.begin() + static_cast<std::ptrdiff_t>(offset);
    const auto dataEnd = body.begin() + static_cast<std::ptrdiff_t>(offset + dataLen);
    std::vector<uint8_t> data(dataBegin, dataEnd);
    return {command, data};
}

// ---- RGB24 image utilities (bundled libturbojpeg; avoids OpenCV dependency) ----

struct RgbImage {
    int width = 0;
    int height = 0;
    std::vector<uint8_t> rgb;
};

bool decodeJpegToRgb(const uint8_t* data, size_t size, RgbImage& out) {
    if (!data || size == 0) return false;
    tjhandle handle = tj3Init(TJINIT_DECOMPRESS);
    if (!handle) return false;
    tj3Set(handle, TJPARAM_MAXPIXELS, kMaxPixels);
    bool ok = false;
    if (tj3DecompressHeader(handle, data, size) == 0) {
        const int w = tj3Get(handle, TJPARAM_JPEGWIDTH);
        const int h = tj3Get(handle, TJPARAM_JPEGHEIGHT);
        if (w > 0 && h > 0 && w * h <= kMaxPixels) {
            out.width = w;
            out.height = h;
            out.rgb.resize(static_cast<size_t>(w) * h * 3);
            if (tj3Decompress8(handle, data, size, out.rgb.data(), w * 3, TJPF_RGB) == 0) {
                ok = true;
            }
        }
    }
    tj3Destroy(handle);
    return ok;
}

RgbImage rotateImage(const RgbImage& src, int angle) {
    if (angle == 0) return src;
    RgbImage dst;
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
            int dx = x;
            int dy = y;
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

RgbImage scaleImage(const RgbImage& src, int width, int height) {
    RgbImage dst;
    dst.width = width;
    dst.height = height;
    dst.rgb.resize(static_cast<size_t>(width) * height * 3);
    for (int y = 0; y < height; ++y) {
        const int sy = std::min(src.height - 1,
                                static_cast<int>((static_cast<long long>(y) * src.height) / height));
        for (int x = 0; x < width; ++x) {
            const int sx = std::min(src.width - 1,
                                    static_cast<int>((static_cast<long long>(x) * src.width) / width));
            const uint8_t* s = src.rgb.data() + (static_cast<size_t>(sy) * src.width + sx) * 3;
            uint8_t* d = dst.rgb.data() + (static_cast<size_t>(y) * width + x) * 3;
            d[0] = s[0];
            d[1] = s[1];
            d[2] = s[2];
        }
    }
    return dst;
}

RgbImage fitImage(const RgbImage& src, int targetW, int targetH) {
    double scale = 1.0;
    if (src.width > 0 && src.height > 0) {
        scale = std::min(static_cast<double>(targetW) / src.width,
                         static_cast<double>(targetH) / src.height);
    }
    const RgbImage scaled = scaleImage(src, std::max(1, static_cast<int>(src.width * scale)),
                                       std::max(1, static_cast<int>(src.height * scale)));
    RgbImage canvas;
    canvas.width = targetW;
    canvas.height = targetH;
    canvas.rgb.assign(static_cast<size_t>(targetW) * targetH * 3, 0);
    const int ox = (targetW - scaled.width) / 2;
    const int oy = (targetH - scaled.height) / 2;
    for (int y = 0; y < scaled.height; ++y) {
        const uint8_t* s = scaled.rgb.data() + static_cast<size_t>(y) * scaled.width * 3;
        uint8_t* d = canvas.rgb.data() +
                     (static_cast<size_t>(oy + y) * targetW + static_cast<size_t>(ox)) * 3;
        std::memcpy(d, s, static_cast<size_t>(scaled.width) * 3);
    }
    return canvas;
}

RgbImage hconcatTwo(const RgbImage& left, const RgbImage& right) {
    RgbImage out;
    out.width = left.width + right.width;
    out.height = std::max(left.height, right.height);
    out.rgb.assign(static_cast<size_t>(out.width) * out.height * 3, 0);
    for (int y = 0; y < left.height; ++y) {
        std::memcpy(out.rgb.data() + static_cast<size_t>(y) * out.width * 3,
                    left.rgb.data() + static_cast<size_t>(y) * left.width * 3,
                    static_cast<size_t>(left.width) * 3);
    }
    for (int y = 0; y < right.height; ++y) {
        std::memcpy(out.rgb.data() + (static_cast<size_t>(y) * out.width + left.width) * 3,
                    right.rgb.data() + static_cast<size_t>(y) * right.width * 3,
                    static_cast<size_t>(right.width) * 3);
    }
    return out;
}

bool extractStereoHalf(const RgbImage& stereo, int half, RgbImage& out) {
    const int halfW = stereo.width / 2;
    if (halfW <= 0 || stereo.height <= 0) return false;
    out.width = halfW;
    out.height = stereo.height;
    out.rgb.resize(static_cast<size_t>(halfW) * stereo.height * 3);
    for (int y = 0; y < stereo.height; ++y) {
        std::memcpy(out.rgb.data() + static_cast<size_t>(y) * halfW * 3,
                    stereo.rgb.data() +
                        (static_cast<size_t>(y) * stereo.width + static_cast<size_t>(half) * halfW) * 3,
                    static_cast<size_t>(halfW) * 3);
    }
    return true;
}

RgbImage applyHeadRotation(const RgbImage& src, int leftAngle, int rightAngle, bool headStereo) {
    if (!headStereo) {
        return rotateImage(src, leftAngle);
    }
    if (leftAngle == 0 && rightAngle == 0) {
        return src;
    }
    RgbImage left, right;
    if (!extractStereoHalf(src, 0, left) || !extractStereoHalf(src, 1, right)) {
        return src;
    }
    RgbImage rLeft = rotateImage(left, leftAngle);
    RgbImage rRight = rotateImage(right, rightAngle);
    if (rLeft.width != rRight.width || rLeft.height != rRight.height) {
        const int boxW = std::max(rLeft.width, rRight.width);
        const int boxH = std::max(rLeft.height, rRight.height);
        rLeft = fitImage(rLeft, boxW, boxH);
        rRight = fitImage(rRight, boxW, boxH);
    }
    return hconcatTwo(rLeft, rRight);
}

// ---- H.264 encoder (parameters match legacy wbc_nx/image_server/src/main.cpp) ----

class H264Encoder {
public:
    H264Encoder(int width, int height, int fps, int bitrate)
        : width_(width),
          height_(height),
          fps_(std::max(1, fps)),
          bitrate_(bitrate > 0 ? bitrate : 4000000) {}

    ~H264Encoder() { close(); }

    H264Encoder(const H264Encoder&) = delete;
    H264Encoder& operator=(const H264Encoder&) = delete;

    const std::string& codecName() const { return codecName_; }

    bool open(std::string& err) {
        const AVCodec* codec = avcodec_find_encoder_by_name("libx264");
        if (!codec) {
            codec = avcodec_find_encoder(AV_CODEC_ID_H264);
        }
        if (!codec) {
            err = "H264 encoder not found (install libx264 / libavcodec)";
            return false;
        }
        codecName_ = codec->name ? codec->name : "h264";

        ctx_ = avcodec_alloc_context3(codec);
        if (!ctx_) {
            err = "avcodec_alloc_context3 failed";
            return false;
        }

        const int gop = fps_ >= 15 ? 15 : fps_;
        ctx_->width = width_;
        ctx_->height = height_;
        ctx_->time_base = AVRational{1, fps_};
        ctx_->framerate = AVRational{fps_, 1};
        ctx_->pix_fmt = AV_PIX_FMT_YUV420P;
        ctx_->bit_rate = bitrate_;
        ctx_->gop_size = gop;
        ctx_->max_b_frames = 0;

        if (ctx_->priv_data) {
            av_opt_set(ctx_->priv_data, "preset", "ultrafast", 0);
            av_opt_set(ctx_->priv_data, "tune", "zerolatency", 0);
            av_opt_set(ctx_->priv_data, "profile", "baseline", 0);
            av_opt_set(ctx_->priv_data, "bf", "0", 0);
            const std::string params =
                "repeat-headers=1:keyint=" + std::to_string(gop) +
                ":min-keyint=" + std::to_string(gop) +
                ":scenecut=0:aud=1:annexb=1:bframes=0:slice-max-size=60000";
            av_opt_set(ctx_->priv_data, "x264-params", params.c_str(), 0);
            av_opt_set(ctx_->priv_data, "forced-idr", "1", 0);
        }

        int rc = avcodec_open2(ctx_, codec, nullptr);
        if (rc < 0) {
            err = "avcodec_open2(" + codecName_ + ") failed: " + avError(rc);
            close();
            return false;
        }

        frame_ = av_frame_alloc();
        packet_ = av_packet_alloc();
        if (!frame_ || !packet_) {
            err = "av_frame_alloc/av_packet_alloc failed";
            close();
            return false;
        }

        frame_->format = ctx_->pix_fmt;
        frame_->width = ctx_->width;
        frame_->height = ctx_->height;
        rc = av_frame_get_buffer(frame_, 32);
        if (rc < 0) {
            err = "av_frame_get_buffer failed: " + avError(rc);
            close();
            return false;
        }

        return true;
    }

    bool encodeRgb(const RgbImage& rgb, std::vector<std::vector<uint8_t>>& packets, std::string* err = nullptr) {
        if (!ctx_ || !frame_ || !packet_) {
            if (err) *err = "encoder not open";
            return false;
        }
        if (rgb.width <= 0 || rgb.height <= 0 || rgb.rgb.size() < static_cast<size_t>(rgb.width) * rgb.height * 3) {
            if (err) *err = "invalid RGB input frame";
            return false;
        }
        if (!ensureSws(rgb.width, rgb.height, err)) {
            return false;
        }

        int rc = av_frame_make_writable(frame_);
        if (rc < 0) {
            if (err) *err = "av_frame_make_writable failed: " + avError(rc);
            return false;
        }

        const uint8_t* srcSlices[1] = {rgb.rgb.data()};
        int srcStride[1] = {rgb.width * 3};
        sws_scale(sws_, srcSlices, srcStride, 0, rgb.height, frame_->data, frame_->linesize);
        frame_->pts = pts_++;

        return sendFrame(frame_, packets, err);
    }

    bool flush(std::vector<std::vector<uint8_t>>& packets) {
        if (!ctx_) return false;
        return sendFrame(nullptr, packets, nullptr);
    }

private:
    bool ensureSws(int srcW, int srcH, std::string* err) {
        if (sws_ && swsSrcW_ == srcW && swsSrcH_ == srcH) {
            return true;
        }
        if (sws_) {
            sws_freeContext(sws_);
            sws_ = nullptr;
        }
        sws_ = sws_getContext(srcW, srcH, AV_PIX_FMT_RGB24, width_, height_, AV_PIX_FMT_YUV420P,
                              SWS_BILINEAR, nullptr, nullptr, nullptr);
        if (!sws_) {
            if (err) *err = "sws_getContext failed";
            return false;
        }
        swsSrcW_ = srcW;
        swsSrcH_ = srcH;
        return true;
    }

    bool sendFrame(AVFrame* frame, std::vector<std::vector<uint8_t>>& packets, std::string* err) {
        int rc = avcodec_send_frame(ctx_, frame);
        if (rc < 0) {
            if (err) *err = "avcodec_send_frame failed: " + avError(rc);
            return false;
        }

        while (true) {
            rc = avcodec_receive_packet(ctx_, packet_);
            if (rc == AVERROR(EAGAIN) || rc == AVERROR_EOF) break;
            if (rc < 0) {
                if (err) *err = "avcodec_receive_packet failed: " + avError(rc);
                return false;
            }
            packets.emplace_back(packet_->data, packet_->data + packet_->size);
            av_packet_unref(packet_);
        }
        return true;
    }

    void close() {
        if (sws_) {
            sws_freeContext(sws_);
            sws_ = nullptr;
        }
        swsSrcW_ = 0;
        swsSrcH_ = 0;
        if (packet_) av_packet_free(&packet_);
        if (frame_) av_frame_free(&frame_);
        if (ctx_) avcodec_free_context(&ctx_);
    }

    int width_ = 0;
    int height_ = 0;
    int fps_ = 30;
    int bitrate_ = 4000000;
    int64_t pts_ = 0;
    std::string codecName_;
    AVCodecContext* ctx_ = nullptr;
    AVFrame* frame_ = nullptr;
    AVPacket* packet_ = nullptr;
    SwsContext* sws_ = nullptr;
    int swsSrcW_ = 0;
    int swsSrcH_ = 0;
};

struct HeadFrameShared {
    mutable std::mutex mutex;
    std::vector<uint8_t> jpeg;
    uint64_t version = 0;
    CameraRotations rotations;
    bool headStereo = true;
};

class PicoStreamSession {
public:
    PicoStreamSession(uint64_t id,
                      uint64_t ownerClientId,
                      PicoCameraRequest req,
                      std::shared_ptr<HeadFrameShared> shared,
                      int statsIntervalSec)
        : id_(id),
          ownerClientId_(ownerClientId),
          req_(std::move(req)),
          shared_(std::move(shared)),
          statsIntervalSec_(statsIntervalSec) {}

    ~PicoStreamSession() { stop(); }

    uint64_t id() const { return id_; }
    uint64_t ownerClientId() const { return ownerClientId_; }
    std::string targetKey() const { return req_.ip + ":" + std::to_string(req_.port); }
    bool done() const { return done_.load(); }

    void start() {
        stopRequested_.store(false);
        done_.store(false);
        thread_ = std::thread(&PicoStreamSession::run, this);
    }

    void requestStop() { stopRequested_.store(true); }

    void stop() {
        stopRequested_.store(true);
        if (thread_.joinable()) {
            thread_.join();
        }
    }

private:
    bool sendPacketWithLength(int fd, const std::vector<uint8_t>& payload, std::string* error) const {
        const uint32_t n = htonl(static_cast<uint32_t>(payload.size()));
        if (!sendAll(fd, reinterpret_cast<const uint8_t*>(&n), sizeof(n), stopRequested_, error)) {
            return false;
        }
        return sendAll(fd, payload.data(), payload.size(), stopRequested_, error);
    }

    void run() {
        setCurrentThreadName("pico_h264");
        int width = req_.width > 0 ? req_.width : 2160;
        int height = req_.height > 0 ? req_.height : 810;
        const int fps = req_.fps > 0 ? req_.fps : 60;
        const int bitrate = req_.bitrate > 0 ? req_.bitrate : 20 * 1024 * 1024;

        if (width % 2 != 0) --width;
        if (height % 2 != 0) --height;
        if (width <= 0 || height <= 0) {
            NXIS_LOGE("[pico] session %llu invalid output size %dx%d",
                      static_cast<unsigned long long>(id_), width, height);
            done_.store(true);
            return;
        }

        const std::string target = req_.ip + ":" + std::to_string(req_.port);
        NXIS_LOGI("[pico] session %llu start -> %s camera=%s %dx%d@%dfps bitrate=%d codec=H264(annexb,4B-BE)",
                  static_cast<unsigned long long>(id_), target.c_str(), req_.camera.c_str(),
                  width, height, fps, bitrate);

        int fd = -1;
        try {
            fd = ::socket(AF_INET, SOCK_STREAM, 0);
            if (fd < 0) {
                throw std::runtime_error("socket create failed: " + std::string(std::strerror(errno)));
            }

            int one = 1;
            ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
            int sndbuf = 4 * 1024 * 1024;
            ::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));
            timeval ioTimeout{};
            ioTimeout.tv_sec = 5;
            ioTimeout.tv_usec = 0;
            ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &ioTimeout, sizeof(ioTimeout));
            ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &ioTimeout, sizeof(ioTimeout));

            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_port = htons(static_cast<uint16_t>(req_.port));
            if (::inet_pton(AF_INET, req_.ip.c_str(), &addr.sin_addr) != 1) {
                throw std::runtime_error("invalid target ip: " + req_.ip);
            }

            if (!connectWithTimeout(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr), 5)) {
                throw std::runtime_error("connect " + target + " failed: " + std::string(std::strerror(errno)));
            }

            H264Encoder encoder(width, height, fps, bitrate);
            std::string encErr;
            if (!encoder.open(encErr)) {
                throw std::runtime_error(encErr);
            }
            NXIS_LOGI("[pico] session %llu connected -> %s encoder=%s pix_fmt=YUV420P",
                      static_cast<unsigned long long>(id_), target.c_str(), encoder.codecName().c_str());

            // Match legacy behavior: wait 350 ms after connect so the PICO decoder is ready.
            for (int i = 0; i < 7 && !stopRequested_.load(); ++i) {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }

            const auto interval = std::chrono::duration<double>(1.0 / static_cast<double>(std::max(fps, 1)));
            auto lastStats = Clock::now();
            uint64_t statFrames = 0;
            uint64_t statPackets = 0;
            uint64_t statBytes = 0;
            uint64_t lastJpegVersion = 0;
            int lastLeftRot = -1;
            int lastRightRot = -1;
            bool lastStereo = true;
            RgbImage cachedRgb;
            bool haveCached = false;

            while (!stopRequested_.load()) {
                const auto loopStart = Clock::now();

                std::vector<uint8_t> jpeg;
                uint64_t curVersion = 0;
                CameraRotations rots{};
                bool headStereo = true;
                {
                    std::lock_guard<std::mutex> lock(shared_->mutex);
                    curVersion = shared_->version;
                    rots = shared_->rotations;
                    headStereo = shared_->headStereo;
                    if (curVersion != lastJpegVersion && !shared_->jpeg.empty()) {
                        jpeg = shared_->jpeg;
                    }
                }

                const bool rotChanged = (rots.headLeft != lastLeftRot || rots.headRight != lastRightRot ||
                                         headStereo != lastStereo);
                if (!jpeg.empty()) {
                    RgbImage decoded;
                    if (decodeJpegToRgb(jpeg.data(), jpeg.size(), decoded)) {
                        cachedRgb = applyHeadRotation(decoded, rots.headLeft, rots.headRight, headStereo);
                        haveCached = true;
                        lastJpegVersion = curVersion;
                        lastLeftRot = rots.headLeft;
                        lastRightRot = rots.headRight;
                        lastStereo = headStereo;
                    }
                } else if (rotChanged && haveCached) {
                    // Re-fetch current JPEG to apply new angles when only rotation changed.
                    std::vector<uint8_t> latestJpeg;
                    {
                        std::lock_guard<std::mutex> lock(shared_->mutex);
                        latestJpeg = shared_->jpeg;
                    }
                    if (!latestJpeg.empty()) {
                        RgbImage decoded;
                        if (decodeJpegToRgb(latestJpeg.data(), latestJpeg.size(), decoded)) {
                            cachedRgb = applyHeadRotation(decoded, rots.headLeft, rots.headRight, headStereo);
                            lastLeftRot = rots.headLeft;
                            lastRightRot = rots.headRight;
                            lastStereo = headStereo;
                        }
                    }
                }

                if (!haveCached) {
                    cachedRgb.width = width;
                    cachedRgb.height = height;
                    cachedRgb.rgb.assign(static_cast<size_t>(width) * height * 3, 0);
                    haveCached = true;
                }

                std::vector<std::vector<uint8_t>> packets;
                if (!encoder.encodeRgb(cachedRgb, packets, &encErr)) {
                    NXIS_LOGW("[pico] session %llu encode failed: %s",
                              static_cast<unsigned long long>(id_), encErr.c_str());
                } else {
                    ++statFrames;
                    for (const auto& payload : packets) {
                        if (payload.empty()) continue;
                        std::string sendErr;
                        if (!sendPacketWithLength(fd, payload, &sendErr)) {
                            throw std::runtime_error("send H264 access unit failed, packet_size=" +
                                                     std::to_string(payload.size()) + ", " + sendErr);
                        }
                        ++statPackets;
                        statBytes += payload.size();
                    }
                }

                const auto now = Clock::now();
                if (statsIntervalSec_ > 0 &&
                    now - lastStats >= std::chrono::seconds(statsIntervalSec_)) {
                    const double sec = std::chrono::duration<double>(now - lastStats).count();
                    NXIS_LOGI("[pico] session %llu -> %s %s %dx%d rot=(l=%d,r=%d): "
                              "out %.1f fps, %.1f pkt/s, %.2f Mbit/s",
                              static_cast<unsigned long long>(id_), target.c_str(),
                              encoder.codecName().c_str(), width, height,
                              rots.headLeft, rots.headRight,
                              statFrames / sec, statPackets / sec, statBytes * 8.0 / 1e6 / sec);
                    lastStats = now;
                    statFrames = 0;
                    statPackets = 0;
                    statBytes = 0;
                }

                const auto elapsed = Clock::now() - loopStart;
                if (elapsed < interval) {
                    std::this_thread::sleep_for(interval - elapsed);
                }
            }

            std::vector<std::vector<uint8_t>> packets;
            if (encoder.flush(packets)) {
                for (const auto& payload : packets) {
                    if (!payload.empty()) {
                        std::string sendErr;
                        sendPacketWithLength(fd, payload, &sendErr);
                    }
                }
            }
        } catch (const std::exception& e) {
            if (!stopRequested_.load()) {
                NXIS_LOGW("[pico] session %llu (%s) error: %s",
                          static_cast<unsigned long long>(id_), target.c_str(), e.what());
            }
        }

        if (fd >= 0) {
            ::close(fd);
        }
        done_.store(true);
        NXIS_LOGI("[pico] session %llu stopped (%s)",
                  static_cast<unsigned long long>(id_), target.c_str());
    }

    uint64_t id_;
    uint64_t ownerClientId_;
    PicoCameraRequest req_;
    std::shared_ptr<HeadFrameShared> shared_;
    int statsIntervalSec_ = 5;
    std::atomic<bool> stopRequested_{false};
    std::atomic<bool> done_{false};
    std::thread thread_;
};

}  // namespace

PicoCameraRequest parsePicoCameraRequest(const std::vector<uint8_t>& data) {
    if (data.size() < 31) {
        throw std::runtime_error("camera request too short");
    }

    size_t offset = 0;
    if (data[offset++] != kProtoMagic0 || data[offset++] != kProtoMagic1) {
        throw std::runtime_error("invalid magic");
    }
    const uint8_t version = data[offset++];
    if (version != kProtoVersion) {
        throw std::runtime_error("unsupported protocol version: " + std::to_string(version));
    }

    PicoCameraRequest req;
    req.width = readLe<int32_t>(data, offset);
    req.height = readLe<int32_t>(data, offset);
    req.fps = readLe<int32_t>(data, offset);
    req.bitrate = readLe<int32_t>(data, offset);
    req.enableMvHevc = readLe<int32_t>(data, offset);
    req.renderMode = readLe<int32_t>(data, offset);
    req.port = readLe<int32_t>(data, offset);
    req.camera = readCompactString(data, offset);
    req.ip = readCompactString(data, offset);
    return req;
}

std::vector<uint8_t> buildPicoCameraRequestPayload(const PicoCameraRequest& req) {
    std::vector<uint8_t> out;
    out.push_back(kProtoMagic0);
    out.push_back(kProtoMagic1);
    out.push_back(kProtoVersion);
    appendLe<int32_t>(out, req.width);
    appendLe<int32_t>(out, req.height);
    appendLe<int32_t>(out, req.fps);
    appendLe<int32_t>(out, req.bitrate);
    appendLe<int32_t>(out, req.enableMvHevc);
    appendLe<int32_t>(out, req.renderMode);
    appendLe<int32_t>(out, req.port);
    appendCompactString(out, req.camera);
    appendCompactString(out, req.ip);
    return out;
}

std::vector<uint8_t> buildPicoWrappedCommand(const std::string& cmd, const std::vector<uint8_t>& data) {
    std::vector<uint8_t> body;
    appendLe<uint32_t>(body, static_cast<uint32_t>(cmd.size()));
    body.insert(body.end(), cmd.begin(), cmd.end());
    appendLe<uint32_t>(body, static_cast<uint32_t>(data.size()));
    body.insert(body.end(), data.begin(), data.end());

    std::vector<uint8_t> framed;
    const uint32_t lenNet = htonl(static_cast<uint32_t>(body.size()));
    const auto* p = reinterpret_cast<const uint8_t*>(&lenNet);
    framed.insert(framed.end(), p, p + sizeof(lenNet));
    framed.insert(framed.end(), body.begin(), body.end());
    return framed;
}

std::vector<std::string> listLocalIPv4Addresses() {
    std::vector<std::string> ips;
    ifaddrs* ifaddr = nullptr;
    if (getifaddrs(&ifaddr) != 0) {
        return ips;
    }

    for (ifaddrs* ifa = ifaddr; ifa != nullptr; ifa = ifa->ifa_next) {
        if (!ifa->ifa_addr || ifa->ifa_addr->sa_family != AF_INET) continue;
        if (ifa->ifa_flags & IFF_LOOPBACK) continue;

        char buf[INET_ADDRSTRLEN] = {0};
        const auto* addr = reinterpret_cast<const sockaddr_in*>(ifa->ifa_addr);
        if (inet_ntop(AF_INET, &addr->sin_addr, buf, sizeof(buf))) {
            std::string ip(buf);
            if (std::find(ips.begin(), ips.end(), ip) == ips.end()) {
                ips.push_back(std::move(ip));
            }
        }
    }

    freeifaddrs(ifaddr);
    return ips;
}

struct PicoServer::Impl {
    PicoOptions opts;
    mutable std::mutex optsMutex;
    std::shared_ptr<HeadFrameShared> shared = std::make_shared<HeadFrameShared>();

    std::atomic<bool> running{false};
    int serverFd = -1;
    std::thread acceptThread;

    std::mutex clientsMutex;
    std::vector<std::shared_ptr<std::atomic<int>>> clients;
    std::vector<std::thread> clientThreads;
    std::atomic<uint64_t> nextClientId{1};

    mutable std::mutex sessionsMutex;
    std::vector<std::shared_ptr<PicoStreamSession>> sessions;
    std::atomic<uint64_t> nextSessionId{1};

    bool shouldServeCamera(const std::string& requestedRaw, const std::string& expectedRaw) const {
        const std::string requested = toUpper(requestedRaw);
        const std::string expected = toUpper(expectedRaw);
        if (requested == expected) return true;
        // XRobotoolkit's PICO4U source is named PICO4U in YAML, but serialized as "VR".
        return (expected == "VR" && requested == "PICO4U") ||
               (expected == "PICO4U" && requested == "VR");
    }

    std::string acceptedCameraLabel(const std::string& cameraName) const {
        const std::string upper = toUpper(cameraName);
        if (upper == "VR" || upper == "PICO4U") return "PICO4U/VR";
        return upper;
    }

    void reapFinishedSessionsLocked() {
        auto it = sessions.begin();
        while (it != sessions.end()) {
            if ((*it)->done()) {
                (*it)->stop();
                it = sessions.erase(it);
            } else {
                ++it;
            }
        }
    }

    void startSessionForClient(uint64_t clientId, const PicoCameraRequest& req) {
        const std::string target = req.ip + ":" + std::to_string(req.port);
        std::vector<std::shared_ptr<PicoStreamSession>> toStop;
        std::shared_ptr<PicoStreamSession> created;
        int statsSec = 5;
        {
            std::lock_guard<std::mutex> lock(optsMutex);
            statsSec = opts.statsIntervalSec;
        }
        {
            std::lock_guard<std::mutex> lock(sessionsMutex);
            reapFinishedSessionsLocked();
            // Replace the old session on duplicate OPEN_CAMERA or reconnect from the same ip:port;
            // keep distinct ip:port clients concurrent.
            auto it = sessions.begin();
            while (it != sessions.end()) {
                if ((*it)->ownerClientId() == clientId || (*it)->targetKey() == target) {
                    (*it)->requestStop();
                    toStop.push_back(*it);
                    it = sessions.erase(it);
                } else {
                    ++it;
                }
            }
            created = std::make_shared<PicoStreamSession>(nextSessionId.fetch_add(1), clientId, req,
                                                          shared, statsSec);
            sessions.push_back(created);
        }
        for (auto& old : toStop) {
            old->stop();
        }
        created->start();
    }

    void stopSessionsForClient(uint64_t clientId) {
        std::vector<std::shared_ptr<PicoStreamSession>> toStop;
        {
            std::lock_guard<std::mutex> lock(sessionsMutex);
            reapFinishedSessionsLocked();
            auto it = sessions.begin();
            while (it != sessions.end()) {
                if ((*it)->ownerClientId() == clientId) {
                    (*it)->requestStop();
                    toStop.push_back(*it);
                    it = sessions.erase(it);
                } else {
                    ++it;
                }
            }
        }
        for (auto& old : toStop) {
            old->stop();
        }
    }

    void stopAllSessions() {
        std::vector<std::shared_ptr<PicoStreamSession>> toStop;
        {
            std::lock_guard<std::mutex> lock(sessionsMutex);
            toStop.swap(sessions);
        }
        for (auto& s : toStop) {
            s->requestStop();
        }
        for (auto& s : toStop) {
            s->stop();
        }
    }

    void serveForever() {
        setCurrentThreadName("pico_ctrl");
        while (running.load()) {
            const int listenFd = serverFd;
            if (listenFd < 0) break;

            fd_set rfds;
            FD_ZERO(&rfds);
            FD_SET(listenFd, &rfds);
            timeval tv{};
            tv.tv_sec = 1;
            tv.tv_usec = 0;

            const int ready = ::select(listenFd + 1, &rfds, nullptr, nullptr, &tv);
            if (ready == 0) continue;
            if (ready < 0) {
                if (!running.load()) break;
                if (errno == EINTR) continue;
                NXIS_LOGW("[pico] ctrl select failed: %s", std::strerror(errno));
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                continue;
            }

            sockaddr_in clientAddr{};
            socklen_t len = sizeof(clientAddr);
            const int clientFd = ::accept(listenFd, reinterpret_cast<sockaddr*>(&clientAddr), &len);
            if (clientFd < 0) {
                if (!running.load()) break;
                if (errno == EINTR) continue;
                NXIS_LOGW("[pico] ctrl accept failed: %s", std::strerror(errno));
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                continue;
            }

            char ip[INET_ADDRSTRLEN] = {0};
            inet_ntop(AF_INET, &clientAddr.sin_addr, ip, sizeof(ip));
            const uint64_t clientId = nextClientId.fetch_add(1);
            NXIS_LOGI("[pico] ctrl client#%llu connected from %s:%u",
                      static_cast<unsigned long long>(clientId), ip, ntohs(clientAddr.sin_port));

            auto client = std::make_shared<std::atomic<int>>(clientFd);
            std::lock_guard<std::mutex> lk(clientsMutex);
            clients.push_back(client);
            clientThreads.emplace_back(&Impl::handleClient, this, clientId, client);
        }
    }

    void handleClient(uint64_t clientId, std::shared_ptr<std::atomic<int>> client) {
        try {
            while (running.load()) {
                const int fd = client->load();
                if (fd < 0) break;
                auto [command, data] = readWrappedProtocol(fd);

                std::string expectedCam;
                {
                    std::lock_guard<std::mutex> lock(optsMutex);
                    expectedCam = opts.cameraName;
                }

                if (command == "OPEN_CAMERA") {
                    PicoCameraRequest req = parsePicoCameraRequest(data);
                    NXIS_LOGI("[pico] client#%llu OPEN_CAMERA camera=%s target=%s:%d %dx%d@%dfps bitrate=%d",
                              static_cast<unsigned long long>(clientId), req.camera.c_str(),
                              req.ip.c_str(), req.port, req.width, req.height, req.fps, req.bitrate);

                    if (!shouldServeCamera(req.camera, expectedCam)) {
                        NXIS_LOGI("[pico] client#%llu ignore camera=%s expected=%s",
                                  static_cast<unsigned long long>(clientId), req.camera.c_str(),
                                  acceptedCameraLabel(expectedCam).c_str());
                        continue;
                    }
                    startSessionForClient(clientId, req);
                } else if (command == "CLOSE_CAMERA") {
                    NXIS_LOGI("[pico] client#%llu CLOSE_CAMERA",
                              static_cast<unsigned long long>(clientId));
                    stopSessionsForClient(clientId);
                } else {
                    NXIS_LOGW("[pico] client#%llu unknown command: %s",
                              static_cast<unsigned long long>(clientId), command.c_str());
                }
            }
        } catch (const std::exception& e) {
            const std::string msg = e.what();
            if (running.load() && msg.find("socket closed while receiving wrapper header") == std::string::npos) {
                NXIS_LOGW("[pico] client#%llu disconnected/error: %s",
                          static_cast<unsigned long long>(clientId), msg.c_str());
            }
        }

        // Stop only this client's stream sessions on disconnect.
        stopSessionsForClient(clientId);
        const int fd = client->exchange(-1);
        if (fd >= 0) {
            ::close(fd);
        }
        NXIS_LOGI("[pico] ctrl client#%llu closed", static_cast<unsigned long long>(clientId));
    }
};

PicoServer::PicoServer() : impl_(std::make_unique<Impl>()) {}

PicoServer::~PicoServer() { stop(); }

void PicoServer::setOptions(const PicoOptions& options) {
    std::lock_guard<std::mutex> lock(impl_->optsMutex);
    impl_->opts = options;
    std::lock_guard<std::mutex> frameLock(impl_->shared->mutex);
    impl_->shared->headStereo = options.headStereo;
}

void PicoServer::setRotations(const CameraRotations& rotations, bool headStereo) {
    std::lock_guard<std::mutex> lock(impl_->shared->mutex);
    impl_->shared->rotations = rotations;
    impl_->shared->headStereo = headStereo;
}

bool PicoServer::start(std::string& err) {
    if (impl_->running.load()) return true;

    PicoOptions opts;
    {
        std::lock_guard<std::mutex> lock(impl_->optsMutex);
        opts = impl_->opts;
    }
    if (!opts.enabled) {
        NXIS_LOGI("[pico] disabled by configuration");
        return true;
    }

    av_log_set_level(AV_LOG_WARNING);

    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        err = "pico ctrl: socket create failed: " + std::string(std::strerror(errno));
        return false;
    }

    int one = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(opts.port));
    if (opts.host == "0.0.0.0" || opts.host.empty()) {
        addr.sin_addr.s_addr = INADDR_ANY;
    } else if (::inet_pton(AF_INET, opts.host.c_str(), &addr.sin_addr) != 1) {
        ::close(fd);
        err = "pico ctrl: invalid listen host: " + opts.host;
        return false;
    }

    if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        ::close(fd);
        err = "pico ctrl: bind " + opts.host + ":" + std::to_string(opts.port) +
              " failed: " + std::string(std::strerror(errno));
        return false;
    }

    if (::listen(fd, 5) != 0) {
        ::close(fd);
        err = "pico ctrl: listen failed: " + std::string(std::strerror(errno));
        return false;
    }

    impl_->serverFd = fd;
    impl_->running.store(true);
    impl_->acceptThread = std::thread(&Impl::serveForever, impl_.get());

    NXIS_LOGI("[pico] ctrl listening on %s:%d (TCP wrapped OPEN_CAMERA/CLOSE_CAMERA, camera=%s, video=H264 Annex-B 4B-BE)",
              opts.host.c_str(), opts.port, impl_->acceptedCameraLabel(opts.cameraName).c_str());
    const auto ips = listLocalIPv4Addresses();
    if (!ips.empty()) {
        NXIS_LOGI("[pico] use one of these IPs in XRobotoolkit VR APP Listen dialog: %s",
                  joinStrings(ips, ", ").c_str());
    } else {
        NXIS_LOGW("[pico] no non-loopback IPv4 address found; check network before using VR APP Listen");
    }
    return true;
}

void PicoServer::stop() {
    if (!impl_->running.exchange(false)) return;

    if (impl_->serverFd >= 0) {
        ::shutdown(impl_->serverFd, SHUT_RDWR);
        ::close(impl_->serverFd);
        impl_->serverFd = -1;
    }

    impl_->stopAllSessions();

    if (impl_->acceptThread.joinable()) {
        impl_->acceptThread.join();
    }

    std::vector<std::shared_ptr<std::atomic<int>>> clients;
    std::vector<std::thread> threads;
    {
        std::lock_guard<std::mutex> lk(impl_->clientsMutex);
        clients = impl_->clients;
        threads.swap(impl_->clientThreads);
        impl_->clients.clear();
    }

    for (const auto& client : clients) {
        const int fd = client->exchange(-1);
        if (fd >= 0) {
            ::shutdown(fd, SHUT_RDWR);
            ::close(fd);
        }
    }
    for (auto& t : threads) {
        if (t.joinable()) t.join();
    }
    NXIS_LOGI("[pico] ctrl stopped");
}

bool PicoServer::running() const { return impl_->running.load(); }

size_t PicoServer::activeSessionCount() const {
    std::lock_guard<std::mutex> lock(impl_->sessionsMutex);
    size_t count = 0;
    for (const auto& s : impl_->sessions) {
        if (!s->done()) ++count;
    }
    return count;
}

int PicoServer::listenPort() const {
    std::lock_guard<std::mutex> lock(impl_->optsMutex);
    return impl_->opts.port;
}

void PicoServer::publishHeadJpeg(const uint8_t* data, size_t size) {
    if (!data || size == 0) return;
    std::lock_guard<std::mutex> lock(impl_->shared->mutex);
    impl_->shared->jpeg.assign(data, data + size);
    impl_->shared->version++;
}

}  // namespace nxis
