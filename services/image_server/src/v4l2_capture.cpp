#include "v4l2_capture.h"

#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstring>

#include "common.h"

namespace nxis {

namespace {

// Retry ioctl automatically if interrupted by a signal.
int xioctl(int fd, unsigned long request, void* arg) {
    int r;
    do {
        r = ioctl(fd, request, arg);
    } while (r == -1 && errno == EINTR);
    return r;
}

std::string fourccToString(uint32_t f) {
    char s[5] = {static_cast<char>(f & 0xff), static_cast<char>((f >> 8) & 0xff), static_cast<char>((f >> 16) & 0xff),
                 static_cast<char>((f >> 24) & 0xff), 0};
    for (int i = 0; i < 4; ++i) {
        if (s[i] < 32 || s[i] > 126) s[i] = '?';
    }
    return s;
}

V4l2Capture::OpenErrorClass classifyErrno(int e) {
    switch (e) {
        case ENOENT:
        case ENODEV:
        case ENXIO:
            return V4l2Capture::OpenErrorClass::DeviceMissing;
        case EBUSY:
            return V4l2Capture::OpenErrorClass::DeviceBusy;
        case EACCES:
        case EPERM:
            return V4l2Capture::OpenErrorClass::PermissionDenied;
        default:
            return V4l2Capture::OpenErrorClass::OpenFailed;
    }
}

}  // namespace

const char* V4l2Capture::errorClassName(OpenErrorClass cls) {
    switch (cls) {
        case OpenErrorClass::None:
            return "none";
        case OpenErrorClass::DeviceMissing:
            return "device_missing";
        case OpenErrorClass::DeviceBusy:
            return "device_busy";
        case OpenErrorClass::PermissionDenied:
            return "permission_denied";
        case OpenErrorClass::NotCaptureDevice:
            return "not_capture_device";
        case OpenErrorClass::OpenFailed:
            return "open_failed";
    }
    return "open_failed";
}

bool V4l2Capture::open(const Config& cfg, std::string& err) {
    close();
    lastErrorClass_ = OpenErrorClass::None;

    // Capture errno before doing anything else.
    auto fail = [&](const char* what) {
        const int e = errno;
        err = std::string(what) + ": " + errnoString(e);
        lastErrorClass_ = classifyErrno(e);
        close();
        return false;
    };
    auto failMsg = [&](const std::string& what, OpenErrorClass cls = OpenErrorClass::OpenFailed) {
        err = what;
        lastErrorClass_ = cls;
        close();
        return false;
    };

    // Non-blocking open lets poll() enforce capture timeouts if the device hangs.
    fd_ = ::open(cfg.device.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
        const int e = errno;
        err = "open " + cfg.device + ": " + errnoString(e);
        lastErrorClass_ = classifyErrno(e);
        return false;
    }

    struct stat st;
    if (fstat(fd_, &st) != 0) return fail("fstat");
    if (!S_ISCHR(st.st_mode)) {
        return failMsg(cfg.device + " is not a character device", OpenErrorClass::NotCaptureDevice);
    }

    v4l2_capability cap;
    std::memset(&cap, 0, sizeof(cap));
    if (xioctl(fd_, VIDIOC_QUERYCAP, &cap) < 0) return fail("VIDIOC_QUERYCAP");
    const uint32_t caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps : cap.capabilities;
    // Log driver/bus identity and capability bits: required when diagnosing "node exists but is not
    // a capture node" (e.g. a UVC metadata node picked up instead of the capture node).
    NXIS_LOGI("v4l2 %s: card='%s' driver='%s' bus_info='%s' caps=0x%08x capture=%d streaming=%d",
              cfg.device.c_str(), reinterpret_cast<const char*>(cap.card), reinterpret_cast<const char*>(cap.driver),
              reinterpret_cast<const char*>(cap.bus_info), caps, (caps & V4L2_CAP_VIDEO_CAPTURE) ? 1 : 0,
              (caps & V4L2_CAP_STREAMING) ? 1 : 0);
    if (!(caps & V4L2_CAP_VIDEO_CAPTURE)) {
        return failMsg(cfg.device + " is not a video capture device", OpenErrorClass::NotCaptureDevice);
    }
    if (!(caps & V4L2_CAP_STREAMING)) {
        return failMsg(cfg.device + " does not support streaming I/O (mmap)", OpenErrorClass::NotCaptureDevice);
    }

    // Pixel format: MJPEG at the requested resolution.
    v4l2_format fmt;
    std::memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = static_cast<uint32_t>(cfg.width);
    fmt.fmt.pix.height = static_cast<uint32_t>(cfg.height);
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
    fmt.fmt.pix.field = V4L2_FIELD_ANY;
    if (xioctl(fd_, VIDIOC_S_FMT, &fmt) < 0) return fail("VIDIOC_S_FMT");
    if (fmt.fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG && fmt.fmt.pix.pixelformat != V4L2_PIX_FMT_JPEG) {
        return failMsg("device does not provide MJPEG (driver selected '" + fourccToString(fmt.fmt.pix.pixelformat) +
                       "')");
    }
    width_ = static_cast<int>(fmt.fmt.pix.width);
    height_ = static_cast<int>(fmt.fmt.pix.height);

    // Frame rate; S_PARM failure is non-fatal as some drivers do not support it.
    fps_ = 0.0;
    v4l2_streamparm parm;
    std::memset(&parm, 0, sizeof(parm));
    parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    parm.parm.capture.timeperframe.numerator = 1;
    parm.parm.capture.timeperframe.denominator = static_cast<uint32_t>(cfg.fps > 0 ? cfg.fps : 30);
    if (xioctl(fd_, VIDIOC_S_PARM, &parm) == 0) {
        const v4l2_fract& tpf = parm.parm.capture.timeperframe;
        if (tpf.numerator > 0 && tpf.denominator > 0) {
            fps_ = static_cast<double>(tpf.denominator) / static_cast<double>(tpf.numerator);
        }
    }

    // Request and mmap capture buffers.
    v4l2_requestbuffers req;
    std::memset(&req, 0, sizeof(req));
    req.count = cfg.bufferCount < 2 ? 2 : cfg.bufferCount;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (xioctl(fd_, VIDIOC_REQBUFS, &req) < 0) return fail("VIDIOC_REQBUFS");
    if (req.count < 2) return failMsg("VIDIOC_REQBUFS: insufficient buffer memory");

    buffers_.reserve(req.count);
    for (uint32_t i = 0; i < req.count; ++i) {
        v4l2_buffer buf;
        std::memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        if (xioctl(fd_, VIDIOC_QUERYBUF, &buf) < 0) return fail("VIDIOC_QUERYBUF");

        void* p = mmap(nullptr, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, buf.m.offset);
        if (p == MAP_FAILED) return fail("mmap");
        Buffer b;
        b.start = p;
        b.length = buf.length;
        buffers_.push_back(b);
    }

    for (uint32_t i = 0; i < buffers_.size(); ++i) {
        v4l2_buffer buf;
        std::memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        if (xioctl(fd_, VIDIOC_QBUF, &buf) < 0) return fail("VIDIOC_QBUF");
    }

    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (xioctl(fd_, VIDIOC_STREAMON, &type) < 0) return fail("VIDIOC_STREAMON");
    streaming_ = true;
    return true;
}

void V4l2Capture::close() {
    if (fd_ >= 0 && streaming_) {
        int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        xioctl(fd_, VIDIOC_STREAMOFF, &type);  // Ignore failures if the device is already disconnected.
    }
    streaming_ = false;

    for (Buffer& b : buffers_) {
        if (b.start && b.start != MAP_FAILED) munmap(b.start, b.length);
    }
    buffers_.clear();

    if (fd_ >= 0) {
        // Close fd so the old videoN node is released before USB re-enumeration.
        ::close(fd_);
        fd_ = -1;
    }
}

V4l2Capture::GrabResult V4l2Capture::grab(std::vector<uint8_t>& out, int timeoutMs, std::string& err) {
    if (fd_ < 0 || !streaming_) {
        err = "device not open";
        return GrabResult::Error;
    }

    pollfd pfd;
    pfd.fd = fd_;
    pfd.events = POLLIN;
    pfd.revents = 0;
    int pr = poll(&pfd, 1, timeoutMs);
    if (pr < 0) {
        if (errno == EINTR) return GrabResult::Timeout;
        err = "poll: " + errnoString(errno);
        return GrabResult::Error;
    }
    if (pr == 0) return GrabResult::Timeout;
    if (!(pfd.revents & POLLIN)) {
        // POLLERR / POLLHUP / POLLNVAL: device unplugged or driver error.
        char tmp[64];
        snprintf(tmp, sizeof(tmp), "poll: device error (revents=0x%x)", static_cast<unsigned>(pfd.revents));
        err = tmp;
        return GrabResult::Error;
    }

    auto requeue = [&](v4l2_buffer& b) { return xioctl(fd_, VIDIOC_QBUF, &b) == 0; };

    // Drain all ready buffers and keep only the latest frame.
    bool have = false;
    v4l2_buffer best;
    std::memset(&best, 0, sizeof(best));
    const size_t maxIter = buffers_.size() * 2 + 2;
    for (size_t iter = 0; iter < maxIter; ++iter) {
        v4l2_buffer buf;
        std::memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        if (xioctl(fd_, VIDIOC_DQBUF, &buf) < 0) {
            if (errno == EAGAIN) break;  // No more ready buffers.
            err = "VIDIOC_DQBUF: " + errnoString(errno);
            return GrabResult::Error;
        }
        if (buf.index >= buffers_.size()) {
            err = "VIDIOC_DQBUF returned invalid buffer index";
            return GrabResult::Error;
        }

        const bool bad =
            (buf.flags & V4L2_BUF_FLAG_ERROR) || buf.bytesused == 0 || buf.bytesused > buffers_[buf.index].length;
        if (bad) {
            ++corruptBuffers_;
            if (!requeue(buf)) {
                err = "VIDIOC_QBUF: " + errnoString(errno);
                return GrabResult::Error;
            }
            continue;
        }

        if (have) {
            if (!requeue(best)) {
                err = "VIDIOC_QBUF: " + errnoString(errno);
                return GrabResult::Error;
            }
        }
        best = buf;
        have = true;
    }

    if (!have) return GrabResult::Skipped;

    // Copy MJPEG payload and requeue immediately; decoding runs on another thread.
    const uint8_t* src = static_cast<const uint8_t*>(buffers_[best.index].start);
    out.assign(src, src + best.bytesused);

    if (!requeue(best)) {
        err = "VIDIOC_QBUF: " + errnoString(errno);
        return GrabResult::Error;
    }
    return GrabResult::Frame;
}

}  // namespace nxis
