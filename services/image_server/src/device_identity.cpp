// USB / V4L2 device identity (read-only sysfs + read-only QUERYCAP, no udevadm call).
#include "device_identity.h"

#include <dirent.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>

namespace nxis {

namespace {

namespace fs = std::filesystem;

std::string trim(std::string s) {
    size_t b = 0;
    while (b < s.size() && (s[b] == ' ' || s[b] == '\t' || s[b] == '\r' || s[b] == '\n')) ++b;
    size_t e = s.size();
    while (e > b && (s[e - 1] == ' ' || s[e - 1] == '\t' || s[e - 1] == '\r' || s[e - 1] == '\n')) --e;
    return s.substr(b, e - b);
}

std::string lower(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

// Reads the first line of a single-value sysfs file; empty string when unreadable.
std::string readAttr(const fs::path& p) {
    std::ifstream in(p);
    if (!in) return std::string();
    std::string line;
    std::getline(in, line);
    return trim(line);
}

bool parseInt(const std::string& s, int& out) {
    if (s.empty()) return false;
    char* end = nullptr;
    const long v = std::strtol(s.c_str(), &end, 10);
    if (end == s.c_str()) return false;
    out = static_cast<int>(v);
    return true;
}

std::string cstr(const unsigned char* p, size_t n) {
    const char* b = reinterpret_cast<const char*>(p);
    size_t len = 0;
    while (len < n && b[len] != '\0') ++len;
    return std::string(b, len);
}

// video10 sorts after video9.
bool videoNodeLess(const std::string& a, const std::string& b) {
    int na = -1, nb = -1;
    const bool ha = a.size() > 5 && parseInt(a.substr(5), na);
    const bool hb = b.size() > 5 && parseInt(b.substr(5), nb);
    if (ha && hb) return na < nb;
    if (ha != hb) return ha;
    return a < b;
}

void probeCaps(DeviceIdentity& id) {
    // Read-only open: never steals an ongoing capture; capsKnown stays false when the node is
    // exclusively held or the permission is missing.
    const int fd = ::open(id.node.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) return;
    struct v4l2_capability cap;
    std::memset(&cap, 0, sizeof(cap));
    if (::ioctl(fd, VIDIOC_QUERYCAP, &cap) == 0) {
        uint32_t caps = cap.capabilities;
        if (caps & V4L2_CAP_DEVICE_CAPS) caps = cap.device_caps;
        id.capabilities = caps;
        id.capture = (caps & V4L2_CAP_VIDEO_CAPTURE) != 0;
        id.streaming = (caps & V4L2_CAP_STREAMING) != 0;
        id.capsKnown = true;
        const std::string driver = cstr(cap.driver, sizeof(cap.driver));
        const std::string bus = cstr(cap.bus_info, sizeof(cap.bus_info));
        const std::string card = cstr(cap.card, sizeof(cap.card));
        if (!driver.empty()) id.driver = driver;
        if (!bus.empty()) id.busInfo = bus;
        if (!card.empty()) id.card = card;
    }
    ::close(fd);
}

// Finds the link inside <devRoot>/v4l/<dir> that points at node; returns the full link path.
std::string findLink(const fs::path& dir, const std::string& node) {
    std::error_code ec;
    if (!fs::is_directory(dir, ec)) return std::string();
    const fs::path want = fs::weakly_canonical(fs::path(node), ec);
    for (const auto& entry : fs::directory_iterator(dir, ec)) {
        std::error_code linkEc;
        const fs::path target = fs::read_symlink(entry.path(), linkEc);
        if (linkEc) continue;
        const fs::path resolved = fs::weakly_canonical(entry.path().parent_path() / target, linkEc);
        if (linkEc) continue;
        if (resolved == want) return entry.path().string();
    }
    return std::string();
}

std::string basenameOf(const std::string& p) {
    const size_t slash = p.find_last_of('/');
    return slash == std::string::npos ? p : p.substr(slash + 1);
}

std::string shortNode(const std::string& node) { return basenameOf(node); }

// Strips a trailing "-video-indexN" from ID_PATH; returns the input unchanged without it.
std::string stripIdPathIndex(const std::string& idPath) {
    const size_t pos = idPath.rfind("-video-index");
    if (pos == std::string::npos) return idPath;
    return idPath.substr(0, pos);
}

}  // namespace

bool DeviceIdentity::usable() const {
    if (!present) return false;
    if (capsKnown) return capture && streaming;
    if (hasIndex) return index == 0;
    return true;
}

std::vector<DeviceIdentity> enumerateVideoDevices(const DeviceScanOptions& opts) {
    std::vector<DeviceIdentity> out;
    const fs::path classDir = fs::path(opts.sysfsRoot) / "class" / "video4linux";
    std::error_code ec;
    if (!fs::is_directory(classDir, ec)) return out;
    std::vector<std::string> names;
    for (const auto& entry : fs::directory_iterator(classDir, ec)) {
        const std::string name = entry.path().filename().string();
        if (name.rfind("video", 0) == 0) names.push_back(name);
    }
    std::sort(names.begin(), names.end(), videoNodeLess);
    out.reserve(names.size());
    for (const std::string& name : names) {
        out.push_back(identifyNode((fs::path(opts.devRoot) / name).string(), opts));
    }
    return out;
}

DeviceIdentity identifyNode(const std::string& node, const DeviceScanOptions& opts) {
    DeviceIdentity id;
    if (node.empty()) return id;

    struct stat st;
    const bool statOk = ::stat(node.c_str(), &st) == 0;
    if (opts.requireCharDevice) {
        if (!statOk || !S_ISCHR(st.st_mode)) return id;
        id.present = true;
    } else {
        id.present = statOk;
    }
    id.node = node;

    const std::string name = basenameOf(node);
    const fs::path sysNode = fs::path(opts.sysfsRoot) / "class" / "video4linux" / name;
    std::error_code ec;
    if (fs::is_directory(sysNode, ec)) {
        int index = 0;
        const std::string indexText = readAttr(sysNode / "index");
        if (parseInt(indexText, index)) {
            id.hasIndex = true;
            id.index = index;
        }
        const std::string sysName = readAttr(sysNode / "name");
        if (!sysName.empty()) id.card = sysName;

        // Parent device: /sys/class/video4linux/videoN/device -> .../1-2.3:1.0 (USB interface)
        fs::path real = sysNode / "device";
        {
            std::error_code canonEc;
            const fs::path canon = fs::canonical(real, canonEc);
            if (!canonEc) {
                real = canon;
            } else {
                std::error_code linkEc;
                const fs::path target = fs::read_symlink(real, linkEc);
                if (!linkEc) real = real.parent_path() / target;
            }
        }
        // Walk up to the usb_device directory that carries idVendor (8 levels max: interface ->
        // device -> hub).
        fs::path cur = real;
        fs::path child = real;
        for (int depth = 0; depth < 8 && !cur.empty(); ++depth) {
            std::error_code ex;
            if (fs::exists(cur / "idVendor", ex)) {
                id.usb = true;
                id.usbPort = cur.filename().string();
                if (child != cur) id.usbInterface = child.filename().string();
                break;
            }
            const fs::path parent = cur.parent_path();
            if (parent.empty() || parent == cur) break;
            child = cur;
            cur = parent;
        }
        if (id.usb) {
            id.vendorId = lower(readAttr(cur / "idVendor"));
            id.productId = lower(readAttr(cur / "idProduct"));
            id.serial = readAttr(cur / "serial");
            id.manufacturer = readAttr(cur / "manufacturer");
            id.product = readAttr(cur / "product");
            id.speed = readAttr(cur / "speed");
            int busnum = 0;
            if (parseInt(readAttr(cur / "busnum"), busnum)) id.busnum = busnum;
        }
    }

    // The link name under /dev/v4l/by-path is udev's ID_PATH (including -video-indexN).
    const std::string byPath = findLink(fs::path(opts.devRoot) / "v4l" / "by-path", node);
    if (!byPath.empty()) id.idPath = basenameOf(byPath);

    if (opts.probeCaps && id.present) probeCaps(id);
    return id;
}

bool DeviceMatcher::empty() const {
    return serial.empty() && vendorId.empty() && productId.empty() && usbPort.empty() && idPath.empty();
}

std::string DeviceMatcher::describe() const {
    std::ostringstream os;
    os << "[";
    bool first = true;
    auto add = [&](const char* key, const std::string& value) {
        if (value.empty()) return;
        if (!first) os << " ";
        os << key << "=" << value;
        first = false;
    };
    add("serial", serial);
    add("vendor", vendorId);
    add("product", productId);
    add("port", usbPort);
    add("id_path", idPath);
    if (index >= 0) {
        if (!first) os << " ";
        os << "index=" << index;
        first = false;
    }
    if (first) os << "any";
    os << "]";
    return os.str();
}

bool identityMatches(const DeviceIdentity& dev, const DeviceMatcher& m, std::string* why) {
    auto fail = [why](const std::string& reason) {
        if (why != nullptr) *why = reason;
        return false;
    };
    if (m.requireCapture && !dev.usable()) {
        std::ostringstream os;
        os << shortNode(dev.node) << " is not a capture node (";
        if (dev.hasIndex) {
            os << "index=" << dev.index;
        } else {
            os << "index=unknown";
        }
        if (dev.capsKnown) {
            os << ", caps=0x" << std::hex << dev.capabilities << std::dec;
        } else {
            os << ", caps=unknown";
        }
        os << ")";
        return fail(os.str());
    }
    if (!m.serial.empty() && lower(dev.serial) != lower(m.serial)) {
        return fail("serial '" + dev.serial + "' != '" + m.serial + "'");
    }
    if (!m.vendorId.empty() && lower(dev.vendorId) != lower(m.vendorId)) {
        return fail("vendor '" + dev.vendorId + "' != '" + m.vendorId + "'");
    }
    if (!m.productId.empty() && lower(dev.productId) != lower(m.productId)) {
        return fail("product '" + dev.productId + "' != '" + m.productId + "'");
    }
    if (!m.usbPort.empty()) {
        // An interface name (1-2.3:1.0) is accepted, and so is a hub prefix (1-2 matches 1-2.3);
        // resolveDevice() guarantees uniqueness and still reports ambiguity on several hits.
        const std::string& port = dev.usbPort;
        bool hit = (port == m.usbPort) || (dev.usbInterface == m.usbPort);
        if (!hit && !port.empty() && port.size() > m.usbPort.size() &&
            port.compare(0, m.usbPort.size(), m.usbPort) == 0 && port[m.usbPort.size()] == '.') {
            hit = true;
        }
        if (!hit) return fail("usb port '" + port + "' != '" + m.usbPort + "'");
    }
    if (!m.idPath.empty()) {
        const bool wantHasIndex = m.idPath.find("-video-index") != std::string::npos;
        const bool hit = wantHasIndex ? (dev.idPath == m.idPath)
                                      : (stripIdPathIndex(dev.idPath) == m.idPath);
        if (!hit) {
            return fail("ID_PATH '" + (dev.idPath.empty() ? std::string("<unknown>") : dev.idPath) + "' != '" +
                        m.idPath + "'");
        }
    }
    if (m.index >= 0 && dev.hasIndex && dev.index != m.index) {
        std::ostringstream os;
        os << "node index " << dev.index << " != " << m.index;
        return fail(os.str());
    }
    if (why != nullptr) why->clear();
    return true;
}

ResolveResult resolveDevice(const std::vector<DeviceIdentity>& devices, const DeviceMatcher& m) {
    ResolveResult r;
    for (const DeviceIdentity& d : devices) {
        if (identityMatches(d, m, nullptr)) r.candidates.push_back(d);
    }
    if (r.candidates.size() == 1) {
        r.ok = true;
        r.device = r.candidates.front();
        return r;
    }

    std::ostringstream os;
    if (r.candidates.empty()) {
        os << "no capture node matches " << m.describe();
    } else {
        os << "ambiguous: " << r.candidates.size() << " capture nodes match " << m.describe() << " (";
        for (size_t i = 0; i < r.candidates.size(); ++i) {
            if (i) os << ", ";
            os << describeIdentity(r.candidates[i]);
        }
        os << "); bind the wanted one by USB port (udev KERNELS/ID_PATH) so its softlink is unambiguous";
    }
    os << "; online capture nodes: ";
    size_t listed = 0;
    size_t total = 0;
    for (const DeviceIdentity& d : devices) {
        if (!d.usable()) continue;
        ++total;
        if (listed >= 12) continue;
        if (listed) os << ", ";
        os << describeIdentity(d);
        ++listed;
    }
    if (total == 0) {
        os << "none";
    } else if (total > listed) {
        os << " (+" << (total - listed) << " more)";
    }
    r.error = os.str();
    return r;
}

std::string describeIdentity(const DeviceIdentity& dev) {
    std::ostringstream os;
    os << dev.node;
    os << " serial=" << (dev.serial.empty() ? "<none>" : dev.serial);
    if (!dev.vendorId.empty() || !dev.productId.empty()) {
        os << " vid=" << (dev.vendorId.empty() ? "?" : dev.vendorId)
           << " pid=" << (dev.productId.empty() ? "?" : dev.productId);
    }
    if (!dev.usbPort.empty()) os << " port=" << dev.usbPort;
    if (dev.busnum >= 0) os << " bus=" << dev.busnum;
    if (dev.hasIndex) os << " index=" << dev.index;
    if (!dev.usable()) os << " (not capturable)";
    return os.str();
}

std::vector<std::string> duplicateUsbSerials(const std::vector<DeviceIdentity>& devices) {
    std::map<std::string, std::vector<const DeviceIdentity*>> bySerial;
    for (const DeviceIdentity& d : devices) {
        if (d.serial.empty() || !d.usable()) continue;
        bySerial[d.serial].push_back(&d);
    }
    std::vector<std::string> out;
    for (const auto& kv : bySerial) {
        std::vector<std::string> ports;
        for (const DeviceIdentity* d : kv.second) {
            const std::string port = d->usbPort.empty() ? d->node : d->usbPort;
            if (std::find(ports.begin(), ports.end(), port) == ports.end()) ports.push_back(port);
        }
        if (ports.size() < 2) continue;
        std::ostringstream os;
        os << kv.first << " x" << ports.size() << " (";
        for (size_t i = 0; i < kv.second.size(); ++i) {
            if (i) os << ", ";
            os << kv.second[i]->node << "@" << kv.second[i]->usbPort;
        }
        os << ")";
        out.push_back(os.str());
    }
    return out;
}

const std::vector<KnownCamera>& knownCameras() {
    static const std::vector<KnownCamera> table = {
        // G1+ head stereo (USB iSerial 01.00.00)
        {"1bcf", "2d4f", KnownCameraRole::HeadStereo, "01.00.00"},
        // G1+ front camera: shares serial 01.00.00 with the head stereo, only VID/PID tells them apart
        {"1bcf", "0b1d", KnownCameraRole::Front, "01.00.00"},
        // G1+ internal-routing gripper wrist RGB (JR0001 / JR0002)
        {"0001", "0001", KnownCameraRole::WristRgb, "JR0001"},
        {"0002", "0002", KnownCameraRole::WristRgb, "JR0002"},
    };
    return table;
}

const KnownCamera* knownCameraOf(const DeviceIdentity& dev) {
    if (dev.vendorId.empty() || dev.productId.empty()) return nullptr;
    const std::string vendor = lower(dev.vendorId);
    const std::string product = lower(dev.productId);
    for (const KnownCamera& known : knownCameras()) {
        if (vendor == known.vendorId && product == known.productId) return &known;
    }
    return nullptr;
}

const char* knownRoleName(KnownCameraRole role) {
    switch (role) {
        case KnownCameraRole::HeadStereo: return "head_stereo";
        case KnownCameraRole::Front: return "front";
        case KnownCameraRole::WristRgb: return "wrist_rgb";
        case KnownCameraRole::Unknown: break;
    }
    return "unknown";
}

}  // namespace nxis
