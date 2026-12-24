// Camera slot verification. See camera_slots.h for the rules; the identity helpers live in
// device_identity.cpp and the slot rules follow the R10 resolver (serial token matching, known
// VID/PID roles, "never guess" refusal) adapted to a configuration that only carries device
// paths.
#include "camera_slots.h"

#include <sys/stat.h>
#include <unistd.h>

#include <cctype>
#include <filesystem>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "device_identity.h"

namespace nxis {
namespace {

// The serial contains the token; the token must not be glued to another alphanumeric on either
// side, so "0001" does not hit "JR0001" and "01.00.00" does not hit "1101.00.001". An exact
// match counts as well.
bool serialHasToken(const std::string& serial, const std::string& token) {
    if (token.empty()) return false;
    if (serial == token) return true;
    size_t pos = 0;
    while ((pos = serial.find(token, pos)) != std::string::npos) {
        const bool leftOk = pos == 0 || !std::isalnum(static_cast<unsigned char>(serial[pos - 1]));
        const size_t end = pos + token.size();
        const bool rightOk = end >= serial.size() || !std::isalnum(static_cast<unsigned char>(serial[end]));
        if (leftOk && rightOk) return true;
        ++pos;
    }
    return false;
}

std::string portsOf(const std::vector<const DeviceIdentity*>& devices) {
    std::ostringstream os;
    for (size_t i = 0; i < devices.size(); ++i) {
        if (i) os << ", ";
        os << devices[i]->node << "@" << (devices[i]->usbPort.empty() ? std::string("?") : devices[i]->usbPort);
    }
    return os.str();
}

std::string canonPath(const std::string& p) {
    if (p.empty()) return {};
    std::error_code ec;
    const std::filesystem::path c = std::filesystem::weakly_canonical(std::filesystem::path(p), ec);
    return ec ? p : c.string();
}

// The /dev/videoN a symlink or plain node currently points at (canonical path); empty when the
// path does not exist.
std::string nodeOfLink(const std::string& path) {
    if (path.empty()) return {};
    struct stat st {};
    if (::lstat(path.c_str(), &st) != 0) return {};
    if (!S_ISLNK(st.st_mode)) return canonPath(path);
    char buf[512];
    const ssize_t n = ::readlink(path.c_str(), buf, sizeof(buf) - 1);
    if (n <= 0) return {};
    buf[n] = '\0';
    std::string target(buf);
    if (target.empty() || target[0] != '/') {
        const size_t slash = path.find_last_of('/');
        const std::string dir = slash == std::string::npos ? std::string(".") : path.substr(0, slash);
        target = dir + "/" + target;
    }
    return canonPath(target);
}

const DeviceIdentity* deviceAtNode(const std::vector<DeviceIdentity>& devices, const std::string& node) {
    if (node.empty()) return nullptr;
    const std::string canonical = canonPath(node);
    for (const auto& dev : devices) {
        if (canonPath(dev.node) == canonical) return &dev;
    }
    return nullptr;
}

bool matchesCandidate(const std::vector<const DeviceIdentity*>& candidates, const std::string& node) {
    if (node.empty()) return false;
    for (const DeviceIdentity* dev : candidates) {
        if (canonPath(dev->node) == node) return true;
    }
    return false;
}

// Head stereo candidates. A known head VID/PID matches directly; every other known role (the
// front camera sharing the head serial, the wrist RGB cameras) is excluded. A VID/PID that is
// not in the table keeps following the original serial rule, so older machines are unaffected.
bool isHeadStereoCandidate(const DeviceIdentity& dev) {
    const KnownCamera* known = knownCameraOf(dev);
    if (known != nullptr) return known->role == KnownCameraRole::HeadStereo;
    return serialHasToken(dev.serial, "01.00.00");
}

// Wrist USB RGB candidates: a V4L2 node that is not a USB camera (loopback, capture card) and a
// known head / front model can never fill a wrist slot.
bool isWristRgbCandidate(const DeviceIdentity& dev) {
    if (!dev.usb) return false;
    const KnownCamera* known = knownCameraOf(dev);
    return known == nullptr || known->role == KnownCameraRole::WristRgb;
}

// When one expected serial matches several devices and exactly one of them has a known VID/PID
// whose token matches that serial, keep only that device (VID/PID disambiguation). Nothing is
// narrowed when several or none match: the configured node decides, or the slot is refused.
void preferKnownIdentity(std::vector<const DeviceIdentity*>& candidates, const std::string& serial) {
    if (candidates.size() < 2) return;
    std::vector<const DeviceIdentity*> known;
    for (const DeviceIdentity* dev : candidates) {
        const KnownCamera* entry = knownCameraOf(*dev);
        if (entry != nullptr && entry->serialToken != nullptr && serialHasToken(serial, entry->serialToken)) {
            known.push_back(dev);
        }
    }
    if (known.size() == 1) candidates.swap(known);
}

// Two nodes belong to the same physical USB camera when they sit behind the same kernel port
// and do not disagree on VID/PID/serial. The capture and the metadata node of one UVC camera
// share both the USB device directory and the interface directory.
bool sameUsbDevice(const DeviceIdentity& a, const DeviceIdentity& b) {
    if (a.usbPort.empty() || b.usbPort.empty() || a.usbPort != b.usbPort) return false;
    if (!a.vendorId.empty() && !b.vendorId.empty() && a.vendorId != b.vendorId) return false;
    if (!a.productId.empty() && !b.productId.empty() && a.productId != b.productId) return false;
    if (!a.serial.empty() && !b.serial.empty() && a.serial != b.serial) return false;
    return true;
}

// The configured node may point at the metadata node (index=1) of the very camera that fills
// the slot. That is an identity based hint, never an enumeration order guess, so the capture
// node of that camera is used. Ambiguous when two candidates share the camera.
const DeviceIdentity* captureNodeOfSameCamera(const std::vector<DeviceIdentity>& devices,
                                              const std::vector<const DeviceIdentity*>& candidates,
                                              const std::string& node) {
    if (node.empty()) return nullptr;
    const DeviceIdentity* pointed = deviceAtNode(devices, node);
    if (pointed == nullptr || pointed->usable()) return nullptr;
    const DeviceIdentity* hit = nullptr;
    for (const DeviceIdentity* cand : candidates) {
        if (!sameUsbDevice(*pointed, *cand)) continue;
        if (hit != nullptr) return nullptr;
        hit = cand;
    }
    return hit;
}

struct SlotResolution {
    std::string device;
    std::string note;
    bool verified = false;
    bool changed = false;
    bool refused = false;
};

// Slot resolution once the candidate set is known (shared by the head and the wrist slots):
//   * exactly one candidate: keep the configured path when it verifiably points at it, otherwise
//     use that node and say so;
//   * several candidates: only the configured path (directly, or through the metadata node of
//     the same camera) may disambiguate, otherwise refuse to guess;
//   * no candidate: keep the configured path so the capture loop keeps retrying, and name what
//     is missing.
SlotResolution resolveFromCandidates(const std::vector<DeviceIdentity>& devices,
                                     const std::vector<const DeviceIdentity*>& candidates,
                                     const std::string& configured, const std::string& what) {
    SlotResolution out;
    const std::string target = nodeOfLink(configured);
    const std::string targetText = target.empty() ? std::string("nothing") : target;
    const std::string configuredText = configured.empty() ? std::string("the empty device path") : configured;

    if (candidates.empty()) {
        out.device = configured;
        out.note = "no capture-capable node with " + what + " is present; keeping " + configuredText +
                   " so the capture loop keeps retrying";
        return out;
    }

    if (matchesCandidate(candidates, target)) {
        out.device = configured;
        out.verified = true;
        return out;
    }

    const DeviceIdentity* sameCamera = captureNodeOfSameCamera(devices, candidates, target);

    if (candidates.size() == 1) {
        const DeviceIdentity& dev = *candidates.front();
        out.device = dev.node;
        out.changed = true;
        out.note = configuredText + " currently points to " + targetText + ", not to the only device with " +
                   what + " (" + describeIdentity(dev) + "); " +
                   (sameCamera == &dev ? "it is the metadata node of that very camera, using its capture node"
                                       : "using the node directly");
        return out;
    }

    const std::string many = what + " is reported by " + std::to_string(candidates.size()) +
                             " capture devices (" + portsOf(candidates) + ")";
    if (sameCamera != nullptr) {
        out.device = sameCamera->node;
        out.changed = true;
        out.note = many + "; " + configuredText + " points to the metadata node of " +
                   describeIdentity(*sameCamera) + ", which identifies it; using its capture node";
        return out;
    }

    out.device.clear();
    out.refused = true;
    out.note = many + " and " + configuredText + " (pointing to " + targetText +
               ") does not tell them apart; refusing to guess";
    return out;
}

struct Claim {
    std::string node;  // canonical /dev/videoN
    std::string slot;  // slot that already uses it
};

std::string claimOwner(const std::vector<Claim>& claims, const std::string& node) {
    if (node.empty()) return {};
    for (const Claim& claim : claims) {
        if (claim.node == node) return claim.slot;
    }
    return {};
}

// One USB slot while it is being verified.
struct SlotWork {
    const char* name = "";
    CameraSettings* cam = nullptr;
    bool head = false;
    std::string configured;
    std::string what;
    std::vector<const DeviceIdentity*> candidates;
    SlotResolution res;
    bool done = false;
};

// Never stream a camera whose known role contradicts the slot (this is what keeps the front
// camera, which reports the same serial as the head stereo, out of the head stream), and never
// let two slots open the same node.
void applyGuards(SlotWork& w, const std::vector<DeviceIdentity>& devices, std::vector<Claim>& claims) {
    if (!w.res.device.empty()) {
        const DeviceIdentity* pointed = deviceAtNode(devices, nodeOfLink(w.res.device));
        const KnownCamera* known = pointed != nullptr ? knownCameraOf(*pointed) : nullptr;
        const bool wrongRole = known != nullptr && (w.head ? known->role != KnownCameraRole::HeadStereo
                                                          : known->role != KnownCameraRole::WristRgb);
        if (wrongRole) {
            const std::string target = w.res.device;
            w.res.device.clear();
            w.res.verified = false;
            w.res.changed = false;
            w.res.refused = true;
            w.res.note = "no " + std::string(w.head ? "head stereo" : "wrist RGB camera") + " is present and " +
                         target + " currently points to " + describeIdentity(*pointed) + " (known role " +
                         knownRoleName(known->role) + "); refusing to stream a non-" +
                         (w.head ? "head" : "wrist") + " camera as " + w.name;
        }
    }

    if (!w.res.device.empty()) {
        const std::string node = canonPath(nodeOfLink(w.res.device));
        const std::string owner = claimOwner(claims, node);
        if (!owner.empty()) {
            const std::string target = w.res.device;
            w.res.device.clear();
            w.res.verified = false;
            w.res.changed = false;
            w.res.refused = true;
            w.res.note = target + " resolves to " + node + ", which is already used by the " + owner +
                         " slot; refusing to open one camera twice";
        } else if (!node.empty()) {
            claims.push_back({node, w.name});
        }
    }
}

}  // namespace

SlotResolveResult resolveCameraSlots(AppConfig& cfg, const SlotResolveOptions& opts) {
    SlotResolveResult result;

    DeviceScanOptions scan;
    scan.sysfsRoot = opts.sysfsRoot;
    scan.devRoot = opts.devRoot;
    scan.probeCaps = opts.probeCaps;
    scan.requireCharDevice = opts.requireCharDevice;
    const std::vector<DeviceIdentity> devices = enumerateVideoDevices(scan);

    for (const std::string& dup : duplicateUsbSerials(devices)) {
        result.warnings.push_back("duplicate USB serial: " + dup);
    }

    struct SlotRef {
        const char* name;
        CameraSettings* cam;
        bool enabled;
        bool head;
    };
    const SlotRef slots[3] = {
        {"head", &cfg.head, cfg.headEnabled, true},
        {"left", &cfg.left, cfg.leftEnabled, false},
        {"right", &cfg.right, cfg.rightEnabled, false},
    };

    std::vector<SlotWork> work;
    for (const SlotRef& slot : slots) {
        if (!slot.enabled || slot.cam->type != "usb") continue;  // RealSense / disabled: untouched

        SlotWork w;
        w.name = slot.name;
        w.cam = slot.cam;
        w.head = slot.head;
        w.configured = slot.cam->device;
        w.what = slot.head ? "head stereo identity (1bcf:2d4f or serial '01.00.00')"
                           : "wrist RGB identity (wrist VID/PID or unknown USB camera)";
        for (const DeviceIdentity& dev : devices) {
            if (!dev.usable()) continue;
            if (slot.head ? !isHeadStereoCandidate(dev) : !isWristRgbCandidate(dev)) continue;
            w.candidates.push_back(&dev);
        }
        preferKnownIdentity(w.candidates, slot.head ? "01.00.00" : "");
        work.push_back(std::move(w));
    }

    std::vector<Claim> claims;

    // Pass 1: a slot whose configured node already points at a candidate of that slot keeps it
    // and claims it, so a correctly bound slot never loses its camera to a wrongly bound one.
    for (SlotWork& w : work) {
        if (!matchesCandidate(w.candidates, nodeOfLink(w.configured))) continue;
        w.res.device = w.configured;
        w.res.verified = true;
        w.done = true;
        applyGuards(w, devices, claims);
    }

    // Pass 2: everything else (metadata node of the same camera, a single candidate, or a
    // refusal). Candidates are not filtered by the claim list on purpose: a slot whose
    // configured node already belongs to another slot has to be refused, never silently
    // reassigned to the leftover camera (that would swap left and right without any evidence).
    for (SlotWork& w : work) {
        if (w.done) continue;
        w.res = resolveFromCandidates(devices, w.candidates, w.configured, w.what);
        w.done = true;
        applyGuards(w, devices, claims);
    }

    for (SlotWork& w : work) {
        w.cam->device = w.res.device;

        SlotReport report;
        report.slot = w.name;
        report.configured = w.configured;
        report.device = w.res.device;
        report.verified = w.res.verified;
        report.changed = w.res.changed;
        report.refused = w.res.refused;
        report.note = w.res.note;
        const DeviceIdentity* selected = deviceAtNode(devices, nodeOfLink(w.res.device));
        if (selected != nullptr) report.identity = describeIdentity(*selected);
        result.reports.push_back(report);
    }

    return result;
}

}  // namespace nxis
