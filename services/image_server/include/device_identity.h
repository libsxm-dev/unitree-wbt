// USB / V4L2 device identity (read-only sysfs + read-only QUERYCAP).
//
// Background: the G1+ internal-routing gripper wrist RGB cameras (JR0001/JR0002) often report
// the same vendor/product/serial strings, several head stereo units may share one serial
// (01.00.00), and a single UVC camera exposes both a capture node (index=0) and a metadata
// node (index=1). Identification therefore has to combine:
//   * VID/PID (USB descriptors)
//   * USB iSerial (exact match, no substring matching)
//   * USB topology (kernel port name 1-2.3 / bus number, and udev ID_PATH)
//   * node index and V4L2 capabilities (only nodes that can actually capture)
//
// No udevadm call and no shell string building: everything here is a read-only operation that
// is safe without root and can be used for diagnostics and logging at any time. The sysfs/dev
// roots are injectable so offline regression tests can run against a fake tree.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace nxis {

struct DeviceIdentity {
    std::string node;          // /dev/videoN
    bool present = false;      // node exists (a character device is required by default)
    std::string card;          // V4L2 card name (falls back to the sysfs name)
    std::string driver;        // V4L2 driver
    std::string busInfo;       // V4L2 bus_info (usually the USB topology string)
    bool hasIndex = false;
    int index = -1;            // /sys/class/video4linux/videoN/index
    bool capsKnown = false;    // a V4L2 QUERYCAP succeeded
    bool capture = false;      // V4L2_CAP_VIDEO_CAPTURE
    bool streaming = false;    // V4L2_CAP_STREAMING
    uint32_t capabilities = 0;
    std::string vendorId;      // lower-case hex, e.g. "1bcf"
    std::string productId;     // lower-case hex, e.g. "2b7a"
    std::string serial;        // USB iSerial (udev ID_SERIAL_SHORT)
    std::string manufacturer;  // USB iManufacturer
    std::string product;       // USB iProduct
    bool usb = false;          // a parent usb_device was found
    std::string usbPort;       // USB device kernel name, e.g. "1-2.3" (matchable by udev KERNELS)
    std::string usbInterface;  // USB interface name, e.g. "1-2.3:1.0"
    int busnum = -1;
    std::string speed;         // "5000" / "480" ...
    std::string idPath;        // udev ID_PATH (from /dev/v4l/by-path, carries -video-indexN)

    // True when the node can deliver frames. Metadata nodes (index >= 1 or no VIDEO_CAPTURE)
    // return false. When the capability probe failed (node exclusively held / no permission)
    // the index decides: a missing index counts as capturable, so unknown legacy driver nodes
    // are not all rejected.
    bool usable() const;
};

struct DeviceScanOptions {
    std::string sysfsRoot = "/sys";
    std::string devRoot = "/dev";
    bool probeCaps = true;          // run one read-only QUERYCAP per node
    bool requireCharDevice = true;  // can be relaxed for the fake sysfs tree of offline tests
};

// Enumerates every V4L2 node (metadata nodes included; callers filter with usable()).
// The result is sorted by node name so logs and tests stay stable.
std::vector<DeviceIdentity> enumerateVideoDevices(const DeviceScanOptions& opts = DeviceScanOptions());

// Queries a single node. present=false when the node does not exist or is not a char device.
DeviceIdentity identifyNode(const std::string& node, const DeviceScanOptions& opts = DeviceScanOptions());

// Match condition: every non-empty field must hold (AND).
struct DeviceMatcher {
    std::string serial;    // USB iSerial, exact match
    std::string vendorId;  // 4 hex digits, case-insensitive
    std::string productId;
    std::string usbPort;   // "1-2.3" or interface name "1-2.3:1.0"
    std::string idPath;    // with or without -video-indexN
    int index = 0;         // expected node index; <0 means unconstrained
    bool requireCapture = true;

    bool empty() const;
    std::string describe() const;  // for logs, e.g. serial=JR0002 vendor=1bcf product=2b7a port=1-2.4
};

// Whether dev satisfies m; on failure why (may be null) states the reason.
bool identityMatches(const DeviceIdentity& dev, const DeviceMatcher& m, std::string* why = nullptr);

struct ResolveResult {
    bool ok = false;
    DeviceIdentity device;
    std::vector<DeviceIdentity> candidates;  // every node that satisfies the matcher
    std::string error;                       // failure reason, naming the missing serial/condition
};

// Resolves exactly one node among devices. Zero or several candidates are both failures; the
// error lists every capture node that is online (with serial and port) so the field can tell
// which camera is actually missing.
ResolveResult resolveDevice(const std::vector<DeviceIdentity>& devices, const DeviceMatcher& m);

// One-line log description: /dev/video2 serial=JR0002 vid=1bcf pid=2b7a port=1-2.4 bus=1 index=0
std::string describeIdentity(const DeviceIdentity& dev);

// Finds duplicated USB serials (one serial on several USB ports) and returns one entry each,
// e.g. "01.00.00 x2 (/dev/video0@1-2.3, /dev/video4@1-2.4)".
std::vector<std::string> duplicateUsbSerials(const std::vector<DeviceIdentity>& devices);

// Camera identities of known robot models (by USB VID/PID). They serve exactly two purposes and
// only take effect when the serial alone cannot tell devices apart:
//   * keep the front camera, which shares the head stereo serial on G1+ (both are 01.00.00),
//     out of the head candidate set;
//   * disambiguate by VID/PID when one serial matches several devices.
// A VID/PID that is not listed stays unknown and keeps following the existing serial rules, so
// existing G1 / D405 machines are unaffected. Only identities (vendor/product) are recorded
// here, never USB ports: ports always come from the runtime sysfs.
enum class KnownCameraRole { Unknown, HeadStereo, Front, WristRgb };

struct KnownCamera {
    const char* vendorId;     // lower-case hex
    const char* productId;    // lower-case hex
    KnownCameraRole role;
    const char* serialToken;  // usual USB iSerial marker of that model; disambiguation and logs only
};

const std::vector<KnownCamera>& knownCameras();

// Table lookup by VID/PID; nullptr when not listed (or when the device has no VID/PID).
const KnownCamera* knownCameraOf(const DeviceIdentity& dev);

const char* knownRoleName(KnownCameraRole role);

}  // namespace nxis
