// Camera slot verification (read-only, no udev / no state file / no config schema change).
//
// The device paths in camera.config (/dev/cam_head, /dev/cam_wrist_left, ...) come from udev
// rules that are written outside this service. On G1+ the rules that only look at the USB
// iSerial can bind a slot to the wrong camera: the head stereo and the front camera report the
// same serial (01.00.00), the wrist RGB cameras (JR0001 / JR0002) report vendor/product/serial
// strings that are easy to confuse, and every UVC camera exposes a capture node (index=0) plus
// a metadata node (index=1).
//
// resolveCameraSlots() therefore checks each USB slot against the runtime USB/V4L2 identity
// (see device_identity.h) before capture starts:
//   * the configured node is kept when it verifiably points at a capture node of a camera that
//     can fill that slot;
//   * a metadata node of the very same camera, or a single unambiguous candidate, is accepted
//     with a warning;
//   * several candidates that nothing tells apart, a camera of the wrong known role, or a node
//     another slot already uses are refused (device path cleared) instead of guessed.
//
// Nothing here depends on /dev/videoN enumeration order, no USB port is hardcoded, and no file
// outside the process is written.
#pragma once

#include <string>
#include <vector>

#include "config.h"
#include "device_identity.h"

namespace nxis {

// What happened to one camera slot.
struct SlotReport {
    std::string slot;        // "head" / "left" / "right"
    std::string configured;  // device path from camera.config before verification
    std::string device;      // device path to use; empty when the slot was refused on purpose
    bool verified = false;  // the configured node was confirmed to be the right camera
    bool changed = false;   // the configured node was replaced by another node
    bool refused = false;   // no safe choice existed, so nothing will be streamed for this slot
    std::string note;       // human readable reason, logged by the caller
    std::string identity;   // describeIdentity() of the selected device, when it is known
};

struct SlotResolveOptions {
    std::string sysfsRoot = "/sys";
    std::string devRoot = "/dev";
    // Resolution never opens a node that might already be capturing: the node index in sysfs
    // plus the USB identity decide. Set to true only for diagnostics.
    bool probeCaps = false;
    // Only the offline regression test relaxes this: its fake /dev tree holds regular files.
    bool requireCharDevice = true;
};

struct SlotResolveResult {
    std::vector<SlotReport> reports;    // one entry per USB slot that was looked at
    std::vector<std::string> warnings;  // global findings, e.g. duplicated USB serials
};

// Verifies the configured USB camera nodes and rewrites the device paths of the affected slots
// in cfg. Slots whose type is not "usb" (RealSense D405 / D435i) and disabled slots are left
// exactly as they are, and nothing else in cfg is touched.
SlotResolveResult resolveCameraSlots(AppConfig& cfg, const SlotResolveOptions& opts = SlotResolveOptions());

}  // namespace nxis
