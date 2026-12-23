// Camera udev rule generation and persistence.
//
// Keeps stable symlinks and permissions across USB re-enumeration, videoN shifts, and reboots.
// Rules bind by USB serial (not /dev/videoN):
//   SUBSYSTEM=="video4linux", KERNEL=="video*", ATTRS{serial}=="<serial>",
//     ATTR{index}=="0", SYMLINK+="cam_wrist_left", MODE="0660", GROUP="video"
//
// Stereo head cameras may share a generic serial (e.g. 01.00.00), so rules also match
// ID_PATH/physical port (head_path) or head_index. Duplicate serials without path/vendor+product
// qualifiers are rejected with an error instead of writing conflicting rules.
#pragma once

#include <functional>
#include <string>
#include <vector>


namespace nxis {

struct UdevRuleTarget {
    std::string link;        // Symlink name without /dev/, e.g. cam_wrist_left
    std::string serial;      // USB serial (ID_SERIAL_SHORT)
    std::string sub_path;    // Optional physical path (ID_PATH) to disambiguate duplicate serials
    std::string vendor;      // Optional ID_VENDOR_ID
    std::string product;     // Optional ID_MODEL_ID
    int index = 0;           // V4L2 index (ATTR{index}), default 0
    bool has_index = true;
};

// Format a single udev rule; empty fields omit their corresponding match clause.
std::string makeUdevRule(const UdevRuleTarget& target);

// Generate full rules file content with header comment. Empty targets yields header only.
std::string makeUdevRules(const std::vector<UdevRuleTarget>& targets, bool include_head);

// Parse the rule for link from rules file content (used to read back swapped left/right state).
bool parseUdevRule(const std::string& content, const std::string& link, UdevRuleTarget& out);

// Atomically write rules to path (mode 0644) and run udevadm reload/trigger.
// Attempts to restore the previous file on failure.
bool writeUdevRules(const std::string& path, const std::vector<UdevRuleTarget>& targets,
                    std::string& err);

// Returns false with err if two targets share a serial without sub_path or vendor+product qualifiers.
bool udevTargetsUnambiguous(const std::vector<UdevRuleTarget>& targets, std::string& err);

// ---- Post-re-enumeration mapping and capture recovery ----
// After rules are reloaded/triggered, wait until each symlink resolves to an existing, usable
// /dev/videoN without restarting. remapped=true if a symlink moved from a dead node to a new one.
// Pass reloadRules=false for a read-only probe.
bool waitForUdevCameraReady(const std::vector<std::string>& links, int timeoutMs, bool reloadRules,
                            bool& remapped, std::string& err);

// Resolve symlink to its current device node (empty string if missing).
std::string resolveUdevLink(const std::string& link);

// Run mapping recovery check with injected symlink/node callbacks.
struct UdevProbe {
    std::function<std::string(const std::string& link)> resolveLink;
    std::function<bool(const std::string& node)> nodeUsable;
};
bool waitForUdevCameraReadyWithProbe(const std::vector<std::string>& links, int timeoutMs,
                                     const UdevProbe& probe, bool& remapped, std::string& err);

}  // namespace nxis
