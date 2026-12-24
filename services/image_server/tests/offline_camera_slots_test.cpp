// Offline regression test for camera slot verification (src/camera_slots.cpp).
//
// No camera and no root: every case builds a fake sysfs + /dev tree under /tmp and checks which
// device path resolveCameraSlots() leaves in the configuration. The USB topology below is
// synthetic; the resolver must not depend on port names or on /dev/videoN order, which the
// "layout" and "order" cases show with a different layout and inverted node numbering.
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "camera_slots.h"
#include "config.h"
#include "device_identity.h"

namespace fs = std::filesystem;

namespace {

int g_checks = 0;
int g_failed = 0;

void check(bool ok, const std::string& what) {
    ++g_checks;
    if (ok) return;
    ++g_failed;
    std::printf("  FAIL: %s\n", what.c_str());
}

struct Tree {
    fs::path root;
    fs::path sys;
    fs::path dev;

    explicit Tree(const std::string& tag) {
        root = fs::temp_directory_path() / ("nxis_slots_" + tag);
        std::error_code ec;
        fs::remove_all(root, ec);
        sys = root / "sys";
        dev = root / "dev";
        fs::create_directories(sys / "class" / "video4linux");
        fs::create_directories(dev);
    }

    ~Tree() {
        std::error_code ec;
        fs::remove_all(root, ec);
    }

    void write(const fs::path& p, const std::string& text) {
        fs::create_directories(p.parent_path());
        std::ofstream out(p);
        out << text << "\n";
    }

    // One UVC camera: capture node (index=0) plus its metadata node (index=1), both behind the
    // same synthetic USB device directory.
    void addCamera(int node, int index, const std::string& port, const std::string& vid, const std::string& pid,
                   const std::string& serial, const std::string& name) {
        const std::string nodeName = "video" + std::to_string(node);
        const fs::path sysNode = sys / "class" / "video4linux" / nodeName;
        write(sysNode / "index", std::to_string(index));
        write(sysNode / "name", name);

        const fs::path usbDev = sys / "devices" / "usb1" / "1-2" / port;
        write(usbDev / "idVendor", vid);
        write(usbDev / "idProduct", pid);
        write(usbDev / "serial", serial);
        write(usbDev / "manufacturer", "Fake");
        write(usbDev / "product", name);
        write(usbDev / "speed", "480");
        write(usbDev / "busnum", "1");
        const fs::path iface = usbDev / (port + ":1.0");
        fs::create_directories(iface);
        std::error_code ec;
        fs::create_symlink(iface, sysNode / "device", ec);

        write(dev / nodeName, "");  // a regular file is enough: requireCharDevice is relaxed below
    }

    void addPair(int firstNode, const std::string& port, const std::string& vid, const std::string& pid,
                 const std::string& serial, const std::string& name) {
        addCamera(firstNode, 0, port, vid, pid, serial, name);
        addCamera(firstNode + 1, 1, port, vid, pid, serial, name);
    }

    // A V4L2 node that is not a USB camera (no parent usb_device in sysfs).
    void addNonUsbNode(int node, int index, const std::string& name) {
        const std::string nodeName = "video" + std::to_string(node);
        const fs::path sysNode = sys / "class" / "video4linux" / nodeName;
        write(sysNode / "index", std::to_string(index));
        write(sysNode / "name", name);
        write(dev / nodeName, "");
    }

    void symlink(const std::string& name, const std::string& target) {
        std::error_code ec;
        fs::remove(dev / name, ec);
        fs::create_symlink(dev / target, dev / name, ec);
    }

    std::string path(const std::string& name) const { return (dev / name).string(); }
};

nxis::SlotResolveOptions optionsFor(const Tree& tree) {
    nxis::SlotResolveOptions opts;
    opts.sysfsRoot = tree.sys.string();
    opts.devRoot = tree.dev.string();
    opts.probeCaps = false;
    opts.requireCharDevice = false;
    return opts;
}

const nxis::SlotReport* find(const nxis::SlotResolveResult& res, const std::string& slot) {
    for (const auto& report : res.reports) {
        if (report.slot == slot) return &report;
    }
    return nullptr;
}

bool hasWarning(const nxis::SlotResolveResult& res, const std::string& needle) {
    for (const auto& warning : res.warnings) {
        if (warning.find(needle) != std::string::npos) return true;
    }
    return false;
}

std::string canonNode(const std::string& path) {
    if (path.empty()) return {};
    std::error_code ec;
    const fs::path c = fs::weakly_canonical(fs::path(path), ec);
    return ec ? path : c.string();
}

// Global invariants that must hold for every case.
void checkInvariants(const nxis::SlotResolveResult& res, const std::string& tag) {
    std::vector<std::string> nodes;
    for (const auto& report : res.reports) {
        if (report.refused) {
            check(report.device.empty(), tag + ": a refused slot must not keep a device path");
        }
        if (report.device.empty()) continue;
        const std::string node = canonNode(report.device);
        for (const auto& other : nodes) {
            check(other != node, tag + ": two slots resolve to " + node);
        }
        nodes.push_back(node);
    }
}

nxis::AppConfig headOnly(const Tree& tree, const std::string& head) {
    nxis::AppConfig cfg;
    cfg.headEnabled = true;
    cfg.head.type = "usb";
    cfg.head.device = head.empty() ? std::string() : tree.path(head);
    cfg.leftEnabled = false;
    cfg.rightEnabled = false;
    cfg.left.type = "realsense";
    cfg.right.type = "realsense";
    cfg.left.device = "LEFT_D405_SERIAL";
    cfg.right.device = "RIGHT_D405_SERIAL";
    return cfg;
}

nxis::AppConfig wristsOnly(const Tree& tree, const std::string& left, const std::string& right) {
    nxis::AppConfig cfg;
    cfg.headEnabled = false;
    cfg.head.type = "realsense";
    cfg.head.device = "HEAD_D435I_SERIAL";
    cfg.leftEnabled = true;
    cfg.rightEnabled = true;
    cfg.left.type = "usb";
    cfg.right.type = "usb";
    cfg.left.device = left.empty() ? std::string() : tree.path(left);
    cfg.right.device = right.empty() ? std::string() : tree.path(right);
    return cfg;
}

void expectState(const nxis::SlotReport* report, const std::string& tag, const char* slot, bool verified,
                 bool changed, bool refused) {
    check(report != nullptr, tag + ": no report for slot " + slot);
    if (report == nullptr) return;
    check(report->verified == verified, tag + ": unexpected verified flag for " + slot);
    check(report->changed == changed, tag + ": unexpected changed flag for " + slot);
    check(report->refused == refused, tag + ": unexpected refused flag for " + slot);
}

// ---------------------------------------------------------------------------------------------
// Head slot
// ---------------------------------------------------------------------------------------------

// Head stereo and front camera share serial 01.00.00; the symlink points at the head capture
// node, so the slot is verified and the duplicated serial is reported.
void caseHeadVerified() {
    const std::string tag = "head_verified";
    Tree tree(tag);
    tree.addPair(0, "1-2.3", "1bcf", "2d4f", "01.00.00", "Head Stereo");
    tree.addPair(2, "1-2.4", "1bcf", "0b1d", "01.00.00", "Front Camera");
    tree.symlink("cam_head", "video0");

    nxis::AppConfig cfg = headOnly(tree, "cam_head");
    const nxis::SlotResolveResult res = nxis::resolveCameraSlots(cfg, optionsFor(tree));

    expectState(find(res, "head"), tag, "head", true, false, false);
    check(cfg.head.device == tree.path("cam_head"), tag + ": the configured symlink must be kept");
    const nxis::SlotReport* head = find(res, "head");
    check(head != nullptr && head->identity.find("video0") != std::string::npos,
          tag + ": identity should name video0");
    check(find(res, "left") == nullptr && find(res, "right") == nullptr,
          tag + ": disabled RealSense slots must stay untouched");
    check(hasWarning(res, "01.00.00"), tag + ": duplicate serial warning missing");
    checkInvariants(res, tag);
}

// The serial-only udev rule bound the head slot to the front camera: the head capture node is
// used instead, with a warning.
void caseHeadBoundToFront() {
    const std::string tag = "head_bound_to_front";
    Tree tree(tag);
    tree.addPair(0, "1-2.3", "1bcf", "2d4f", "01.00.00", "Head Stereo");
    tree.addPair(2, "1-2.4", "1bcf", "0b1d", "01.00.00", "Front Camera");
    tree.symlink("cam_head", "video2");

    nxis::AppConfig cfg = headOnly(tree, "cam_head");
    const nxis::SlotResolveResult res = nxis::resolveCameraSlots(cfg, optionsFor(tree));

    expectState(find(res, "head"), tag, "head", false, true, false);
    check(cfg.head.device == tree.path("video0"), tag + ": must use the head capture node");
    checkInvariants(res, tag);
}

// No head stereo at all and the symlink points at the front camera: refuse instead of streaming
// the front camera as the head.
void caseHeadMissingFrontBound() {
    const std::string tag = "head_missing_front_bound";
    Tree tree(tag);
    tree.addPair(0, "1-2.4", "1bcf", "0b1d", "01.00.00", "Front Camera");
    tree.symlink("cam_head", "video0");

    nxis::AppConfig cfg = headOnly(tree, "cam_head");
    const nxis::SlotResolveResult res = nxis::resolveCameraSlots(cfg, optionsFor(tree));

    expectState(find(res, "head"), tag, "head", false, false, true);
    check(cfg.head.device.empty(), tag + ": a refused slot must not stream anything");
    const nxis::SlotReport* head = find(res, "head");
    check(head != nullptr && head->note.find("front") != std::string::npos,
          tag + ": the refusal should name the known role");
    checkInvariants(res, tag);
}

// The symlink points at the metadata node (index=1) of the head camera: the capture node of that
// very camera is used.
void caseHeadMetadataNode() {
    const std::string tag = "head_metadata_node";
    Tree tree(tag);
    tree.addPair(0, "1-2.3", "1bcf", "2d4f", "01.00.00", "Head Stereo");
    tree.symlink("cam_head", "video1");

    nxis::AppConfig cfg = headOnly(tree, "cam_head");
    const nxis::SlotResolveResult res = nxis::resolveCameraSlots(cfg, optionsFor(tree));

    expectState(find(res, "head"), tag, "head", false, true, false);
    check(cfg.head.device == tree.path("video0"), tag + ": must use the capture node");
    const nxis::SlotReport* head = find(res, "head");
    check(head != nullptr && head->note.find("metadata node") != std::string::npos,
          tag + ": the note should explain the metadata node");
    checkInvariants(res, tag);
}

// Unknown camera without any serial: nothing can be proven, so the configured node is kept and
// the capture loop keeps retrying (older machines must not break).
void caseHeadUnknownKept() {
    const std::string tag = "head_unknown_kept";
    Tree tree(tag);
    tree.addPair(0, "1-2.3", "1234", "5678", "", "Generic UVC");
    tree.symlink("cam_head", "video0");

    nxis::AppConfig cfg = headOnly(tree, "cam_head");
    const nxis::SlotResolveResult res = nxis::resolveCameraSlots(cfg, optionsFor(tree));

    expectState(find(res, "head"), tag, "head", false, false, false);
    check(cfg.head.device == tree.path("cam_head"), tag + ": the configured node must be kept");
    checkInvariants(res, tag);
}

// Unknown VID/PID that still reports the head serial: verified through the serial rule.
void caseHeadUnknownVidWithSerial() {
    const std::string tag = "head_unknown_vid";
    Tree tree(tag);
    tree.addPair(0, "1-1.2", "1234", "5678", "01.00.00", "Generic UVC");
    tree.symlink("cam_head", "video0");

    nxis::AppConfig cfg = headOnly(tree, "cam_head");
    const nxis::SlotResolveResult res = nxis::resolveCameraSlots(cfg, optionsFor(tree));

    expectState(find(res, "head"), tag, "head", true, false, false);
    checkInvariants(res, tag);
}

// Empty device path with a single candidate: that node is used.
void caseHeadEmptySingle() {
    const std::string tag = "head_empty_single";
    Tree tree(tag);
    tree.addPair(0, "1-2.3", "1bcf", "2d4f", "01.00.00", "Head Stereo");

    nxis::AppConfig cfg = headOnly(tree, "");
    const nxis::SlotResolveResult res = nxis::resolveCameraSlots(cfg, optionsFor(tree));

    expectState(find(res, "head"), tag, "head", false, true, false);
    check(cfg.head.device == tree.path("video0"), tag + ": the only candidate should be used");
    checkInvariants(res, tag);
}

// Empty device path with two indistinguishable candidates: refuse, never guess.
void caseHeadEmptyAmbiguous() {
    const std::string tag = "head_empty_ambiguous";
    Tree tree(tag);
    tree.addPair(0, "1-2.3", "1bcf", "2d4f", "01.00.00", "Head Stereo A");
    tree.addPair(2, "1-2.4", "1bcf", "2d4f", "01.00.00", "Head Stereo B");

    nxis::AppConfig cfg = headOnly(tree, "");
    const nxis::SlotResolveResult res = nxis::resolveCameraSlots(cfg, optionsFor(tree));

    expectState(find(res, "head"), tag, "head", false, false, true);
    check(cfg.head.device.empty(), tag + ": a refused slot must not stream anything");
    checkInvariants(res, tag);
}

// ---------------------------------------------------------------------------------------------
// Wrist slots
// ---------------------------------------------------------------------------------------------

void caseWristsVerified() {
    const std::string tag = "wrists_verified";
    Tree tree(tag);
    tree.addPair(0, "1-2.1", "0001", "0001", "JR0001", "Wrist RGB L");
    tree.addPair(2, "1-2.2", "0002", "0002", "JR0002", "Wrist RGB R");
    tree.symlink("cam_wrist_left", "video0");
    tree.symlink("cam_wrist_right", "video2");

    nxis::AppConfig cfg = wristsOnly(tree, "cam_wrist_left", "cam_wrist_right");
    const nxis::SlotResolveResult res = nxis::resolveCameraSlots(cfg, optionsFor(tree));

    expectState(find(res, "left"), tag, "left", true, false, false);
    expectState(find(res, "right"), tag, "right", true, false, false);
    check(cfg.left.device == tree.path("cam_wrist_left"), tag + ": left symlink must be kept");
    check(cfg.right.device == tree.path("cam_wrist_right"), tag + ": right symlink must be kept");
    checkInvariants(res, tag);
}

// Both wrist symlinks point at metadata nodes: each slot moves to the capture node of the very
// camera its symlink belongs to.
void caseWristsMetadataRemap() {
    const std::string tag = "wrists_metadata_remap";
    Tree tree(tag);
    tree.addPair(0, "1-2.1", "0001", "0001", "JR0001", "Wrist RGB L");
    tree.addPair(2, "1-2.2", "0002", "0002", "JR0002", "Wrist RGB R");
    tree.symlink("cam_wrist_left", "video1");
    tree.symlink("cam_wrist_right", "video3");

    nxis::AppConfig cfg = wristsOnly(tree, "cam_wrist_left", "cam_wrist_right");
    const nxis::SlotResolveResult res = nxis::resolveCameraSlots(cfg, optionsFor(tree));

    expectState(find(res, "left"), tag, "left", false, true, false);
    expectState(find(res, "right"), tag, "right", false, true, false);
    check(cfg.left.device == tree.path("video0"), tag + ": left must use the JR0001 capture node");
    check(cfg.right.device == tree.path("video2"), tag + ": right must use the JR0002 capture node");
    checkInvariants(res, tag);
}

// Both wrist slots point at the same camera: the first one keeps it, the second is refused
// instead of opening one camera twice.
void caseWristsSameNode() {
    const std::string tag = "wrists_same_node";
    Tree tree(tag);
    tree.addPair(0, "1-2.1", "0001", "0001", "JR0001", "Wrist RGB L");
    tree.addPair(2, "1-2.2", "0002", "0002", "JR0002", "Wrist RGB R");
    tree.symlink("cam_wrist_left", "video0");
    tree.symlink("cam_wrist_right", "video0");

    nxis::AppConfig cfg = wristsOnly(tree, "cam_wrist_left", "cam_wrist_right");
    const nxis::SlotResolveResult res = nxis::resolveCameraSlots(cfg, optionsFor(tree));

    expectState(find(res, "left"), tag, "left", true, false, false);
    expectState(find(res, "right"), tag, "right", false, false, true);
    check(cfg.left.device == tree.path("cam_wrist_left"), tag + ": left must keep the camera");
    check(cfg.right.device.empty(), tag + ": right must be refused");
    const nxis::SlotReport* right = find(res, "right");
    check(right != nullptr && right->note.find("left") != std::string::npos,
          tag + ": the refusal should name the owning slot");
    checkInvariants(res, tag);
}

// Two wrist cameras and dangling symlinks: nothing tells them apart, so both are refused.
void caseWristsAmbiguous() {
    const std::string tag = "wrists_ambiguous";
    Tree tree(tag);
    tree.addPair(0, "1-2.1", "0001", "0001", "JR0001", "Wrist RGB L");
    tree.addPair(2, "1-2.2", "0002", "0002", "JR0002", "Wrist RGB R");
    tree.symlink("cam_wrist_left", "video8");
    tree.symlink("cam_wrist_right", "video9");

    nxis::AppConfig cfg = wristsOnly(tree, "cam_wrist_left", "cam_wrist_right");
    const nxis::SlotResolveResult res = nxis::resolveCameraSlots(cfg, optionsFor(tree));

    expectState(find(res, "left"), tag, "left", false, false, true);
    expectState(find(res, "right"), tag, "right", false, false, true);
    checkInvariants(res, tag);
}

// A wrist slot bound to the head stereo: the correctly bound wrist slot keeps its camera and the
// mis-bound slot is refused.
void caseWristBoundToHead() {
    const std::string tag = "wrist_bound_to_head";
    Tree tree(tag);
    tree.addPair(0, "1-2.3", "1bcf", "2d4f", "01.00.00", "Head Stereo");
    tree.addPair(2, "1-2.1", "0001", "0001", "JR0001", "Wrist RGB");
    tree.symlink("cam_wrist_left", "video0");
    tree.symlink("cam_wrist_right", "video2");

    nxis::AppConfig cfg = wristsOnly(tree, "cam_wrist_left", "cam_wrist_right");
    const nxis::SlotResolveResult res = nxis::resolveCameraSlots(cfg, optionsFor(tree));

    expectState(find(res, "right"), tag, "right", true, false, false);
    expectState(find(res, "left"), tag, "left", false, false, true);
    check(cfg.right.device == tree.path("cam_wrist_right"), tag + ": right must keep the camera");
    check(cfg.left.device.empty(), tag + ": left must be refused");
    checkInvariants(res, tag);
}

// A wrist slot pointing at the metadata node of the camera the other wrist slot already uses:
// refused, never opened twice.
void caseWristMetadataOfOtherSlot() {
    const std::string tag = "wrist_metadata_other_slot";
    Tree tree(tag);
    tree.addPair(0, "1-2.1", "0001", "0001", "JR0001", "Wrist RGB L");
    tree.addPair(2, "1-2.2", "0002", "0002", "JR0002", "Wrist RGB R");
    tree.symlink("cam_wrist_left", "video3");  // metadata node of JR0002
    tree.symlink("cam_wrist_right", "video2");

    nxis::AppConfig cfg = wristsOnly(tree, "cam_wrist_left", "cam_wrist_right");
    const nxis::SlotResolveResult res = nxis::resolveCameraSlots(cfg, optionsFor(tree));

    expectState(find(res, "right"), tag, "right", true, false, false);
    expectState(find(res, "left"), tag, "left", false, false, true);
    checkInvariants(res, tag);
}

// A V4L2 node without a USB parent (loopback, capture card) is never a wrist candidate: with
// dangling symlinks the only real wrist camera is still used, instead of an ambiguity between
// that camera and an unrelated node.
void caseNonUsbNotAWristCandidate() {
    const std::string tag = "non_usb_not_wrist";
    Tree tree(tag);
    tree.addPair(0, "1-2.1", "0001", "0001", "JR0001", "Wrist RGB");
    tree.addNonUsbNode(4, 0, "v4l2 loopback");
    tree.symlink("cam_wrist_left", "video8");
    tree.symlink("cam_wrist_right", "video9");

    nxis::AppConfig cfg = wristsOnly(tree, "cam_wrist_left", "cam_wrist_right");
    const nxis::SlotResolveResult res = nxis::resolveCameraSlots(cfg, optionsFor(tree));

    expectState(find(res, "left"), tag, "left", false, true, false);
    check(cfg.left.device == tree.path("video0"), tag + ": the only real wrist camera should be used");
    expectState(find(res, "right"), tag, "right", false, false, true);
    checkInvariants(res, tag);
}

// ---------------------------------------------------------------------------------------------
// Independence from topology and enumeration order
// ---------------------------------------------------------------------------------------------

// Completely different port layout and inverted node numbering (JR0002 is video0 here): the
// symlinks still decide, no port name and no node order is assumed.
void caseDifferentLayoutAndOrder() {
    const std::string tag = "layout_and_order";
    Tree tree(tag);
    tree.addPair(0, "2-4.2", "0002", "0002", "JR0002", "Wrist RGB R");
    tree.addPair(2, "2-4.1", "0001", "0001", "JR0001", "Wrist RGB L");
    tree.addPair(4, "1-1.2", "1bcf", "2d4f", "01.00.00", "Head Stereo");
    tree.symlink("cam_head", "video4");
    tree.symlink("cam_wrist_left", "video2");
    tree.symlink("cam_wrist_right", "video0");

    nxis::AppConfig cfg;
    cfg.headEnabled = cfg.leftEnabled = cfg.rightEnabled = true;
    cfg.head.type = cfg.left.type = cfg.right.type = "usb";
    cfg.head.device = tree.path("cam_head");
    cfg.left.device = tree.path("cam_wrist_left");
    cfg.right.device = tree.path("cam_wrist_right");
    const nxis::SlotResolveResult res = nxis::resolveCameraSlots(cfg, optionsFor(tree));

    expectState(find(res, "head"), tag, "head", true, false, false);
    expectState(find(res, "left"), tag, "left", true, false, false);
    expectState(find(res, "right"), tag, "right", true, false, false);
    checkInvariants(res, tag);
}

// RealSense slots and disabled slots are never rewritten.
void caseRealsenseUntouched() {
    const std::string tag = "realsense_untouched";
    Tree tree(tag);
    tree.addPair(0, "1-2.3", "1bcf", "2d4f", "01.00.00", "Head Stereo");
    tree.symlink("cam_head", "video0");

    nxis::AppConfig cfg = headOnly(tree, "cam_head");
    cfg.leftEnabled = true;
    cfg.rightEnabled = true;
    cfg.left.type = "realsense";
    cfg.right.type = "realsense";
    cfg.left.device = "LEFT_D405_SERIAL";
    cfg.right.device = "RIGHT_D405_SERIAL";
    const nxis::SlotResolveResult res = nxis::resolveCameraSlots(cfg, optionsFor(tree));

    check(find(res, "left") == nullptr && find(res, "right") == nullptr,
          tag + ": RealSense slots must not be reported");
    check(cfg.left.device == "LEFT_D405_SERIAL" && cfg.right.device == "RIGHT_D405_SERIAL",
          tag + ": RealSense serials must stay untouched");
    check(cfg.head.device == tree.path("cam_head"), tag + ": the USB head slot must be verified");
    checkInvariants(res, tag);
}

// No camera at all: nothing is invented and every USB slot keeps retrying.
void caseNoCameras() {
    const std::string tag = "no_cameras";
    Tree tree(tag);
    tree.symlink("cam_head", "video0");

    nxis::AppConfig cfg = headOnly(tree, "cam_head");
    const nxis::SlotResolveResult res = nxis::resolveCameraSlots(cfg, optionsFor(tree));

    expectState(find(res, "head"), tag, "head", false, false, false);
    check(cfg.head.device == tree.path("cam_head"), tag + ": the configured node must be kept");
    checkInvariants(res, tag);
}

}  // namespace

int main() {
    struct Case {
        const char* name;
        void (*run)();
    };
    const Case cases[] = {
        {"head_verified", caseHeadVerified},
        {"head_bound_to_front", caseHeadBoundToFront},
        {"head_missing_front_bound", caseHeadMissingFrontBound},
        {"head_metadata_node", caseHeadMetadataNode},
        {"head_unknown_kept", caseHeadUnknownKept},
        {"head_unknown_vid_with_serial", caseHeadUnknownVidWithSerial},
        {"head_empty_single", caseHeadEmptySingle},
        {"head_empty_ambiguous", caseHeadEmptyAmbiguous},
        {"wrists_verified", caseWristsVerified},
        {"wrists_metadata_remap", caseWristsMetadataRemap},
        {"wrists_same_node", caseWristsSameNode},
        {"wrists_ambiguous", caseWristsAmbiguous},
        {"wrist_bound_to_head", caseWristBoundToHead},
        {"wrist_metadata_of_other_slot", caseWristMetadataOfOtherSlot},
        {"non_usb_not_wrist", caseNonUsbNotAWristCandidate},
        {"layout_and_order", caseDifferentLayoutAndOrder},
        {"realsense_untouched", caseRealsenseUntouched},
        {"no_cameras", caseNoCameras},
    };

    for (const Case& c : cases) {
        const int before = g_failed;
        c.run();
        std::printf("[%s] %s\n", g_failed == before ? " OK " : "FAIL", c.name);
    }
    std::printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed == 0 ? 0 : 1;
}
