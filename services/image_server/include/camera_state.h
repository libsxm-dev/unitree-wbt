// Persistent camera management state, stored separately from camera.config
// (default ~/.wbc_toolbox/camera_server.json) so package updates/rollbacks do not
// overwrite mode, serial mapping, or preview rotations. Also ensures left/right swap
// changes source mapping only and single-camera rotation updates leave others intact.
//
// Head and wrist types are stored independently and can be freely combined:
//   head:  usb (stereo MJPEG device) / realsense (D435i serial) / none
//   wrist: rgb (dual USB RGB) / d405 (dual RealSense D405 serials) / none
// Legacy mode (none/rgb/d405/custom) is still recognized.
#pragma once

#include <string>
#include <vector>

#include "config.h"

namespace nxis {

struct CameraState {
    // Legacy mode (none / rgb / d405 / custom); empty if absent.
    // Superseded by head_type / wrist_type when present.
    std::string mode;
    std::string headType;    // "" (unset) / "usb" / "realsense" / "none"
    std::string headSerial;  // Head D435i serial (when headType == "realsense")
    std::string wristType;   // "" (unset) / "rgb" / "d405" / "none"
    std::string wristLeftSerial;
    std::string wristRightSerial;
    std::string wristLeftDevice;
    std::string wristRightDevice;
    std::vector<std::string> d405Serials;
    // True when rotations were explicitly persisted in the state file.
    bool hasRotation = false;
    CameraRotations rotation;
    // True when rotation_mode ("service" or "preview") was explicitly persisted.
    bool hasRotationMode = false;
    std::string rotationMode;
};

// Uses WBC_CAMERA_STATE if set, otherwise $HOME/.wbc_toolbox/camera_server.json.
std::string defaultCameraStatePath();

class CameraStateStore {
public:
    explicit CameraStateStore(std::string path) : path_(std::move(path)) {}

    const std::string& path() const { return path_; }

    // Returns true with exists=false if the file does not exist (defaults apply).
    bool load(CameraState& state, bool& exists, std::string& err) const;

    // Atomic write via temp file in the same directory followed by rename.
    bool save(const CameraState& state, std::string& err) const;

private:
    std::string path_;
};

// Moves a corrupt state file to <path>.corrupt.<timestamp>.
// Returns true if moved aside so startup can continue with defaults.
bool quarantineCorruptState(const std::string& path, std::string& err);

}  // namespace nxis
