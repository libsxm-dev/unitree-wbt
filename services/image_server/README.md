# Image Server for Unitree G1 / G1+

Camera capture -> JPEG/Z16/H.264 encoding -> UDP streaming (data collection) + ZMQ preview (`wbc_web` / WBC-Toolbox) + PICO XRoboToolkit H.264 streaming + HTTP camera management.

- Supports `x86_64` and `aarch64` (Jetson Orin NX)
- Independent head and wrist camera modes (9 combinations), decoupled from end-effector type:
  - Head: USB stereo (`stereo`) / RealSense D435i (`d435i`, RGB + depth) / disabled (`none`)
  - Wrists: dual RealSense D405 (`d405`, RGB + depth) / dual USB RGB (`rgb`) / disabled (`none`)
- Concurrent PICO XRoboToolkit TCP control (`0.0.0.0:13579`) and H.264 Annex-B video streaming sharing the raw head camera stream without device contention
- Live reconfiguration, 4-channel independent preview rotations (`0/90/180/270`), left/right wrist swap, persistent state, USB UDEV rule management, G1+ `video_hub_pc4` service lifecycle coordination, and valid-frame health inspection

## 1. Build

Built automatically via `./build.sh` at the repository root, or directly with CMake:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target image_server image_client get_realsense -j$(nproc)
```

System dependencies: `libzmq3-dev`, `libzstd-dev`, `libavcodec-dev`, `libavutil-dev`, `libswscale-dev`, plus runtime `libudev1` and `libusb-1.0-0`. Bundled libraries (`libturbojpeg.so.0` and `librealsense2.so.2.58`) are placed in `libs/` next to the binaries and loaded via `$ORIGIN/libs` RPATH.

## 2. Configuration

Runtime mutable configuration lives at `<install_root>/configs/camera.config` (override via `WBC_CAMERA_CONFIG`), seeded on first launch from `configs.default/camera.config`. User changes made via HTTP API are persisted to `$WBC_CAMERA_STATE` (default `~/.wbc_toolbox/camera_server.json`), which takes precedence over `camera.config`.

Key options:

| Key | Description | Default |
| --- | --- | --- |
| `target` / `port` | UDP destination (`IP`, `IP:port`, `auto`, or array) and port | `127.0.0.1` / `8823` |
| `head_mode` / `wrist_mode` | Head (`stereo` / `d435i` / `none`) and wrist (`d405` / `rgb` / `none`) modes | `stereo` / `d405` |
| `head_camera_type` / `head_camera` | `usb` (`/dev/cam_head`) or `realsense` (D435i serial) | `usb` / `/dev/cam_head` |
| `left_camera_type` / `left_camera`, `right_*` | Wrist camera type (`usb` or `realsense`) and node/serial | `realsense` / serial |
| `*_rotation` / `rotation_mode` | Preview rotation (`0/90/180/270`) and mode (`service` or `preview`) | `0` / `service` |
| `preview_*_port` | ZMQ preview ports (`5555` combined, `5556` stereo head, `5562` D435i head, `5557/5558` wrists, `5559..5561` depth) | see `camera.config` |
| `pico_enabled` / `pico_host` / `pico_port` / `pico_camera_name` | PICO XRoboToolkit TCP control & H.264 stream settings | `1` / `0.0.0.0` / `13579` / `VR` |
| `api_enabled` / `api_host` / `api_port` | Camera management HTTP server | `1` / `127.0.0.1` / `8824` |
| `health_window_ms` / `health_min_fps` / `freeze_timeout_ms` | Valid-frame window, minimum FPS, and frozen-frame threshold | `3000` / `5` / `5000` |
| `udev_rules_path` | USB wrist camera UDEV rules path (empty disables writing) | `/etc/udev/rules.d/99-usb-cameras.rules` |
| `network_interface` / `video_hub_control` | Robot SDK2 NIC (`eth0` on G1, `eth10` on G1+) and `video_hub_pc4` coordination (`auto` / `enabled` / `disabled`) | `eth0` / `auto` |

Command-line flags:

```text
image_server [--head] [--realsense] [--realsense-config PATH]
             [--no-pico] [--pico-host HOST] [--pico-port N] [--pico-camera-name NAME]
```

## 3. Streaming Channels

### UDP Data Collection (`port 8823`)

24-byte little-endian packet header (`frame_id`, `total_packets`, `packet_index`, `payload_len`, `image_id`, `encoding`). `encoding`: `0` raw (JPEG or Z16), `1` Zstd-compressed Z16.

| `image_id` | Stream | Format |
| --- | --- | --- |
| `0x01` | `head` (USB stereo 1280x480) | JPEG |
| `0x02` / `0x03` | `left_rgb` / `left_depth` | JPEG / Z16 |
| `0x04` / `0x05` | `right_rgb` / `right_depth` | JPEG / Z16 |
| `0x06` / `0x07` | `head_rgb` / `head_depth` (D435i) | JPEG / Z16 |

### ZMQ Preview (`5555..5562`)

- `5555`: Legacy 4-panel composite (when `head_mode=stereo`)
- `5556`: Stereo head RGB (`wbc_web` splits left/right)
- `5562`: Single D435i head RGB
- `5557` / `5558`: Left / right wrist RGB
- `5559` / `5560` / `5561`: Head / left / right depth visualization (`depth_preview=1`)

### PICO XRoboToolkit H.264 Stream (`TCP 13579`)

Listens on `0.0.0.0:13579` for `OPEN_CAMERA` / `CLOSE_CAMERA` requests (`camera="VR"` or `"PICO4U"`), connects back to the headset over TCP, and streams H.264 Annex-B (`4B BE` length prefix). Supports multiple concurrent PICO clients and applies head rotation directly without double-rotating ZMQ frames.

## 4. HTTP Camera Management API (`http://127.0.0.1:8824`)

| Method & Path | Description |
| --- | --- |
| `GET /api/camera/status` | Active modes, serials, detected devices, stream metrics, RealSense intrinsics, health summary |
| `GET /api/camera/health` | Returns `200` only when recent valid non-black, non-frozen frames meet `health_min_fps` (otherwise `503`) |
| `GET /api/camera/modes` | Supported head and wrist modes |
| `POST /api/camera/mode` | Switch `head_type` / `wrist_type` and serial bindings live with automatic rollback on failure |
| `POST /api/camera/swap` | Swap left/right wrist cameras without altering rotation angles |
| `GET /api/camera/rotation` | Query 4-channel rotations and `rotation_mode` |
| `POST /api/camera/rotation` | Live update `head_left`, `head_right`, `wrist_left`, `wrist_right` (`0/90/180/270`) |
| `POST /api/camera/rotation_mode` | Set `{"mode": "service" \| "preview"}` |
| `GET /api/camera/preview?camera=head\|left\|right&kind=rgb\|depth` | Latest JPEG preview frame |
| `GET /api/camera/depth.meta?camera=head\|left\|right` | Latest raw depth frame metadata |
