# image_server

[中文文档](README_CN.md)

Multi-camera capture and streaming service for Unitree whole-body teleoperation (`unitree-wbt`). Supports UDP unicast/multicast/broadcast streaming for data collection, built-in PICO XRoboToolkit H.264 streaming, and a localhost HTTP management API. No ZMQ dependency is required.

## Features & Supported Cameras

| Position | Modes | Protocol / Codec | Stream ID |
|---|---|---|---|
| Head (Stereo USB) | `head_mode: "stereo"` | MJPEG passthrough / JPEG | `0x01` |
| Left wrist | `d405` (RealSense) / `rgb` (USB) | JPEG | `0x02` |
| Left wrist depth | `d405` (RealSense) | Z16 (optional Zstd) | `0x03` |
| Right wrist | `d405` (RealSense) / `rgb` (USB) | JPEG | `0x04` |
| Right wrist depth | `d405` (RealSense) | Z16 (optional Zstd) | `0x05` |
| Head (RealSense D435i RGB) | `head_mode: "d435i"` | JPEG | `0x06` |
| Head (RealSense D435i Depth) | `head_mode: "d435i"` | Z16 (optional Zstd) | `0x07` |

Key capabilities:
- Per-stream independent capture/encode/send threads (head RGB, head depth, wrist RGB, wrist depth).
- Optional Zstd compression for Z16 depth streams.
- Built-in PICO XRoboToolkit compatible H.264 streaming (TCP control on `0.0.0.0:13579`, reverse TCP H.264 Annex-B video stream). Shares head capture directly with UDP recording and supports multiple concurrent PICO clients.
- Automatic `video_hub_pc4` ownership handling on G1+ via Unitree SDK2 `ServiceSwitch` (`auto` / `enabled` / `disabled`).
- Local HTTP management API (`127.0.0.1:8824`) for status, mode switching, wrist swapping, rotation metadata, health checks, and latest frame snapshots (`GET /api/camera/preview?camera=head|left|right&kind=rgb|depth`).
- Includes `image_client` (UDP test receiver) and `get_realsense` (RealSense serial probe).

## Dependencies (`x86_64` & `aarch64`)

### System packages (Ubuntu / Debian)
```bash
sudo apt update
sudo apt install -y \
  build-essential cmake pkg-config \
  libzstd-dev libavcodec-dev libavutil-dev libswscale-dev \
  libudev-dev libusb-1.0-0-dev
```

### Bundled third-party libraries (both `x86_64` and `aarch64`)
CMake automatically selects the subdirectory matching `CMAKE_SYSTEM_PROCESSOR`:
- `libs/turbojpeg/lib/<arch>/libturbojpeg.so.0`
- `libs/realsense2/lib/<arch>/librealsense2.so.2.58`
- `libs/unitree_sdk2/lib/<arch>/libunitree_sdk2.a`
- `libs/unitree_sdk2/thirdparty/lib/<arch>/{libddsc.so,libddscxx.so}`

All bundled shared libraries are copied next to the built executables under `libs/` and loaded via relative `$ORIGIN/libs` RPATH.

## Build, Start, Stop & Auto-start

### Build (standalone or via root project)
```bash
# Via root repository (builds wbc_pico_teleop_cpp + image_server + offline archive)
./build.sh --clean

# Output binaries:
#   release/wbc_nx/image_server/release/image_server
#   release/wbc_nx/image_server/release/image_client
#   release/wbc_nx/image_server/release/get_realsense
```

### Start & Stop
```bash
# Probe connected RealSense serial numbers
./get_realsense

# Start using configs/camera.config (default: 127.0.0.1:8823 local unicast, PICO enabled)
./image_server

# Common legacy flags
./image_server --no-pico
./image_server --pico-host 0.0.0.0 --pico-port 13579 --pico-camera-name VR
./image_server --head               # rotate USB stereo head 180 deg when rotation keys are absent
./image_server --realsense          # legacy flag for D405 wrists
```
Stop gracefully with `Ctrl+C` (`SIGINT`) or `SIGTERM` so `video_hub_pc4` (if stopped by `image_server`) is restored.

### systemd Auto-start Example
Create `/etc/systemd/system/image_server.service`:
```ini
[Unit]
Description=Unitree WBT image_server
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
WorkingDirectory=/home/unitree/wbc_nx/image_server/release
ExecStart=/home/unitree/wbc_nx/image_server/release/image_server
Restart=on-failure
RestartSec=3

[Install]
WantedBy=multi-user.target
```
Enable and start:
```bash
sudo systemctl daemon-reload
sudo systemctl enable --now image_server.service
sudo systemctl status image_server.service
```

## `camera.config` Reference

Default template: `services/image_server/configs/camera.config`.

| Key | Default | Description |
|---|---|---|
| `target` | `"127.0.0.1"` | UDP destination IP (`127.0.0.1` local unicast for `wbc_pico_teleop_cpp`, remote IP, multicast, broadcast, or `"auto"`) |
| `port` | `8823` | UDP destination port |
| `fps` | `30` | Output stream FPS |
| `jpeg_quality` | `100` | JPEG encoding quality (`1..100`) |
| `depth_zstd_level` | `1` | Zstd compression level for depth (`0` disables compression and sends raw Z16) |
| `depth_output_fps` | `0` | Optional FPS cap for depth streams only (`0` = same as `fps`) |
| `head_mode` | `"stereo"` | `"stereo"` (USB stereo), `"d435i"` (RealSense D435i), or `"none"` |
| `wrist_mode` | `"d405"` | `"d405"` (dual RealSense D405), `"rgb"` (dual USB RGB), or `"none"` |
| `head_left_rotation` / `head_right_rotation` | `0` | Absolute clockwise display rotation (`0/90/180/270`) |
| `wrist_left_rotation` / `wrist_right_rotation` | `0` | Absolute clockwise display rotation (`0/90/180/270`) |
| `rotation_mode` | `"service"` | `"service"` applies rotation server-side to PICO stream; `"preview"` keeps it as metadata |
| `pico_enabled` | `1` | Enable built-in PICO XRoboToolkit streaming (`0` or `1`) |
| `pico_host` | `"0.0.0.0"` | TCP control listen address for PICO |
| `pico_port` | `13579` | TCP control listen port for PICO |
| `pico_camera_name` | `"VR"` | Accepted camera identifier (also accepts `PICO4U`) |
| `api_enabled` | `1` | Enable HTTP management API |
| `api_host` / `api_port` | `"127.0.0.1"` / `8824` | HTTP management API bind address and port |
| `udev_rules_path` | `"/etc/udev/rules.d/99-usb-cameras.rules"` | Persistent USB camera symlink path (empty disables writing) |
| `video_hub_control` | `"auto"` | Stock `video_hub_pc4` control: `"auto"`, `"enabled"`, or `"disabled"` |
| `network_interface` | `"eth0"` | DDS network interface used for `ServiceSwitch` RPC |

## Hardware Configuration Examples

### 1. USB Stereo Head + Dual RealSense D405 Wrists (default)
```json
{
  "target": "127.0.0.1",
  "port": 8823,
  "head_mode": "stereo",
  "wrist_mode": "d405",
  "head_camera_type": "usb",
  "head_camera": "/dev/video0",
  "left_camera_type": "realsense",
  "left_camera": "<LEFT_D405_SERIAL>",
  "right_camera_type": "realsense",
  "right_camera": "<RIGHT_D405_SERIAL>"
}
```

### 2. RealSense D435i Head (RGB + Depth) + Dual D405 Wrists
```json
{
  "target": "127.0.0.1",
  "port": 8823,
  "head_mode": "d435i",
  "wrist_mode": "d405",
  "head_camera_type": "realsense",
  "head_camera": "<D435I_SERIAL>",
  "head_camera_width": 640,
  "head_camera_height": 480,
  "head_camera_fps": 30,
  "head_camera_depth_width": 640,
  "head_camera_depth_height": 480,
  "head_camera_depth_fps": 30
}
```

### 3. RealSense D435i Head Only (No Wrists)
```json
{
  "target": "127.0.0.1",
  "port": 8823,
  "head_mode": "d435i",
  "wrist_mode": "none",
  "head_camera_type": "realsense",
  "head_camera": "<D435I_SERIAL>"
}
```

## Streaming Protocol & Integration

- **UDP Stream (default `127.0.0.1:8823`)**: Fragmented UDP packets carrying `image_id` (`0x01..0x07`), `frame_id`, payload encoding (JPEG, raw Z16, or Zstd-compressed Z16), and frame data. Use `image_client` to verify reception:
  ```bash
  ./image_client --port 8823
  ```
- **Data Collection Integration (`wbc_pico_teleop_cpp`)**:
  - Keep `target` set to `"127.0.0.1"` and `port` to `8823` in `camera.config`.
  - `wbc_pico_teleop_cpp` listens on `0.0.0.0:8823`, automatically splits stereo `0x01` into `color_0`/`color_1`, records wrist RGB/depth as `color_2`/`color_3` and `depth_0`/`depth_1`, and records D435i as `head_rgb` (`0x06`) and `head_depth` (`0x07`).
  - Camera intrinsics and `depth_scale` are queried from `http://127.0.0.1:8824/api/camera/status`.
- **PICO XRoboToolkit Streaming (TCP `13579`)**:
  - Listens on `0.0.0.0:13579` for `OPEN_CAMERA` / `CLOSE_CAMERA` requests (`camera="VR"` or `"PICO4U"`), connects back to the headset over TCP, and streams H.264 Annex-B video (`4B BE` length prefix).

## Troubleshooting

- **No frames in `wbc_pico_teleop_cpp`**: Confirm `target` is `"127.0.0.1"` and `port` is `8823`; check UDP reception with `./image_client --port 8823`.
- **D435i / D405 not detected**: Run `./get_realsense` to verify USB 3.0 enumeration and serial numbers. Ensure the user has USB permissions (`libudev1` / udev rules).
- **Head camera busy on G1+**: Leave `"video_hub_control": "auto"` and verify `"network_interface"` matches the robot DDS interface so `video_hub_pc4` is released cleanly.
- **PICO shows no video**: Ensure port `13579/tcp` is reachable from the headset and `pico_enabled` is `1` (do not pass `--no-pico`).
- **Missing shared libraries**: Run `ldd ./image_server` and confirm `libs/` sits next to the binary or source `./env.sh`.
