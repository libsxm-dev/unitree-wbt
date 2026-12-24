# Integrated Camera Streaming Service (`image_server`)

`services/image_server` captures head and wrist camera feeds on the robot onboard computer (or a Linux host), encodes them into the UDP `8823` wire format consumed by `wbc_pico_teleop_cpp`, and optionally serves a PICO XRoboToolkit H.264 stream on TCP `13579`.

## Features

- **USB V4L2 MJPEG & Intel RealSense (`D405` / `D435i`) capture**: Independent capture, decode, and per-stream UDP sender threads with latest-frame mailboxes and automatic reconnect backoff.
- **Upstream-compatible UDP `8823` protocol**:
  - `head_mode: "stereo"` (USB side-by-side stereo `1280x480`) -> `image_id = 0x01` (`color_0` + `color_1`).
  - `head_mode: "d435i"` (RealSense D435i `640x480` RGB + Z16 depth) -> RGB is packed into the left `640x480` half of a `1280x480` frame (`right = black`) on `0x01` (`color_0`), and depth is sent on `0x05` (`depth_1`) without modifying the upstream MCAP schema.
  - `wrist_mode: "d405"` (dual RealSense D405) -> `0x02` (`left_rgb`), `0x03` (`left_depth`), `0x04` (`right_rgb`), `0x05` (`right_depth`; automatically disabled if `head_mode` is `"d435i"` to avoid `0x05` collision).
  - `wrist_mode: "rgb"` (dual USB MJPEG) -> `0x02` (`left_rgb`), `0x04` (`right_rgb`).
- **Built-in RealSense SDK enumeration**: Connected RealSense serial numbers and models are queried directly via `librealsense2` (`rs2::context`) and logged at startup.
- **Optional Zstd & FFmpeg**:
  - When built with `libzstd`, depth frames are losslessly compressed (`encoding = 1`, `depth_zstd_level = 1..5`); otherwise raw little-endian Z16 (`encoding = 0`) is sent.
  - When built with FFmpeg (`libavcodec`, `libavutil`, `libswscale`), TCP `13579` serves XRoboToolkit `OPEN_CAMERA` / `CLOSE_CAMERA` H.264 streaming from the shared head camera feed; otherwise `image_server` logs a warning and runs UDP `8823` streaming normally.
- **G1+ `video_hub_pc4` coordination**: Uses Unitree SDK2 `RobotStateClient::ServiceSwitch` to pause `video_hub_pc4` while head capture is active and restores it on exit (ownership record stored in `$XDG_RUNTIME_DIR` or `/tmp`).

## Build

`image_server` is built automatically from the repository root when `WBC_BUILD_SERVICES=ON` (default):

```bash
mkdir build && cd build && cmake .. && make -j8
```

Output executable:

```text
build/services/image_server/image_server
```

Optional CMake flags:

| Flag | Default | Description |
|---|---|---|
| `-DWBC_BUILD_SERVICES=ON` | `ON` | Build `services/image_server` alongside `wbc_pico_teleop_cpp` |
| `-DNXIS_ENABLE_ZSTD=ON` | `ON` | Use `libzstd` if found on the system |
| `-DNXIS_ENABLE_FFMPEG=ON` | `ON` | Use FFmpeg (`libavcodec`/`libavutil`/`libswscale`) for PICO H.264 streaming if found |

## Launch & CLI Options

```bash
./build/services/image_server/image_server
```

Command-line options:

| Option | Default | Description |
|---|---|---|
| `--no-pico` | Disabled | Disable PICO TCP `13579` control and H.264 streaming |
| `--pico-host HOST` | `0.0.0.0` | Override `pico_host` listen address |
| `--pico-port N` | `13579` | Override `pico_port` TCP control port (`1..65535`) |
| `--pico-camera-name NAME` | `VR` | Override `pico_camera_name` (`VR` / `PICO4U` accepted together) |
| `-h`, `--help` | — | Print CLI usage and exit |

## Configuration (`configs/camera.config`)

`configs/camera.config` is the single persistent configuration file (JSON-like syntax supporting `#` and `//` line comments). `image_server` searches `./configs/camera.config`, `<exe_dir>/configs/camera.config`, and `services/image_server/configs/camera.config`.

### Configuration Keys

| Key | Type / Values | Default | Description |
|---|---|---|---|
| `target` | String or string array | `"127.0.0.1"` | UDP destination (`"127.0.0.1"`, `"192.168.123.100:8823"`, `"auto"`, or `["127.0.0.1", "192.168.123.100"]`) |
| `port` | Integer `1..65535` | `8823` | Default UDP port when omitted in `target` |
| `fps` | Integer `0..1000` | `0` | Output FPS cap across streams (`0` follows each camera's capture FPS) |
| `depth_output_fps` | Integer `0..1000` | `0` | Additional output FPS cap for depth streams (`0` = uncapped) |
| `jpeg_quality` | Integer `1..100` | `100` | JPEG quality for re-encoded RGB frames (USB head stereo uses lossless MJPEG passthrough when geometry matches) |
| `depth_zstd_level` | Integer `0..5` | `1` | `0`: raw Z16; `1..5`: lossless Zstd compression level |
| `stale_ms` | Integer `1..60000` | `500` | Emit black/zero placeholder frame if no new frame arrives within this window (ms) |
| `stats_interval` | Integer `0..86400` | `5` | Periodic stream statistics log interval in seconds (`0` disables) |
| `head_mode` | `"stereo"` / `"d435i"` / `"none"` | `"stereo"` | Head camera mode |
| `wrist_mode` | `"d405"` / `"rgb"` / `"none"` | `"d405"` | Wrist camera mode |
| `head_camera_type` | `"usb"` / `"realsense"` / `"none"` | `"usb"` | Head camera driver type |
| `head_camera` | Device path or serial | `""` | USB V4L2 device node (e.g. `"/dev/cam_head"`) or RealSense D435i serial number |
| `head_camera_width` / `height` / `fps` | Even int / even int / int | `1280` / `480` / `30` (`640`/`480`/`30` when `head_mode` is `"d435i"`) | Head RGB capture geometry and frame rate |
| `head_camera_depth_width` / `height` / `fps` | Even int / even int / int | `640` / `480` / `30` | Head depth capture geometry (used when `head_camera_type` is `"realsense"`) |
| `left_camera_type` / `right_camera_type` | `"usb"` / `"realsense"` / `"none"` | `"realsense"` when `wrist_mode` is `"d405"` | Left/right wrist camera driver type |
| `left_camera` / `right_camera` | Device path or serial | `""` | V4L2 device node or RealSense D405 serial number |
| `left_camera_width` / `height` / `fps` | Even int / even int / int | `640` / `480` / `30` | Left wrist RGB capture geometry (same keys exist for `right_camera_*`) |
| `left_camera_depth_width` / `height` / `fps` | Even int / even int / int | `640` / `480` / `30` | Left wrist depth capture geometry (same keys exist for `right_camera_depth_*`) |
| `head_left_rotation` / `head_right_rotation` | `0` / `90` / `180` / `270` | `0` | Clockwise rotation applied server-side to the PICO H.264 stream only (UDP recording is never rotated) |
| `pico_enabled` | `0` / `1` | `1` | Enable PICO XRoboToolkit TCP control & H.264 streaming |
| `pico_host` | IPv4 address | `"0.0.0.0"` | PICO TCP control listen address |
| `pico_port` | Integer `1..65535` | `13579` | PICO TCP control listen port |
| `pico_camera_name` | String | `"VR"` | Accepted XRoboToolkit camera identifier |
| `network_interface` | Interface name | `"eth0"` | Robot DDS NIC for SDK2 `video_hub_pc4` control (overridable via `WBC_NETWORK_INTERFACE`) |
| `video_hub_control` | `"auto"` / `"enabled"` / `"disabled"` | `"auto"` | Pause stock `video_hub_pc4` while head camera capture is active |
| `video_hub_service` | Non-empty string | `"video_hub_pc4"` | SDK2 service name |
| `video_hub_rpc_timeout_ms` | Integer `100..60000` | `1500` | SDK2 RPC timeout (ms) |
| `video_hub_release_timeout_ms` | Integer `0..60000` | `800` | Wait timeout for USB head device release after stopping `video_hub_pc4` (ms) |
| `video_hub_restore_retries` | Integer `0..10` | `2` | Additional retry count when restoring `video_hub_pc4` on exit |

### Configuration Examples

#### 1. USB Stereo Head + Dual RealSense D405 Wrists

```json
{
  "target": "127.0.0.1",
  "port": 8823,
  "depth_zstd_level": 1,
  "head_mode": "stereo",
  "wrist_mode": "d405",
  "head_camera_type": "usb",
  "head_camera": "/dev/cam_head",
  "head_camera_width": 1280,
  "head_camera_height": 480,
  "head_camera_fps": 60,
  "left_camera_type": "realsense",
  "left_camera": "LEFT_D405_SERIAL",
  "right_camera_type": "realsense",
  "right_camera": "RIGHT_D405_SERIAL"
}
```

#### 2. RealSense D435i Head Only (No Wrist Cameras)

```json
{
  "target": "127.0.0.1",
  "port": 8823,
  "depth_zstd_level": 1,
  "head_mode": "d435i",
  "wrist_mode": "none",
  "head_camera_type": "realsense",
  "head_camera": "D435I_SERIAL",
  "head_camera_width": 640,
  "head_camera_height": 480,
  "head_camera_fps": 30,
  "head_camera_depth_width": 640,
  "head_camera_depth_height": 480,
  "head_camera_depth_fps": 30
}
```

#### 3. USB Stereo Head + Dual USB RGB Wrists

```json
{
  "target": "127.0.0.1",
  "port": 8823,
  "head_mode": "stereo",
  "wrist_mode": "rgb",
  "head_camera_type": "usb",
  "head_camera": "/dev/cam_head",
  "head_camera_width": 1280,
  "head_camera_height": 480,
  "head_camera_fps": 60,
  "left_camera_type": "usb",
  "left_camera": "/dev/cam_wrist_left",
  "left_camera_width": 640,
  "left_camera_height": 480,
  "left_camera_fps": 30,
  "right_camera_type": "usb",
  "right_camera": "/dev/cam_wrist_right",
  "right_camera_width": 640,
  "right_camera_height": 480,
  "right_camera_fps": 30
}
```

## UDP `8823` Wire Protocol

Every UDP datagram begins with a 24-byte little-endian header followed by up to `1400` payload bytes (all packets except the final packet of a frame carry exactly `1400` bytes, matching `wbc::record::ImageStreamReceiver`):

| Offset | Size | Type | Field |
|---|---|---|---|
| `0` | `8` | `uint64_t` | `frame_id` |
| `8` | `4` | `uint32_t` | `total_packets` |
| `12` | `4` | `uint32_t` | `packet_index` |
| `16` | `4` | `uint32_t` | `payload_len` |
| `20` | `1` | `uint8_t` | `image_id` (`0x01`..`0x05`) |
| `21` | `1` | `uint8_t` | `encoding` (`0` = JPEG / raw Z16, `1` = Zstd Z16) |
| `22` | `2` | `uint16_t` | `reserved` (`0`) |
