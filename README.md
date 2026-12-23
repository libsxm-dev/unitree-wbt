# Unitree Whole-Body Teleoperation

[中文文档](README_CN.md) | [HTTP API Reference](API.md)

This project provides a whole-body data collection solution for Unitree teleoperation using Pico VR together with the XRoboToolkit software for Pico VR. It currently supports the Unitree G1 and Unitree G1+ humanoid robots. This project is intended to be used with the whole-body teleoperation controller. Please ensure that the robot firmware version is >= 1.5.8. This project need to be used with [image_server](https://github.com/libsxm-dev/image_server.git).

## Directory Structure

| Path | Contents |
|---|---|
| `include/` | Interface header files for each module |
| `src/` | Source code for VR communication, joint remapping, and other functions |
| `libs/` | Third-party dependencies |
| `assets/` | Robot models |
| `services/` | Integrated service executables (`image_server`, `wbc_web`, `brainco_hand`, `inspire_driver`, `inspire_h1_sdk`, `remote_start`) |
| `build.sh` | Clean build and offline deployment packager for WBC-Toolbox |

Module breakdown:

| Module | Function |
|---|---|
| `common` | Math library, logging, configuration, and command-line parsing |
| `vr` | XRoboToolkit PC-side service (TCP data link and UDP unicast device discovery); also used by UnitreeDataCollector |
| `retarget` | Whole-body resampling, GMR whole-body and dual-arm retargeting, SMPL poses, yaw anchoring, and H2 upper-body retargeting (arm and head joints) |
| `hand` | Remaps five-finger motion capture data to dexterous-hand joint commands |
| `robot` | DDS initialization, robot state subscription, control command thread, 505 publisher, and voice thread |
| `eef` | End-effector controllers and end-effector state subscriptions |
| `record` | Image streaming, image encoding and decoding, MCAP writing, data collection, and the Unitree-format collector |
| `api` | HTTP API server (serves requests on its own threads, off the main loop) |
| `manip` | Lowcmd arm control (250 Hz), arm gravity-compensation torque, and wrist forward kinematics |
| `mobile` | Chassis, lift column, and waist pitch control |
| `video` | H2D head stereo RTP/H.264 video reception, video service control, and unicast of the head stereo stream to VR using the image_server protocol |
| `app` | Main program: 50 Hz main loop that connects the modules above |

## Build

```bash
git clone https://github.com/libsxm-dev/unitree-wbt.git
mkdir build && cd build && cmake .. && make -j8
```

> Requires CMake >= 3.16 and a compiler with C++17 support. Supports x86_64 and aarch64.

Additional dependencies when building integrated services (`-DWBC_BUILD_SERVICES=ON`, enabled by default; disable with `-DWBC_BUILD_SERVICES=OFF`):

- `image_server`: `libzstd-dev`, `libzmq3-dev`, `libavcodec-dev`, `libavutil-dev`, `libswscale-dev`, `pkg-config` (RealSense support uses bundled `libs/realsense2`; defaults to local unicast `127.0.0.1:8823` and local ZMQ preview `127.0.0.1` at 15 FPS / quality 80, configurable in `camera.config`)
- `wbc_web`: OpenCV, OpenSSL (>= 1.1.1; OpenSSL 3.x required without modifying bundled `libs/httplib`), `libzmq3-dev`
- `inspire_h1_sdk` (optional, `-DWBC_BUILD_INSPIRE_H1=ON`): `Boost.ProgramOptions`, `yaml-cpp`

To produce an offline deployment archive compatible with WBC-Toolbox:

```bash
./build.sh
```

## Launch

```bash
cd build
./wbc_pico_teleop_cpp \
  --eef dex1_internal --name _arm_loco \
  --dataset_dir ./datasets/ --task_name pick_cube --task_goal "pick up the cube" \
  --log_dir ./logs --log_level info
```

### Arguments

| Argument | Values | Default | Description |
|---|---|---|---|
| `--eef` | `dex1` / `dex1_internal` / `dex3` / `brainco` / `inspire_ftp` / `inspire_dfx` / `inspire_h1` / `none` | `none` | End-effector type (`inspire` aliases `inspire_ftp`; `auto` is replay-only) |
| `--control_mode` | `controller` / `hand` | `controller` | End-effector control method: VR controller or hand gesture |
| `--name` | `_robot` / `_smpl_stable` / `_smpl_fast` / `_arm_loco` | `_arm_loco` | 505 control mode |
| `--dataset_dir` | Absolute path | `<project directory>/datasets` | Dataset root directory |
| `--task_name` | Non-empty string | `default_task` | Task name |
| `--task_goal` | Non-empty string | `default_goal` | Task goal |
| `--log_dir` | Absolute path | `<project directory>/logs` | Log directory |
| `--log_level` | `info` / `debug` | `info` | Log level |
| `--total` | Non-negative integer | `0` | Target number of episodes for the task; only returned by the `get_task` endpoint |
| `--robot` | `wbc` / `g1d` / `h2d` | `wbc` | Teleoperation mode: whole-body teleoperation / G1D / H2D |
| `--use-head` | / | Disabled | Make the head motors follow the operator's head movement (only effective for `h2d`). Without this option, the head motors remain at the zero position |
| `--vr_net` | Network interface name | DDS network interface | Network interface used for VR device discovery |
| `--stream_vr` | / | Disabled | Send the head stereo video stream to VR after connecting to VR |

> Set the DDS network interface with the `WBC_NET_INTERFACE` environment variable. The default is `eth0`.

> `--control_mode hand` supports all end-effector types. For the `dex1` gripper, the distance between the thumb and index finger is mapped to the gripper opening.

Additional replay and legacy compatibility arguments:

| Argument | Values | Default | Description |
|---|---|---|---|
| `--replay` | flag | off | Replay a recorded MCAP episode on FSM 505 |
| `--replay_check` | flag | off | Validate an episode and print metadata without connecting to the robot |
| `--replay_episode` | File path | latest in task dir | Target MCAP file for replay |
| `--replay_mode` | `action` / `state` | `action` | Replay `actions.frame` (82-dim) or `states.robot_q_current` (36-dim) |
| `--replay_hz` | Positive float | `30` | Base replay rate (Hz) |
| `--replay_speed` | Positive float | `1.0` | Replay speed multiplier |
| `--network_interface` / `--net` | Interface name | `WBC_NET_INTERFACE` or `eth0` | Override DDS network interface |
| `--output_dir` | Directory path | `<root>/data` | Legacy 4-slot ring buffer dataset directory |
| `--record` / `--api` | flag | off | Legacy flags enabling the 4-slot ring buffer layout |
| `--image_server` | Host/IP | `127.0.0.1` | Host for `image_server` camera status API (port 8824) |
| `--no_images` | flag | off | Disable image reception and record black placeholders |

### Button Reference

| Button | Controller input | Action |
|---|---|---|
| X | Left `primaryButton` | Request a control state switch: 801 locomotion ↔ 505 teleoperation |
| Y | Left `secondaryButton` | Start / stop recording (only effective in 505 control state) |
| A | Right `primaryButton` | Delete the previously saved episode |
| B | Right `secondaryButton` | Pause / resume pose output |
| Left grip click | Rising edge + falling edge of left grip | Cycle teleoperation modes: `_arm_loco` → `_robot` → `_smpl_stable` → `_smpl_fast` → `_arm_loco` |

In whole-body teleoperation mode:

| Joystick | Function | Limit |
|---|---|---|
| Left stick, vertical | Forward / backward vx | 0.8 m/s |
| Left stick, horizontal | Left / right strafe vy | 0.7 m/s |
| Right stick, horizontal | Turn vyaw | 1.0 rad/s |

In G1D/H2D teleoperation mode:

| Joystick | Function | Limit |
|---|---|---|
| Left stick, vertical | Forward / backward vx | 0.2 m/s |
| Left stick, horizontal | Turn vyaw | 0.6 rad/s |
| Right stick, vertical | Lift column control | / |
| Right stick, horizontal | Waist pitch motor control | / |

### HTTP API

Once the main program starts, it serves an HTTP API on `0.0.0.0:8085` (no extra argument needed). Callers must be on the same LAN as this device, for example `http://192.168.123.164:8085/api/wbc/...`. See [API.md](API.md) for the full description.

| Method | Endpoint | Action |
|---|---|---|
| POST | `/api/wbc/switch_fsm` | Switch the control state, body `{"fsm": 505}` (801 locomotion, 505 whole-body teleoperation, 0 zero torque, 1 damping, 706 squat toggle) |
| GET | `/api/wbc/get_fsm` | Get the current control state, returns `{"fsm": 505}` |
| POST | `/api/wbc/record` | Start / stop recording (same as the controller `Y` button) |
| GET | `/api/wbc/get_record_state` | Get the recording state, returns `{"state": true}` (`true` while recording) |
| POST | `/api/wbc/delete_last` | Delete the previously saved episode (same as the controller `A` button) |
| POST | `/api/wbc/pause` | Pause / resume pose output (same as the controller `B` button) |
| GET | `/api/wbc/get_voltage` | Get the robot battery level, returns `{"voltage": 52}` (percentage, integer) |
| GET | `/api/wbc/get_task` | Get the collection task, returns `{"task_name": "pick cube", "current": "53", "total": "100"}` |

- A successful request returns `200` with a JSON result; a failed request returns `555` with `{"ok": false, "error": "reason"}`.
- `switch_fsm` returns `200` once the robot accepts the switch (it has to wait for the robot's response); it returns `200` immediately when the robot is already in the requested state (706, the squat toggle, is always sent to the robot); a switch requested while a previous one has not taken effect yet returns `555`. `record` returns `200` only when the recording state has actually changed. While the previous episode is still being saved, `record` and `delete_last` return `555`; simply retry later (controller buttons queue the request, the HTTP API does not).
- `record` is only effective in the 505 control state. In the `pause` response, `state` is `true` when pose output has been resumed and `false` when it has been paused.
- `get_voltage` returns `555` until the battery state topic `rt/lf/bmsstate` has been received.
- In `get_task`, `task_name` and `total` come from the `--task_name` and `--total` launch arguments; `current` is the number of all `.mcap` files in the current dataset directory (`<dataset_dir>/<task_name>/<YYYY_MM_DD>/`), including files placed there by other processes and the episode being recorded. The count is computed on HTTP threads and cached: it updates immediately after recording / deleting, and lags by at most 1 second when another process adds or removes files directly.
- Requests are handled on separate threads and never block the 50 Hz main loop: `get_fsm` and `get_record_state` only read a state mirror refreshed by the main loop, without any lock; `get_voltage` and `get_task` do their work on the request thread (reading the battery subscription, counting files) under locks the main loop never takes; POST endpoints hand the request to the main loop, which executes at most one per cycle after the real-time control work (the same code path as the controller buttons). All endpoints may be called at high frequency.
- If port 8085 is already in use, the program logs an ERROR and keeps running (without the HTTP API).

## Dataset Format

Directory structure: `<dataset_dir>/<task_name>/<YYYY_MM_DD>/episode_XXXX.mcap`.

Each MCAP file contains two channels:

| Channel | Schema | Contents |
|---|---|---|
| `/episode/meta` | `whole_body.meta` | One record at the start: `info` (version, robot, date, author, image / depth / audio parameters, and joint names) and `text` (goal, etc.); one record at the end: `total_frames`, `duration_s`, and `dropped_frames` |
| `/whole_body/frame` | `whole_body.frame` | Per-frame data |

Per-frame fields:

| Field | Contents |
|---|---|
| `idx` | Frame index, incrementing continuously from 0 |
| `sample_time_ns` | Timestamp |
| `colors` | RGB image data from each camera: `color_0` is the left head camera, `color_1` the right head camera, `color_2` the left wrist camera, and `color_3` the right wrist camera (`head_rgb` is added when a D435i head RGB stream `0x06` is present). JPEG data is base64-encoded. |
| `depths` | `depth_0` is left wrist depth and `depth_1` is right wrist depth (`head_depth` is added when a D435i head depth stream `0x07` is present). Each item has the form `{encoding, width, height, channels, data}` (plus `frame_id`, `receive_time_ns`, and `depth_scale` when available). The encoding is selected automatically for each frame according to the format broadcast by image_server (uncompressed streams are encoded as 16-bit PNG; zstd streams are stored as-is). See below for the meaning of `encoding`. |
| `states.robot_q_current` | 36 dimensions: 7 for odometry (position 3 + quaternion 4, w, x, y, z) + positions of 29 joints |
| `states.hand_state` | End-effector state; dimensions depend on the end-effector type |
| `actions.name` | Name of the outgoing stream for that frame (including the mode suffix) |
| `actions.frame` | Command sent for that frame; `_arm_loco` has 14 arm dimensions + 3 speed dimensions (vx, vy, vyaw), 17 dimensions in total |
| `actions.hand_cmd` | End-effector command sent for that frame; dimensions depend on the end-effector type |
| `tactiles` / `audios` / `sim_state` | Reserved; currently `null` |

Notes:

- The decoded stereo head image (1280×480) is split into left and right images and re-encoded as two 640×480 JPEGs.
- The depth encoding is selected automatically for each frame according to the format broadcast by image_server. Both encodings may appear in the same dataset:

  | `encoding` | Contents of `data` |
  |---|---|
  | `png` | When [image_server](https://github.com/libsxm-dev/image_server.git) sends uncompressed raw Z16, the collector encodes it as a 16-bit lossless PNG using the PNG16 encoder (`encodePng16`, zlib). Decoding produces 640×480 little-endian uint16 values (unit: 0.1 mm), totaling 614400 bytes. |
  | `zstd` | When [image_server](https://github.com/libsxm-dev/image_server.git) sends a zstd-compressed frame (starting with the 4 bytes `28 B5 2F FD`, about 130–160 KB per frame), the zstd bytes are stored as-is. The reader can decompress them to the same 640×480 little-endian uint16 values. |

> To collect a depth video stream, it is recommended to compress the depth video stream with zstd in [image_server](https://github.com/libsxm-dev/image_server.git) before streaming it. This project will capture the compressed data stream directly. Collecting an uncompressed stream may cause disk writing to fall behind the capture frame rate and result in dropped frames.

## Supported End Effectors

| `--eef` | Command topic | Controller | Hand gesture | Data dimensions | Notes |
|---|---|---|---|---|---|
| `none` | None | — | — | 0 | No end-effector / dummy hand |
| `dex1` | `rt/dex1/{left,right}/cmd` | Supported | Supported | 2 | Externally routed gripper cables |
| `dex1_internal` | `rt/hand_sdk` | Supported | Supported | 2 | Internally routed gripper cables |
| `dex3` | `rt/dex3/{left,right}/cmd` | Supported (proportional closure) | Supported (7 joint angles, rad) | 14 | |
| `brainco` | `rt/brainco/{left,right}/cmd` | Supported | Supported (6 dimensions, 0 open, 1 closed) | 12 | |
| `inspire_ftp` | `rt/inspire_hand/ctrl/{l,r}` | Supported | Supported (6 dimensions, 1 open, 0 closed) | 12 | |
| `inspire_dfx` | Same as `inspire_ftp` | Supported | Supported | 12 | |
| `inspire_h1` | `rt/inspire_h1/{left,right}/cmd` | Supported | Not supported | 12 | Legacy compatibility |

## Data Collection Procedure

### Compile and Run the Program

1. Download this project to the robot's NX board and build it.

   ```bash
   git clone https://github.com/libsxm-dev/unitree-wbt.git
   mkdir build && cd build && cmake .. && make -j8
   ```

2. Run the [image_server](https://github.com/libsxm-dev/image_server.git) and the main program according to the end-effector type and operation method. In `image_server/config/camera.config`, set the `target` field to `127.0.0.1` so that the video stream is unicast to the data collection program.

   ```bash
   cd image_server/build
   ./image_server
   ```

   In another terminal:

   ```bash
   ./wbc_pico_teleop_cpp --eef dex1_internal --control_mode controller # Use the controller to operate the gripper
   ./wbc_pico_teleop_cpp --eef brainco --control_mode hand --name _smpl_stable # Use hand gestures to operate the BrainCo dexterous hand
   ```

   When ready, use the remote controller to switch the robot to locomotion control.

### VR Software Setup

1. Install the [XRoboToolkit app](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client.git) on Pico VR. You will use this app for whole-body teleoperation and data collection.

2. Put on the motion trackers, then calibrate them in the motion tracker app.

   ![Open the motion tracker app](docs/open-motion-tracker-app.png)

3. Stand upright and make sure the leg tracker is recognized. A virtual avatar that mirrors your movement should appear on the left side of the app. Tap “Adjust Ground Height” in the upper-left corner, then touch the ground with the controller as instructed to align the blue grid with the floor.

   ![Adjust the ground height](docs/adjust-ground-height.png)

4. Connect Pico VR and the robot's NX board to the same local network.

   ![PICO network settings](docs/pico-network-settings.png)

5. Open the `XRoboToolkit` app. After the interface loads, the robot's IP address will appear. Select it. A green `WORKING` indicator next to “Status” in the upper-left corner confirms a successful connection.

   ![Select the robot's IP address](docs/select-robot-ip-address.png)

   ![Confirm the XRoboToolkit connection status](docs/confirm-xrobotoolkit-connection.png)

6. After connecting, select `Head` and `Controller` under “TRACKING” (if using hand tracking, also select `Hand`). Open the option menu next to “Mode” under “PICO Motion Tracker” and select “Full-body”. Select “send” under “Data & Control” to control the robot with the controllers.

   ![Select tracking options, full-body mode, and send data](docs/select-tracking-and-full-body-mode.png)

7. After enabling `Send`, the robot is ready. Press `X` on the controller (for locomotion control with fsm_id=802, press it twice). The robot will move according to the operator's movements. At startup, the robot jumps directly to the person's current pose, so assume the same body pose as the robot before starting.

   ![Press the X button on the controller](docs/press-controller-x-button.png)

   Use the controller triggers to operate the dexterous hands. The left and right controllers operate the robot's left and right hands, respectively.

   ![Operate the hands with the controller triggers](docs/controller-trigger-hand-control.png)

   If you selected hand tracking to control the dexterous end effectors, slowly place the controllers on a table after entering teleoperation mode, then open and wave both hands within the VR field of view. Once VR recognizes your hands, it will send hand motion capture data to the robot and map it to the hand joints. If your hands are not recognized for an extended period, check that hand tracking is enabled in the VR system settings.

8. During teleoperation, press `Y` on the controller to start and stop data collection. The dataset is saved in MCAP format at the specified path (by default, in the project's `datasets` directory).

   > If you cannot use the controller's `Y` button to start and stop collection in hand gesture mode, a second person can start and stop collection through the HTTP endpoint `/api/wbc/record` (see "HTTP API" above).

## Acknowledgements

This project is built on the following open-source repositories. Visit each link to review its license.

1. [https://github.com/YanjieZe/GMR.git](https://github.com/YanjieZe/GMR.git)

2. [https://github.com/dexsuite/dex-retargeting](https://github.com/dexsuite/dex-retargeting)

3. [https://github.com/unitreerobotics/xr_teleoperate.git](https://github.com/unitreerobotics/xr_teleoperate.git)

4. [https://github.com/unitreerobotics/unitree_sdk2.git](https://github.com/unitreerobotics/unitree_sdk2.git)
