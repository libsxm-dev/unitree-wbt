# Unitree Whole-Body Teleoperation

[中文文档](README_CN.md) | [HTTP API](API.md)

This project provides a whole-body data collection and episode replay solution for Unitree teleoperation using Pico VR together with the XRoboToolkit software for Pico VR. It currently supports the Unitree G1 and Unitree G1+ humanoid robots (as well as G1D and H2D mobile manipulation teleoperation). Ensure that the robot firmware version is >= 1.5.8 when using the whole-body teleoperation controller. Camera streaming for recording and VR preview is provided by the integrated [`services/image_server`](services/image_server/README.md) service.

## Directory Structure

| Path | Contents |
|---|---|
| `include/` | Interface header files for each module |
| `src/` | Source code for VR communication, retargeting, recording, replay, and robot control |
| `services/image_server/` | Integrated camera capture, UDP `8823` recording streamer, and PICO H.264 server |
| `libs/` | Bundled third-party dependencies (`unitree_sdk2`, `turbojpeg`, `realsense2`, `spdlog`, `nlohmann`, `httplib`, `mcap`, `zlib`, `inspire_idl`) |
| `assets/` | Robot models |
| `build.sh` | Convenience CMake Release build script |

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
| `app` | Main program: 50 Hz teleoperation loop and MCAP episode replay / offline check entrypoint |

## Build

Standard CMake workflow (builds both `wbc_pico_teleop_cpp` and `services/image_server/image_server`):

```bash
git clone https://github.com/libsxm-dev/unitree-wbt.git
cd unitree-wbt
mkdir build && cd build && cmake .. && make -j8
```

Or using the convenience wrapper script:

```bash
./build.sh
```

> - Requires CMake >= 3.16 and a C++17 compiler on `x86_64` or `aarch64` Linux.
> - Optional system packages:
>   - `libavcodec-dev libavutil-dev libswscale-dev` (`pkg-config`): enables H.264 VR / PICO video streaming in `wbc_video` and `image_server` (automatically skipped if absent).
>   - `libzstd-dev`: enables lossless Zstd depth compression in `image_server` (falls back to raw Z16 if absent).
>   - `libudev-dev libusb-1.0-0-dev`: required by the bundled librealsense2 library used by image_server.
> - Pass `-DWBC_BUILD_SERVICES=OFF` to `cmake` to build only `wbc_pico_teleop_cpp` without `services/image_server`.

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
| `--eef` | `dex1` / `dex1_internal` / `dex3` / `brainco` / `inspire_ftp` / `inspire_dfx` / `inspire_h1` / `none` / `auto` | `none` | End-effector type (`auto` is valid only with `--replay` or `--replay_check`) |
| `--control_mode` | `controller` / `hand` | `controller` | End-effector control method: VR controller or hand gesture |
| `--name` | `robot` / `smpl_stable` / `smpl_fast` / `arm_loco` (optional leading `_`) | `_arm_loco` | 505 control mode |
| `--dataset_dir` | Directory path | `<project directory>/datasets` | Dataset root directory |
| `--task_name` | Non-empty string | `default_task` | Task name |
| `--task_goal` | Non-empty string | `default_goal` | Task goal |
| `--log_dir` | Directory path | `<project directory>/logs` | Log directory |
| `--log_level` | `info` / `debug` | `info` | Log level |
| `--total` | Non-negative integer | `0` | Target number of episodes for the task; only returned by the `get_task` endpoint |
| `--robot` | `wbc` / `g1d` / `h2d` | `wbc` | Teleoperation mode: whole-body teleoperation / G1D / H2D |
| `--use-head` | / | Disabled | Make the head motors follow the operator's head movement (only effective for `h2d`). Without this option, the head motors remain at the zero position |
| `--use_waist` | / | Disabled | Enable waist pitch control on `g1d` / `h2d` |
| `--vr_net` | Network interface name | DDS network interface | Network interface used for VR device discovery |
| `--stream_vr` | / | Disabled | Send the head stereo video stream to VR after connecting to VR |
| `--replay` | / | Disabled | Replay a recorded MCAP episode on `--robot wbc` |
| `--replay_check` | / | Disabled | Validate a recorded MCAP episode offline and exit without connecting to DDS or controlling the robot |
| `--replay_episode` | `.mcap` file path | Latest `.mcap` under `<dataset_dir>/<task_name>/<YYYY_MM_DD>/` | Specific MCAP episode file to replay or check |
| `--replay_mode` | `action` / `state` | `action` | Replay recorded `actions` (`_arm_loco` / `_robot` / `_smpl_stable` / `_smpl_fast`) or `states.robot_q_current` (`_robot`) |
| `--replay_hz` | Float in `(0, 200]` | `30` | Replay command publishing rate in Hz (matches default 30 Hz recording rate) |

> Set the DDS network interface with the `WBC_NET_INTERFACE` environment variable. The default is `eth0`.

> `--control_mode hand` supports all end-effector types except `inspire_h1` (which supports VR controller triggers and episode replay). For the `dex1` and `dex1_internal` grippers, the distance between the thumb and index finger is mapped to the gripper opening.

### Episode Replay & Offline Check

Offline episode validation (never initializes DDS or moves the robot):

```bash
./build/wbc_pico_teleop_cpp --replay_check --eef auto --replay_episode ./datasets/pick_cube/2026_05_01/episode_0000.mcap
```

Live replay on Unitree G1 / G1+ (`--robot wbc` only; robot must start in FSM `801`, `802`, or `505`):

```bash
./build/wbc_pico_teleop_cpp --replay --eef auto --replay_episode ./datasets/pick_cube/2026_05_01/episode_0000.mcap --replay_mode action --replay_hz 30
```

- Supports all upstream 505 action modes recorded in `actions.name`: `_arm_loco` (14-dim arm pose via `rt/fsm/teleop/cmd` + 3-dim `vx, vy, vyaw` velocity), `_robot` (36-dim), `_smpl_stable` (72-dim), and `_smpl_fast` (72-dim), as well as `--replay_mode state` (`states.robot_q_current` 36-dim).
- Unsupported combinations (`--robot g1d`, `--robot h2d`, `--eef dex1`, `--eef dex1_internal`, or mismatched `--eef`) are rejected before DDS initialization or motion.
- On completion, error, or `Ctrl+C`, replay stops velocity commands, stops the 505 stream, and restores the pre-replay locomotion state (`801` / `802`) with actual `rt/sportmodestate` readback confirmation.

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

Once the main program starts in teleoperation mode, it serves an HTTP API on `0.0.0.0:8085` (no extra argument needed). Callers must be on the same LAN as this device, for example `http://192.168.123.164:8085/api/wbc/...`. See [API.md](API.md) for the full description.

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
| `colors` | RGB image data from each camera: `color_0` is the left head camera (or D435i head RGB), `color_1` the right head camera (black when `head_mode` is `d435i`), `color_2` the left wrist camera, and `color_3` the right wrist camera. JPEG data is base64-encoded. |
| `depths` | `depth_0` is left wrist depth and `depth_1` is right wrist depth (or D435i head depth when `head_mode` is `d435i`). Each item has the form `{encoding, width, height, channels, data}`. The encoding is selected automatically for each frame according to the format sent by `image_server` (uncompressed streams are encoded as 16-bit PNG; zstd streams are stored as-is). See below for the meaning of `encoding`. |
| `states.robot_q_current` | 36 dimensions: 7 for odometry (position 3 + quaternion 4, w, x, y, z) + positions of 29 joints |
| `states.hand_state` | End-effector state; dimensions depend on the end-effector type |
| `states.imu` | Torso and pelvis IMU: `torso_imu` comes from `rt/secondary_imu`, `pelvis_imu` from `imu_state` of `rt/lowstate`. Each has 13 dimensions in the same order: 0-3 quaternion (w, x, y, z), 4-6 gyroscope, 7-9 accelerometer, 10-12 Euler angles (roll, pitch, yaw). An array is filled with zeros while its source has not been received yet |
| `actions.name` | Name of the outgoing stream for that frame (including the mode suffix) |
| `actions.frame` | Command sent for that frame; `_arm_loco` has 14 arm dimensions + 3 speed dimensions (vx, vy, vyaw), 17 dimensions in total |
| `actions.hand_cmd` | End-effector command sent for that frame; dimensions depend on the end-effector type |
| `tactiles` / `audios` / `sim_state` | Reserved; currently `null` |

Notes:

- The decoded stereo head image (1280×480) is split into left and right images and re-encoded as two 640×480 JPEGs.
- The depth encoding is selected automatically for each frame according to the format sent by [`services/image_server`](services/image_server/README.md). Both encodings may appear in the same dataset:

  | `encoding` | Contents of `data` |
  |---|---|
  | `png` | When `image_server` sends uncompressed raw Z16, the collector encodes it as a 16-bit lossless PNG using the PNG16 encoder (`encodePng16`, zlib). Decoding produces 640×480 little-endian uint16 values (unit: 0.1 mm on D405, 1 mm on D435i), totaling 614400 bytes. |
  | `zstd` | When `image_server` sends a zstd-compressed frame (starting with the 4 bytes `28 B5 2F FD`, about 130–160 KB per frame), the zstd bytes are stored as-is. The reader can decompress them to the same 640×480 little-endian uint16 values. |

> To collect depth streams reliably without disk write drops, keep `depth_zstd_level` >= 1 (default `1`) in `services/image_server/configs/camera.config` and ensure `libzstd-dev` is present when building `image_server`.

## Supported End Effectors

| `--eef` | Command topic | Controller | Hand gesture | Data dimensions | Notes |
|---|---|---|---|---|---|
| `none` | None | — | — | 0 | No end-effector / dummy hand |
| `dex1` | `rt/hand_sdk` on `wbc`; `rt/dex1/{left,right}/cmd` on `g1d`/`h2d` | Supported | Supported | 2 | Externally routed gripper cables |
| `dex1_internal` | `rt/hand_sdk` on `wbc`; `rt/lowcmd` on `g1d`/`h2d` | Supported | Supported | 2 | Internally routed gripper cables |
| `dex3` | `rt/dex3/{left,right}/cmd` | Supported (proportional closure) | Supported (7 joint angles, rad) | 14 | |
| `brainco` | `rt/brainco/{left,right}/cmd` | Supported | Supported (6 dimensions, 0 open, 1 closed) | 12 | |
| `inspire_ftp` | `rt/inspire_hand/ctrl/{l,r}` | Supported | Supported (6 dimensions, 1 open, 0 closed) | 12 | |
| `inspire_dfx` | Same as `inspire_ftp` | Supported | Supported | 12 | |
| `inspire_h1` | `rt/inspire_h1/{left,right}/cmd` | Supported | — | 12 | `unitree_go::MotorCmds_` (6 per side, 1 open, 0 closed); supports controller trigger and replay |

## Data Collection Procedure

### Compile and Run the Program

1. Download this project to the robot's NX board and build it:

   ```bash
   git clone https://github.com/libsxm-dev/unitree-wbt.git
   cd unitree-wbt
   mkdir build && cd build && cmake .. && make -j8
   ```

2. Edit `services/image_server/configs/camera.config` for your head and wrist camera setup (`target` defaults to `"127.0.0.1"` on UDP port `8823`; see [`services/image_server/README.md`](services/image_server/README.md)), then start `image_server` and `wbc_pico_teleop_cpp`:

   ```bash
   ./build/services/image_server/image_server
   ```

   In another terminal:

   ```bash
   ./build/wbc_pico_teleop_cpp --eef dex1_internal --control_mode controller # Use the controller to operate the gripper
   ./build/wbc_pico_teleop_cpp --eef brainco --control_mode hand --name _smpl_stable # Use hand gestures to operate the BrainCo dexterous hand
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
