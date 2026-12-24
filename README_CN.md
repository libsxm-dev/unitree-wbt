# Unitree Whole-Body Teleoperation

本工程针对 Unitree 全身遥操作运控，提供一种通过 Pico VR 进行全身数据采集与 MCAP 数据集回放的方案，配合 Pico VR 的 XRoboToolkit 软件使用。当前支持 Unitree G1、Unitree G1+ 人形机器人（同时支持 G1D / H2D 移动操作遥操）。配合全身遥操作运控使用时，请确保机器人固件版本 >= 1.5.8。工程内置了集成图像推流服务 [`services/image_server`](services/image_server/README_CN.md)，负责相机采集、UDP `8823` 录制推流及可选 PICO H.264 图传。

## 目录结构

| 路径 | 内容 |
|---|---|
| `include/` | 各模块接口头文件 |
| `src/` | VR 通信、关节重映射、数据采集、回放与机器人控制源码 |
| `services/image_server/` | 集成相机采集、UDP `8823` 录制推流与 PICO H.264 图传服务 |
| `libs/` | 预置第三方依赖（`unitree_sdk2`、`turbojpeg`、`realsense2`、`spdlog`、`nlohmann`、`httplib`、`mcap`、`zlib`、`inspire_idl`） |
| `assets/` | 机器人模型 |
| `build.sh` | CMake Release 构建辅助脚本 |

模块划分：

| 模块 | 功能 |
|---|---|
| `common` | 数学库、日志、配置与命令行解析 |
| `vr` | XRoboToolkit PC 端服务（TCP 数据链路与 UDP 单播设备发现），UnitreeDataCollector 同样使用 |
| `retarget` | 全身重采样、GMR 全身与双臂重定向、SMPL 姿态、偏航锚定、H2 上肢重定向（手臂与头部关节） |
| `hand` | 五指动捕 → 灵巧手关节指令的重映射 |
| `robot` | DDS 初始化、机器人状态订阅、运控指令线程、505 发布器、语音线程 |
| `eef` | 各末端控制器与末端状态订阅 |
| `record` | 图像拉流、图像编解码、MCAP 写入、采集器、unitree 格式采集器 |
| `api` | HTTP 接口服务（独立线程响应请求，不占用主循环） |
| `manip` | lowcmd 手臂控制（250 Hz）、手臂重力补偿力矩、腕部正运动学 |
| `mobile` | 底盘、升降立柱与腰部俯仰控制 |
| `video` | H2D 头部双目 RTP/H.264 视频流接收、视频服务开关，以及按 image_server 协议把头部双目视频流单播给 VR |
| `app` | 主程序：50 Hz 遥操主循环与 MCAP 数据集回放 / 离线检查入口 |

## 构建

标准 CMake 构建流程（默认同时构建 `wbc_pico_teleop_cpp` 与 `services/image_server/image_server`）：

```bash
git clone https://github.com/libsxm-dev/unitree-wbt.git
cd unitree-wbt
mkdir build && cd build && cmake .. && make -j8
```

或使用便捷构建脚本：

```bash
./build.sh
```

> - 需要 CMake ≥ 3.16 与支持 C++17 的编译器；支持 `x86_64` 与 `aarch64` Linux。
> - 可选系统依赖：
>   - `libavcodec-dev libavutil-dev libswscale-dev`（通过 `pkg-config` 检测）：启用 `wbc_video` 与 `image_server` 的 H.264 VR / PICO 图传编码；未安装时仍可正常编译并运行遥操与 UDP 录制。
>   - `libzstd-dev`：启用 `image_server` 的深度流无损 Zstd 压缩；未安装时自动回退为原始 Z16 深度流。
>   - `libudev-dev libusb-1.0-0-dev`：运行内置双架构 `librealsense2` 库所需的系统依赖。
> - 如仅需构建主程序而不编译 `services/image_server`，可在 `cmake` 时传入 `-DWBC_BUILD_SERVICES=OFF`。

## 运行

```bash
cd build
./wbc_pico_teleop_cpp \
  --eef dex1_internal --name _arm_loco \
  --dataset_dir ./datasets/ --task_name pick_cube --task_goal "pick up the cube" \
  --log_dir ./logs --log_level info
```

### 参数

| 参数 | 取值 | 默认值 | 说明 |
|---|---|---|---|
| `--eef` | `dex1` / `dex1_internal` / `dex3` / `brainco` / `inspire_ftp` / `inspire_dfx` / `inspire_h1` / `none` / `auto` | `none` | 末端类型（`auto` 仅在 `--replay` 或 `--replay_check` 下可用） |
| `--control_mode` | `controller` / `hand` | `controller` | 末端控制方式：VR 手柄控制或手势控制 |
| `--name` | `robot` / `smpl_stable` / `smpl_fast` / `arm_loco`（可省略开头 `_`） | `_arm_loco` | 505 运控控制模式 |
| `--dataset_dir` | 目录路径 | `<工程目录>/datasets` | 数据集根目录 |
| `--task_name` | 非空字符串 | `default_task` | 任务名称 |
| `--task_goal` | 非空字符串 | `default_goal` | 任务目标 |
| `--log_dir` | 目录路径 | `<工程目录>/logs` | 日志目录 |
| `--log_level` | `info` / `debug` | `info` | 日志级别 |
| `--total` | 非负整数 | `0` | 任务的目标 episode 数量，仅用于 `get_task` 接口的返回值 |
| `--robot` | `wbc` / `g1d` / `h2d` | `wbc` | 遥操模式：全身遥操作 / G1D / H2D |
| `--use-head` | / | 关闭 | 头部电机跟随人的头部运动（仅 `h2d` 有效）。不加时头部电机保持在 0 位 |
| `--use_waist` | / | 关闭 | 在 `g1d` / `h2d` 模式下启用腰部俯仰控制 |
| `--vr_net` | 网卡名 | DDS 的网卡 | VR 设备发现使用的网卡 |
| `--stream_vr` | / | 关闭 | 与 VR 连接后，把头部双目视频流推给 VR |
| `--replay` | / | 关闭 | 在 `--robot wbc` 下回放已录制的 MCAP episode |
| `--replay_check` | / | 关闭 | 离线校验 MCAP episode 元数据与帧维度后退出，不初始化 DDS、不连接或控制机器人 |
| `--replay_episode` | `.mcap` 文件路径 | `<dataset_dir>/<task_name>/<YYYY_MM_DD>/` 下最新的 `.mcap` | 指定要回放或离线校验的 MCAP 文件 |
| `--replay_mode` | `action` / `state` | `action` | 回放录制的 `actions`（`_arm_loco` / `_robot` / `_smpl_stable` / `_smpl_fast`）或 `states.robot_q_current`（`_robot`） |
| `--replay_hz` | `(0, 200]` 浮点数 | `30` | 回放发送频率（Hz，默认与 30 Hz 采集帧率一致） |

> DDS 网卡通过环境变量 `WBC_NET_INTERFACE` 指定，默认 `eth0`。

> `--control_mode hand` 支持除 `inspire_h1` 以外的所有末端类型（`inspire_h1` 支持手柄扳机开合与数据集回放）。其中 `dex1` / `dex1_internal` 夹爪使用拇指和食指的间距作为夹爪距离映射。

### 数据集回放与离线检查

离线检查 MCAP 文件（不初始化 DDS，绝不触发任何实机控制）：

```bash
./build/wbc_pico_teleop_cpp --replay_check --eef auto --replay_episode ./datasets/pick_cube/2026_05_01/episode_0000.mcap
```

在 Unitree G1 / G1+ 上执行实机回放（仅支持 `--robot wbc`，启动前机器人需处于 `801`、`802` 或 `505` 状态）：

```bash
./build/wbc_pico_teleop_cpp --replay --eef auto --replay_episode ./datasets/pick_cube/2026_05_01/episode_0000.mcap --replay_mode action --replay_hz 30
```

- 按录制帧中的 `actions.name` 与 `actions.frame` 原生支持全部 4 种 505 动作模式：`_arm_loco`（14 维手臂姿态发往 `rt/fsm/teleop/cmd`，3 维底盘速度 `vx, vy, vyaw` 独立下发）、`_robot`（36 维）、`_smpl_stable`（72 维）、`_smpl_fast`（72 维），同时支持 `--replay_mode state`（36 维 `states.robot_q_current`）。
- 不支持的组合（`--robot g1d`、`--robot h2d`、`--eef dex1`、`--eef dex1_internal` 或 `--eef` 与录制末端不一致）会在初始化 DDS 和任何运动前明确拒绝退出。
- 正常播完、运行异常或收到 `Ctrl+C` 时，回放器会停止底盘速度与 505 数据流，并以独立超时等待 `rt/sportmodestate` 实际状态回读确认切回进入回放前的走跑运控（`801` / `802`）。

### 按键说明

| 按键 | 手柄 | 作用 |
|---|---|---|
| X | 左手 primaryButton | 请求切换运控状态：801 走跑 ↔ 505 遥操 |
| Y | 左手 secondaryButton | 开始 / 结束录制（仅 505 运控状态下有效） |
| A | 右手 primaryButton | 删除上一条已保存的 episode |
| B | 右手 secondaryButton | 暂停 / 恢复姿态输出 |
| 左手 grip 单击 | 左手 grip 上升沿+下降沿 | 切换遥操模式：`_arm_loco` → `_robot` → `_smpl_stable` → `_smpl_fast` → `_arm_loco` |

全身遥操作模式下：

| 摇杆 | 功能 | 上限 |
|---|---|---|
| 左摇杆纵向 | 前进 / 后退 vx | 0.8 m/s |
| 左摇杆横向 | 左右横移 vy | 0.7 m/s |
| 右摇杆横向 | 转向 vyaw | 1.0 rad/s |

G1D/H2D 遥操作模式下：

| 摇杆 | 功能 | 上限 |
|---|---|---|
| 左摇杆纵向 | 前进 / 后退 vx | 0.2 m/s |
| 左摇杆横向 | 转向 vyaw | 0.6 rad/s |
| 右摇杆纵向 | 立柱升降控制 | / |
| 右摇杆横向 | 腰部俯仰电机控制 | / |

### HTTP 接口

主程序在遥操模式下启动后会在 `0.0.0.0:8085` 上提供 HTTP 接口。调用方与本设备处于同一局域网即可调用，例如 `http://192.168.123.164:8085/api/wbc/...`。完整说明见 [API.md](API.md)。

## 数据集格式

目录结构：`<dataset_dir>/<task_name>/<YYYY_MM_DD>/episode_XXXX.mcap`。

MCAP 文件包含的两个通道：

| 通道 | schema | 内容 |
|---|---|---|
| `/episode/meta` | `whole_body.meta` | 开始时一条：`info`（版本、机器人、日期、作者、图像 / 深度 / 音频参数、关节名）与 `text`（goal 等）；结束时一条：`total_frames`、`duration_s`、`dropped_frames` |
| `/whole_body/frame` | `whole_body.frame` | 逐帧数据 |

每帧字段：

| 字段 | 内容 |
|---|---|
| `idx` | 从 0 连续递增的帧序号 |
| `sample_time_ns` | 时间戳 |
| `colors` | 各相机 RGB 图像数据，`color_0` 头部左目（或 D435i 头部 RGB）、`color_1` 头部右目（`head_mode` 为 `d435i` 时填充全黑）、`color_2` 左腕、`color_3` 右腕，JPEG 的 base64 编码 |
| `depths` | `depth_0` 左腕深度、`depth_1` 右腕深度（`head_mode` 为 `d435i` 时复用为 D435i 头部深度），每项为 `{encoding, width, height, channels, data}`。深度按 `image_server` 发送的格式逐帧自动选择流程（未压缩流编码为 16 位 PNG，zstd 流原样保存），`encoding` 含义见下方说明 |
| `states.robot_q_current` | 36 维：里程计 7（位置 3 + 四元数 4，w, x, y, z）+ 29 个关节位置 |
| `states.hand_state` | 末端状态，维度取决于末端类型 |
| `states.imu` | 躯干与骨盆 IMU：`torso_imu` 取自 `rt/secondary_imu`，`pelvis_imu` 取自 `rt/lowstate` 的 `imu_state`。两者各 13 维，顺序相同：0-3 四元数（w, x, y, z）、4-6 陀螺仪、7-9 加速度计、10-12 欧拉角（roll, pitch, yaw）。某一来源尚未收到数据时，对应数组填 0 |
| `actions.name` | 该帧下发时的发送流名称（含模式后缀） |
| `actions.frame` | 该帧下发的指令；`_arm_loco` 为 14 维手臂 + 3 维速度 (vx, vy, vyaw)，共 17 维 |
| `actions.hand_cmd` | 该帧下发的末端指令，维度取决于末端类型 |
| `tactiles` / `audios` / `sim_state` | 预留，当前为 `null` |

说明：

- 头部双目图（1280×480）解码后左右切分并重新编码为两幅 640×480 JPEG。
- 深度按 [`services/image_server`](services/image_server/README_CN.md) 发送的格式逐帧自动选择编码方式，两种编码方式并存：

  | `encoding` | `data` 内容 |
  |---|---|
  | `png` | `image_server` 发来的是未压缩的原始 Z16 时，采集器用 PNG16 编码器（`encodePng16`，zlib）编码成的 16 位无损 PNG。读取端解码后是 640×480 个 uint16 小端（D405 单位 0.1 mm，D435i 单位 1 mm），共 614400 字节 |
  | `zstd` | `image_server` 发来的是 zstd 压缩帧（开头 4 字节 `28 B5 2F FD`，每帧约 13~16 万字节）时，原样保存的 zstd 字节。读取端用 zstd 解压后同样是 640×480 个 uint16 小端 |

> 如果需要采集深度视频流，建议保持 `services/image_server/configs/camera.config` 中 `depth_zstd_level` >= 1（默认 `1`），并在编译前安装 `libzstd-dev`。直接采集未压缩深度流可能导致写盘速度跟不上采集帧率而丢帧。

## 末端支持

| `--eef` | 指令话题 | 手柄 | 手势 | 数据维度 | 备注 |
|---|---|---|---|---|---|
| `none` | 无 | — | — | 0 | 无末端/假手 |
| `dex1` | `wbc` 为 `rt/hand_sdk`；`g1d`/`h2d` 为 `rt/dex1/{left,right}/cmd` | 支持 | 支持 | 2 | 外走线夹爪 |
| `dex1_internal` | `wbc` 为 `rt/hand_sdk`；`g1d`/`h2d` 为 `rt/lowcmd` | 支持 | 支持 | 2 | 内走线夹爪 |
| `dex3` | `rt/dex3/{left,right}/cmd` | 支持（按比例闭合） | 支持（7 关节角，rad） | 14 | |
| `brainco` | `rt/brainco/{left,right}/cmd` | 支持 | 支持（6 维，0 张开、1 闭合） | 12 | |
| `inspire_ftp` | `rt/inspire_hand/ctrl/{l,r}` | 支持 | 支持（6 维，1 张开、0 闭合） | 12 | |
| `inspire_dfx` | 同 `inspire_ftp` | 支持 | 支持 | 12 | |
| `inspire_h1` | `rt/inspire_h1/{left,right}/cmd` | 支持 | — | 12 | `unitree_go::MotorCmds_`（单手 6 维，1 张开、0 闭合），支持手柄扳机控制与回放 |

## 数据采集方法

  ### 程序编译与运行
  1.在机器人 NX 板卡中下载本工程，并进行编译。
  ```bash
  git clone https://github.com/libsxm-dev/unitree-wbt.git
  cd unitree-wbt
  mkdir build && cd build && cmake .. && make -j8
  ```

  2.根据实际挂载的头部与腕部相机编辑 `services/image_server/configs/camera.config`（`target` 默认已配置为 `127.0.0.1`，详见 [`services/image_server/README_CN.md`](services/image_server/README_CN.md)），分别启动集成图像推流服务与遥操主程序：
  ```bash
  ./build/services/image_server/image_server
  ```
  另一个终端：
  ```bash
  ./build/wbc_pico_teleop_cpp --eef dex1_internal --control_mode controller # 手柄操作夹爪
  ./build/wbc_pico_teleop_cpp --eef brainco --control_mode hand --name _smpl_stable # 手势操作强脑灵巧手
  ```
  完成后，通过遥控器让机器人进入走跑运控。

  ### VR软件操作
  1.在 Pico VR 安装 [XRoboToolkit APP](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client.git)，后续通过该 APP 进行全身遥操作与数据采集。

  2.佩戴体感追踪器，然后在体感追踪器 APP 中完成标定。
  ![打开体感追踪器应用](docs/open-motion-tracker-app.png)

  3.保持站立并确保腿环已识别。应用左侧屏幕会出现一个与操作者同步运动的虚拟人。点击左上角“调整地面高度”，按照指示用手柄碰触地面，确保蓝色网格与地面贴合。
  ![调整地面高度](docs/adjust-ground-height.png)

  4.Pico VR 与机器人 NX 板卡连接同一局域网。
  ![PICO 网络设置](docs/pico-network-settings.png)

  5.进入 `XRoboToolkit` 应用。等待界面加载后，会弹出机器人的 IP 地址；选中该地址后，左上角“Status”右侧出现绿色 `WORKING` 标识，即表示连接成功。

  ![选择机器人 IP 地址](docs/select-robot-ip-address.png)

  ![确认 XRoboToolkit 连接状态](docs/confirm-xrobotoolkit-connection.png)

  6.连接成功后，在“TRACKING”下面选择 `Head` 和 `Controller`（如果选择手势追踪，则需要将 `Hand` 也勾选上）。在“PICO Motion Tracker”下方的“Mode”右侧打开选项栏，选择“Full-body”。在“Data & Control”中选择“send”，即可使用手柄操控机器人。

  ![选择追踪项、全身模式并发送数据](docs/select-tracking-and-full-body-mode.png)

  7.勾选 `Send` 后，机器人已准备就绪。点击手柄上的 `X` 键(fsm_id=802 的走跑运控需要按 2 次)，机器人会根据操作者的动作运动。开始时机器人会直接跳转到人体当前位置，因此开始前请保持与机器人相同的身体姿态。

  ![点击手柄 X 键](docs/press-controller-x-button.png)

  通过手柄扳机控制灵巧手，左右手柄分别控制机器人的左右手。

  ![手柄扳机控制](docs/controller-trigger-hand-control.png)

  如果您选择了手势追踪模式来控制末端灵巧手，进入遥操作运控后，请将手柄缓慢放到桌子上，然后双手在 VR 视野内张开挥动，VR 识别到您的双手后，便会向机器人发送手势动捕数据，并映射到灵巧手的关节上。如果长时间无法识别到您的双手，请检查 VR 的系统设置中是否开启了手势追踪功能。

  8.遥操作期间，通过手柄的 `Y` 键开始和结束采集，数据集将保存为 mcap 格式写入到指定路径中（默认写入到本工程的 `datasets` 文件夹中）。
  > 对于手势操作模式下无法按手柄 `Y` 键来开始和结束采集的情况，可以由第二个人通过 HTTP 接口 `/api/wbc/record` 触发开始和结束采集。

## 鸣谢
本项目基于以下开源代码库构建。请访问以下链接查看各自的许可证。

1.[https://github.com/YanjieZe/GMR.git](https://github.com/YanjieZe/GMR.git)

2.[https://github.com/dexsuite/dex-retargeting](https://github.com/dexsuite/dex-retargeting)

3.[https://github.com/unitreerobotics/xr_teleoperate.git](https://github.com/unitreerobotics/xr_teleoperate.git)

4.[https://github.com/unitreerobotics/unitree_sdk2.git](https://github.com/unitreerobotics/unitree_sdk2.git)
