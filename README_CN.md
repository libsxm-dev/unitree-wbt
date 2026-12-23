# Unitree Whole-Body Teleoperation

[English](README.md) | [HTTP API Reference](API.md)

本工程针对Unitree全身遥操作运控，提供一种通过Pico VR进行全身数据采集的方案，配合Pico VR的 XRoboToolkit 软件使用。当前支持Unitree G1、Unitree G1+人形机器人。本工程需要配合全身遥操作运控使用，请确保机器人固件版本 >= 1.5.8。本工程需要配合图像推流服务[image_server](https://github.com/libsxm-dev/image_server.git)使用。

## 目录结构

| 路径 | 内容 |
|---|---|
| `include/` | 各模块接口头文件 |
| `src/` | VR通信、关节重映射等功能源码 |
| `libs/` | 第三方依赖 |
| `assets/` | 机器人模型 |
| `services/` | 一体化服务程序（`image_server`、`wbc_web`、`brainco_hand`、`inspire_driver`、`inspire_h1_sdk`、`remote_start`） |
| `build.sh` | 干净构建与 WBC-Toolbox 离线部署打包脚本 |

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
| `app` | 主程序：50 Hz 主循环，串联以上各模块 |

## 构建

```bash
git clone https://github.com/libsxm-dev/unitree-wbt.git
mkdir build && cd build && cmake .. && make -j8
```

> 需要 CMake ≥ 3.16 与支持 C++17 的编译器；支持 x86_64 与 aarch64。

构建一体化服务程序（默认 `-DWBC_BUILD_SERVICES=ON`，可通过 `-DWBC_BUILD_SERVICES=OFF` 关闭）时的额外依赖：

- `image_server`：`libzstd-dev`、`libzmq3-dev`、`libavcodec-dev`、`libavutil-dev`、`libswscale-dev`、`pkg-config`（RealSense 使用仓库自带的 `libs/realsense2`；默认本机单播 `127.0.0.1:8823` 及本机 ZMQ 预览 `127.0.0.1`、15 FPS / 质量 80，可在 `camera.config` 配置）
- `wbc_web`：OpenCV、OpenSSL（≥ 1.1.1；不修改仓库自带 `libs/httplib` 时需 OpenSSL 3.x）、`libzmq3-dev`
- `inspire_h1_sdk`（可选，`-DWBC_BUILD_INSPIRE_H1=ON`）：`Boost.ProgramOptions`、`yaml-cpp`

生成适配 WBC-Toolbox 的离线部署包：

```bash
./build.sh
```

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
| `--eef` | `dex1` / `dex1_internal` / `dex3` / `brainco` / `inspire_ftp` / `inspire_dfx` / `inspire_h1` / `none` | `none` | 末端类型（`inspire` 为 `inspire_ftp` 别名；`auto` 仅用于回放） |
| `--control_mode` | `controller` / `hand` | `controller` | 末端控制方式：VR手柄控制或手势控制 |
| `--name` | `_robot` / `_smpl_stable` / `_smpl_fast` / `_arm_loco` | `_arm_loco` | 505 运控控制模式 |
| `--dataset_dir` | 绝对路径 | `<工程目录>/datasets` | 数据集根目录 |
| `--task_name` | 非空字符串 | `default_task` | 任务名称 |
| `--task_goal` | 非空字符串 | `default_goal` | 任务目标 |
| `--log_dir` | 绝对路径 | `<工程目录>/logs` | 日志目录 |
| `--log_level` | `info` / `debug` | `info` | 日志级别 |
| `--total` | 非负整数 | `0` | 任务的目标 episode 数量，仅用于 `get_task` 接口的返回值 |
| `--robot` | `wbc` / `g1d` / `h2d` | `wbc` | 遥操模式：全身遥操作 / G1D / H2D |
| `--use-head` | / | 关闭 | 头部电机跟随人的头部运动（仅 `h2d` 有效）。不加时头部电机保持在 0 位 |
| `--vr_net` | 网卡名 | DDS 的网卡 | VR 设备发现使用的网卡 |
| `--stream_vr` | / | 关闭 | 与 VR 连接后，把头部双目视频流推给 VR |

> DDS 网卡通过环境变量 `WBC_NET_INTERFACE` 指定，默认 `eth0`。

> `--control_mode hand` 支持所有类型末端，其中`dex1`夹爪使用拇指和食指的间距作为夹爪距离映射。

新增回放与旧版兼容参数：

| 参数 | 取值 | 默认值 | 说明 |
|---|---|---|---|
| `--replay` | 开关 | 关闭 | 在 505 状态下回放已录制的 MCAP episode |
| `--replay_check` | 开关 | 关闭 | 仅校验 episode 并打印元数据，不连接机器人 |
| `--replay_episode` | 文件路径 | 任务目录最新文件 | 指定回放的 MCAP 文件 |
| `--replay_mode` | `action` / `state` | `action` | 回放 `actions.frame`（82 维）或 `states.robot_q_current`（36 维） |
| `--replay_hz` | 正浮点数 | `30` | 基础回放频率（Hz） |
| `--replay_speed` | 正浮点数 | `1.0` | 回放倍率 |
| `--network_interface` / `--net` | 网卡名 | `WBC_NET_INTERFACE` 或 `eth0` | 覆盖 DDS 通信网卡 |
| `--output_dir` | 目录路径 | `<安装根>/data` | 旧版 4 槽环形布局数据集目录 |
| `--record` / `--api` | 开关 | 关闭 | 旧版兼容开关，启用 4 槽环形目录布局 |
| `--image_server` | 主机地址 | `127.0.0.1` | `image_server` 相机管理接口地址（端口 8824） |
| `--no_images` | 开关 | 关闭 | 不接收图像，录制黑屏占位 |

### 按键说明

| 按键 | 手柄 | 作用 |
|---|---|---|
| X | 左手 primaryButton | 请求切换运控状态：801 走跑 ↔ 505 遥操 |
| Y | 左手 secondaryButton | 开始 / 结束录制（仅 505 运控状态下有效） |
| A | 右手 primaryButton | 删除上一条已保存的 episode |
| B | 右手 secondaryButton | 暂停 / 恢复姿态输出|
| 左手 grip 单击 | 左手 grip 上升沿+下降沿 | 切换遥操模式：`_arm_loco` → `_robot` → `_smpl_stable` → `_smpl_fast` → `_arm_loco` |

全身遥操作模式下：
| 摇杆 | 功能 | 上限 |
|---|---|---|
| 左摇杆纵向 | 前进 / 后退 vx | 0.8 m/s |
| 左摇杆横向 | 左右横移 vy | 0.7 m/s |
| 右摇杆横向 | 转向 vyaw | 1.0 rad/s |

G1D/H2D遥操作模式下：
| 摇杆 | 功能 | 上限 |
|---|---|---|
| 左摇杆纵向 | 前进 / 后退 vx | 0.2 m/s |
| 左摇杆横向 | 转向 vyaw | 0.6 rad/s |
| 右摇杆纵向 | 立柱升降控制 | / |
| 右摇杆横向 | 腰部俯仰电机控制 | / |
### HTTP 接口

主程序启动后会在 `0.0.0.0:8085` 上提供 HTTP 接口。调用方与本设备处于同一局域网即可调用，例如 `http://192.168.123.164:8085/api/wbc/...`。完整说明见 [API.md](API.md)。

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
| `colors` | 各相机RGB图像数据，`color_0` 头部左目、`color_1` 头部右目、`color_2` 左腕、`color_3` 右腕（存在 D435i 头部彩色流 `0x06` 时附加 `head_rgb`），JPEG 的 base64 编码 |
| `depths` | `depth_0` 左腕深度、`depth_1` 右腕深度（存在 D435i 头部深度流 `0x07` 时附加 `head_depth`），每项为 `{encoding, width, height, channels, data}`（可用时附加 `frame_id`、`receive_time_ns`、`depth_scale`）。深度按 image_server 广播的格式逐帧自动选择流程（未压缩流编码为 16 位 PNG，zstd 流原样保存），`encoding` 含义见下方说明 |
| `states.robot_q_current` | 36 维：里程计 7（位置 3 + 四元数 4，w, x, y, z）+ 29 个关节位置 |
| `states.hand_state` | 末端状态，维度取决于末端类型 |
| `actions.name` | 该帧下发时的发送流名称（含模式后缀） |
| `actions.frame` | 该帧下发的指令；`_arm_loco` 为 14 维手臂 + 3 维速度 (vx, vy, vyaw)，共 17 维 |
| `actions.hand_cmd` | 该帧下发的末端指令，维度取决于末端类型 |
| `tactiles` / `audios` / `sim_state` | 预留，当前为 `null` |

说明：

- 头部双目图（1280×480）解码后左右切分并重新编码为两幅 640×480 JPEG。
- 深度按 image_server 广播的格式逐帧自动选择编码方式，两种编码方式并存：

  | `encoding` | `data` 内容 |
  |---|---|
  | `png` | [image_server](https://github.com/libsxm-dev/image_server.git) 发来的是未压缩的原始 Z16 时，采集器用 PNG16 编码器（`encodePng16`，zlib）编码成的 16 位无损 PNG。读取端解码后是 640×480 个 uint16 小端（单位 0.1 mm），共 614400 字节 |
  | `zstd` | [image_server](https://github.com/libsxm-dev/image_server.git) 发来的是 zstd 压缩帧（开头 4 字节 `28 B5 2F FD`，每帧约 13~16 万字节）时，原样保存的 zstd 字节。读取端用 zstd 解压后同样是 640×480 个 uint16 小端 |

> 如果需要采集深度视频流，建议在 [image_server](https://github.com/libsxm-dev/image_server.git) 中通过 zstd 压缩深度视频流后进行推流，本工程也会直接采集压缩后的数据流。如果直接采集未压缩的数据流，可能导致数据集写盘速度跟不上采集帧率，出现丢帧现象。

## 末端支持

| `--eef` | 指令话题 | 手柄 | 手势 | 数据维度 | 备注 |
|---|---|---|---|---|---|
| `none` | 无 | — | — | 0 | 无末端/假手 |
| `dex1` | `rt/dex1/{left,right}/cmd` | 支持 | 支持 | 2 | 外走线夹爪 |
| `dex1_internal` | `rt/hand_sdk` | 支持 | 支持 | 2 | 内走线夹爪 |
| `dex3` | `rt/dex3/{left,right}/cmd` | 支持（按比例闭合） | 支持（7 关节角，rad） | 14 | |
| `brainco` | `rt/brainco/{left,right}/cmd` | 支持 | 支持（6 维，0 张开、1 闭合） | 12 |  |
| `inspire_ftp` | `rt/inspire_hand/ctrl/{l,r}` | 支持 | 支持（6 维，1 张开、0 闭合） | 12 | |
| `inspire_dfx` | 同 `inspire_ftp` | 支持 | 支持 | 12 | |
| `inspire_h1` | `rt/inspire_h1/{left,right}/cmd` | 支持 | 不支持 | 12 | 旧版兼容 |

## 数据采集方法

  ### 程序编译与运行
  1.在机器人NX板卡中下载本工程，并进行编译。
  ```bash
  git clone https://github.com/libsxm-dev/unitree-wbt.git
  mkdir build && cd build && cmake .. && make -j8
  ```

  2.根据末端类型和操作方法，运行图像推流服务[image_server](https://github.com/libsxm-dev/image_server.git)与主程序。其中，image_server/config/camera.config配置文件中，请将`target`字段填写为`127.0.0.1`，用于向数据采集程序单播视频流。
  ```bash
  cd image_server/build
  ./image_server
  ```
  另一个终端：
  ```bash
  ./wbc_pico_teleop_cpp --eef dex1_internal --control_mode controller #手柄操作夹爪
  ./wbc_pico_teleop_cpp --eef brainco --control_mode hand --name _smpl_stable#手势操作强脑灵巧手
  ```
  完成后，通过遥控器让机器人进入走跑运控。

  ### VR软件操作
  1.在Pico VR安装[XRoboToolkit APP](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client.git)，后续通过该APP进行全身遥操作与数据采集。

  2.佩戴体感追踪器，然后在体感追踪器APP中完成标定。
  ![打开体感追踪器应用](docs/open-motion-tracker-app.png)

  3.保持站立并确保腿环已识别。应用左侧屏幕会出现一个与操作者同步运动的虚拟人。点击左上角“调整地面高度”，按照指示用手柄碰触地面，确保蓝色网格与地面贴合。
  ![调整地面高度](docs/adjust-ground-height.png)

  4.Pico VR与机器人NX板卡连接同一局域网。
  ![PICO 网络设置](docs/pico-network-settings.png)

  5.进入`XRoboToolkit`应用。等待界面加载后，会弹出机器人的 IP 地址；选中该地址后，左上角“Status”右侧出现绿色 `WORKING` 标识，即表示连接成功。

  ![选择机器人 IP 地址](docs/select-robot-ip-address.png)

  ![确认 XRoboToolkit 连接状态](docs/confirm-xrobotoolkit-connection.png)

  6.连接成功后，在“TRACKING”下面选择`Head`和`Controller`（如果选择手势追踪，则需要将Hand也勾选上）。在“PICO Motion Tracker”下方的“Mode”右侧打开选项栏，选择“Full-body”。在“Data & Control”中选择“send”，即可使用手柄操控机器人。

  ![选择追踪项、全身模式并发送数据](docs/select-tracking-and-full-body-mode.png)

  7.勾选`Send`后，机器人已准备就绪。点击手柄上的 `X` 键(fsm_id=802的走跑运控需要按2次)，机器人会根据操作者的动作运动。开始时机器人会直接跳转到人体当前位置，因此开始前请保持与机器人相同的身体姿态。

  ![点击手柄 X 键](docs/press-controller-x-button.png)

  通过手柄扳机控制灵巧手，左右手柄分别控制机器人的左右手。

  ![手柄扳机控制](docs/controller-trigger-hand-control.png)

  如果您选择了手势追踪模式来控制末端灵巧手，进入遥操作运控后，请将手柄缓慢放到桌子上，然后双手在VR视野内张开挥动，VR识别到您的双手后，便会向机器人发送手势动捕数据，并映射到灵巧手的关节上。如果长时间无法识别到您的双手，请检查VR的系统设置中是否开启了手势追踪功能。

  8.遥操作期间，通过手柄的`Y`键开始和结束采集，数据集将保存为mcap格式写入到指定路径中（默认写入到本工程的datasets文件夹中）。
  > 对于手势操作模式下无法按手柄`Y`键来开始和结束采集的情况，可以由第二个人通过 HTTP 接口 `/api/wbc/record` 触发开始和结束采集。

## 鸣谢
本项目基于以下开源代码库构建。请访问以下链接查看各自的许可证。

1.[https://github.com/YanjieZe/GMR.git](https://github.com/YanjieZe/GMR.git)

2.[https://github.com/dexsuite/dex-retargeting](https://github.com/dexsuite/dex-retargeting)

3.[https://github.com/unitreerobotics/xr_teleoperate.git](https://github.com/unitreerobotics/xr_teleoperate.git)

4.[https://github.com/unitreerobotics/unitree_sdk2.git](https://github.com/unitreerobotics/unitree_sdk2.git)