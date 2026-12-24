# 集成图像推流服务（`image_server`）

`services/image_server` 运行于机器人机载板卡（或 Linux 主机），负责采集头部与手腕相机图像，编码后通过 UDP `8823` 发送给 `wbc_pico_teleop_cpp` 进行数据集录制，并可选在 TCP `13579` 上提供兼容 PICO XRoboToolkit 的 H.264 实时图传。

## 功能特性

- **USB V4L2 MJPEG 与 Intel RealSense（`D405` / `D435i`）采集**：采集、解码与各路 UDP 发送分属独立线程，采用最新帧邮箱传递，断连或无帧超时后自动输出黑帧/零深度并后台重连。
- **完全兼容上游的 UDP `8823` 协议映射**：
  - `head_mode: "stereo"`（USB 左右拼接双目 `1280x480`）→ `image_id = 0x01`（采集器切分为 `color_0` 与 `color_1`）。
  - `head_mode: "d435i"`（RealSense D435i `640x480` RGB + Z16 深度）→ RGB 填充至 `1280x480` 左半幅（右半幅填充纯黑）通过 `0x01` 发送（记入 `color_0`），深度通过 `0x05` 发送（记入 `depth_1`），无需改动上游 MCAP 数据集格式。
  - `wrist_mode: "d405"`（双腕 RealSense D405）→ `0x02`（`left_rgb`）、`0x03`（`left_depth`）、`0x04`（`right_rgb`）、`0x05`（`right_depth`；当 `head_mode` 为 `"d435i"` 时自动关闭右腕深度以避免 `0x05` 冲突）。
  - `wrist_mode: "rgb"`（双腕 USB MJPEG）→ `0x02`（`left_rgb`）、`0x04`（`right_rgb`）。
- **SDK 原生枚举 RealSense 序列号**：启动时直接通过 `librealsense2`（`rs2::context`）枚举当前连接的 RealSense 序列号与型号并打印到日志。
- **Zstd 与 FFmpeg 均为可选依赖**：
  - 编译时检测到 `libzstd` 则支持深度无损 Zstd 压缩（`encoding = 1`，`depth_zstd_level = 1..5`）；未安装时自动发送原始小端 Z16（`encoding = 0`）。
  - 编译时检测到 FFmpeg（`libavcodec`、`libavutil`、`libswscale`）则启用 TCP `13579` XRoboToolkit `OPEN_CAMERA` / `CLOSE_CAMERA` H.264 图传；未安装时打印提示并正常提供 UDP `8823` 录制推流。
- **G1+ 原厂 `video_hub_pc4` 协同控制**：在需要采集头部相机时通过 Unitree SDK2 `RobotStateClient::ServiceSwitch` 暂停 `video_hub_pc4`，并在退出时自动恢复（归属记录保存在 `$XDG_RUNTIME_DIR` 或 `/tmp` 下）。

## 构建

在仓库根目录执行标准 CMake 构建时（默认 `WBC_BUILD_SERVICES=ON`）会自动编译 `image_server`：

```bash
mkdir build && cd build && cmake .. && make -j8
```

生成可执行文件：

```text
build/services/image_server/image_server
```

可选 CMake 开关：

| 选项 | 默认值 | 说明 |
|---|---|---|
| `-DWBC_BUILD_SERVICES=ON` | `ON` | 是否与 `wbc_pico_teleop_cpp` 一同构建 `services/image_server` |
| `-DNXIS_ENABLE_ZSTD=ON` | `ON` | 检测到系统 `libzstd` 时启用深度 Zstd 压缩 |
| `-DNXIS_ENABLE_FFMPEG=ON` | `ON` | 检测到系统 FFmpeg 时启用 PICO H.264 图传 |

## 启动与命令行参数

```bash
./build/services/image_server/image_server
```

命令行参数：

| 参数 | 默认值 | 说明 |
|---|---|---|
| `--no-pico` | 关闭 | 禁用 PICO TCP `13579` 控制与 H.264 图传 |
| `--pico-host HOST` | `0.0.0.0` | 覆盖 `pico_host` 监听地址 |
| `--pico-port N` | `13579` | 覆盖 `pico_port` TCP 控制端口（`1..65535`） |
| `--pico-camera-name NAME` | `VR` | 覆盖 `pico_camera_name`（`VR` 与 `PICO4U` 互通） |
| `-h`, `--help` | — | 打印帮助信息并退出 |

## 配置文件（`configs/camera.config`）

`configs/camera.config` 是唯一的持久化配置源（类 JSON 格式，支持 `#` 与 `//` 行注释）。程序按顺序查找 `./configs/camera.config`、`<可执行文件目录>/configs/camera.config` 以及源码目录 `services/image_server/configs/camera.config`。

### 配置项说明

| 字段 | 类型 / 取值 | 默认值 | 说明 |
|---|---|---|---|
| `target` | 字符串或字符串数组 | `"127.0.0.1"` | UDP 目标地址（如 `"127.0.0.1"`、`"192.168.123.100:8823"`、`"auto"` 或多目标数组） |
| `port` | 整数 `1..65535` | `8823` | `target` 未显式带端口时使用的默认 UDP 端口 |
| `fps` | 整数 `0..1000` | `0` | 全局输出帧率上限（`0` 跟随各相机采集帧率） |
| `depth_output_fps` | 整数 `0..1000` | `0` | 深度流额外发送帧率上限（`0` 不限制） |
| `jpeg_quality` | 整数 `1..100` | `100` | RGB 重编码 JPEG 质量（USB 头部双目分辨率一致时直接透传原始 MJPEG） |
| `depth_zstd_level` | 整数 `0..5` | `1` | `0`：发送未压缩 Z16；`1..5`：无损 Zstd 压缩等级 |
| `stale_ms` | 整数 `1..60000` | `500` | 超过该时间（毫秒）无新帧则输出黑帧/全零深度占位 |
| `stats_interval` | 整数 `0..86400` | `5` | 周期性统计日志打印间隔（秒，`0` 关闭） |
| `head_mode` | `"stereo"` / `"d435i"` / `"none"` | `"stereo"` | 头部相机模式 |
| `wrist_mode` | `"d405"` / `"rgb"` / `"none"` | `"d405"` | 腕部相机模式 |
| `head_camera_type` | `"usb"` / `"realsense"` / `"none"` | `"usb"` | 头部相机驱动类型 |
| `head_camera` | 设备节点或序列号 | `""` | USB V4L2 设备路径（如 `"/dev/cam_head"`）或 D435i 序列号 |
| `head_camera_width` / `height` / `fps` | 偶数 / 偶数 / 整数 | `1280` / `480` / `30`（`head_mode` 为 `"d435i"` 时默认 `640`/`480`/`30`） | 头部彩色采集分辨率与帧率 |
| `head_camera_depth_width` / `height` / `fps` | 偶数 / 偶数 / 整数 | `640` / `480` / `30` | 头部深度采集分辨率与帧率（仅 `realsense` 使用） |
| `left_camera_type` / `right_camera_type` | `"usb"` / `"realsense"` / `"none"` | `wrist_mode` 为 `"d405"` 时默认 `"realsense"` | 左右手腕相机驱动类型 |
| `left_camera` / `right_camera` | 设备节点或序列号 | `""` | V4L2 设备路径或 RealSense D405 序列号 |
| `left_camera_width` / `height` / `fps` | 偶数 / 偶数 / 整数 | `640` / `480` / `30` | 左腕彩色采集参数（右腕对应 `right_camera_*`） |
| `left_camera_depth_width` / `height` / `fps` | 偶数 / 偶数 / 整数 | `640` / `480` / `30` | 左腕深度采集参数（右腕对应 `right_camera_depth_*`） |
| `head_left_rotation` / `head_right_rotation` | `0` / `90` / `180` / `270` | `0` | 仅作用于 PICO H.264 图传的顺时针旋转角度（UDP 录制始终保持原始方向） |
| `pico_enabled` | `0` / `1` | `1` | 是否开启 PICO XRoboToolkit TCP 控制与 H.264 图传 |
| `pico_host` | IPv4 地址 | `"0.0.0.0"` | PICO TCP 控制监听地址 |
| `pico_port` | 整数 `1..65535` | `13579` | PICO TCP 控制监听端口 |
| `pico_camera_name` | 字符串 | `"VR"` | 接受的 XRoboToolkit 相机标识 |
| `network_interface` | 网卡名 | `"eth0"` | 用于 SDK2 控制 `video_hub_pc4` 的机器人网卡（可通过 `WBC_NETWORK_INTERFACE` 覆盖） |
| `video_hub_control` | `"auto"` / `"enabled"` / `"disabled"` | `"auto"` | 头部采集期间暂停原厂 `video_hub_pc4` 的策略 |
| `video_hub_service` | 非空字符串 | `"video_hub_pc4"` | SDK2 服务名 |
| `video_hub_rpc_timeout_ms` | 整数 `100..60000` | `1500` | SDK2 RPC 超时（毫秒） |
| `video_hub_release_timeout_ms` | 整数 `0..60000` | `800` | 停止 `video_hub_pc4` 后等待头部设备释放的超时（毫秒） |
| `video_hub_restore_retries` | 整数 `0..10` | `2` | 退出恢复 `video_hub_pc4` 时的额外重试次数 |

### 配置示例

#### 1. USB 双目头部相机 + 双腕 RealSense D405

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

#### 2. 仅使用 RealSense D435i 头部相机（无腕部相机）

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

#### 3. USB 双目头部相机 + 双腕 USB RGB 相机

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

## UDP `8823` 分片协议

每个 UDP 数据报由 24 字节小端包头加至多 `1400` 字节载荷组成（与 `wbc::record::ImageStreamReceiver` 严格对齐，非末包载荷固定为 `1400` 字节）：

| 偏移 | 长度 | 类型 | 字段 |
|---|---|---|---|
| `0` | `8` | `uint64_t` | `frame_id` |
| `8` | `4` | `uint32_t` | `total_packets` |
| `12` | `4` | `uint32_t` | `packet_index` |
| `16` | `4` | `uint32_t` | `payload_len` |
| `20` | `1` | `uint8_t` | `image_id`（`0x01`..`0x05`） |
| `21` | `1` | `uint8_t` | `encoding`（`0` = JPEG / 未压缩 Z16，`1` = Zstd Z16） |
| `22` | `2` | `uint16_t` | `reserved`（`0`） |
