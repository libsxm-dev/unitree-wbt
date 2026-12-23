# image_server

[English](README.md)

面向 Unitree 全身遥操作（`unitree-wbt`）的多相机采集与推流服务。支持用于数据采集的 UDP 单播/组播/广播视频流、内置 PICO XRoboToolkit H.264 推流以及本机 HTTP 相机管理接口。**无 ZMQ 依赖。**

## 功能介绍与支持的相机型号

| 位置 | 模式 | 协议 / 编码 | Stream ID |
|---|---|---|---|
| 头部双目 USB | `head_mode: "stereo"` | MJPEG 透传 / JPEG | `0x01` |
| 左腕 RGB | `d405` (RealSense) / `rgb` (USB) | JPEG | `0x02` |
| 左腕深度 | `d405` (RealSense) | Z16（可选 Zstd） | `0x03` |
| 右腕 RGB | `d405` (RealSense) / `rgb` (USB) | JPEG | `0x04` |
| 右腕深度 | `d405` (RealSense) | Z16（可选 Zstd） | `0x05` |
| 头部 D435i RGB | `head_mode: "d435i"` | JPEG | `0x06` |
| 头部 D435i 深度 | `head_mode: "d435i"` | Z16（可选 Zstd） | `0x07` |

核心特性：
- 每路流独立采集、编码、发送线程（头部 RGB/深度、腕部 RGB/深度互不阻塞）。
- Z16 深度流支持可选 Zstd 压缩。
- 内置兼容 PICO XRoboToolkit 的 H.264 推流（TCP `0.0.0.0:13579` 控制 + 反向 TCP H.264 Annex-B 视频流），与 UDP 录制共享头部采集，支持多客户端并发。
- 支持 G1+ 原厂 `video_hub_pc4` 自动启停与退出恢复（基于 Unitree SDK2 `ServiceSwitch`：`auto` / `enabled` / `disabled`）。
- 提供本机 HTTP 相机管理接口（`127.0.0.1:8824`）：状态查询、模式切换、左右腕交换、旋转元数据、健康检查及最新帧快照（`GET /api/camera/preview?camera=head|left|right&kind=rgb|depth`）。
- 附带 `image_client`（UDP 接收验证工具）与 `get_realsense`（RealSense 序列号探测工具）。

## 环境依赖与安装（`x86_64` / `aarch64`）

### 系统依赖（Ubuntu / Debian）
```bash
sudo apt update
sudo apt install -y \
  build-essential cmake pkg-config \
  libzstd-dev libavcodec-dev libavutil-dev libswscale-dev \
  libudev-dev libusb-1.0-0-dev
```

### 随仓库提供的双架构第三方库（`x86_64` 与 `aarch64`）
CMake 会根据 `CMAKE_SYSTEM_PROCESSOR` 自动选择对应架构目录：
- `libs/turbojpeg/lib/<arch>/libturbojpeg.so.0`
- `libs/realsense2/lib/<arch>/librealsense2.so.2.58`
- `libs/unitree_sdk2/lib/<arch>/libunitree_sdk2.a`
- `libs/unitree_sdk2/thirdparty/lib/<arch>/{libddsc.so,libddscxx.so}`

构建产物会自动将对应架构的动态库拷贝至可执行文件同级 `libs/` 目录，并通过 `$ORIGIN/libs` 相对 RPATH 加载。

## 编译、启动、停止与开机自启

### 编译
```bash
# 在仓库根目录执行（同时构建 wbc_pico_teleop_cpp 与 image_server 并生成离线包）
./build.sh --clean

# 可执行文件输出位置：
#   release/wbc_nx/image_server/release/image_server
#   release/wbc_nx/image_server/release/image_client
#   release/wbc_nx/image_server/release/get_realsense
```

### 启动与停止
```bash
# 查看已连接的 RealSense 序列号
./get_realsense

# 使用 configs/camera.config 启动（默认 127.0.0.1:8823 本机单播，开启 PICO 推流）
./image_server

# 常用命令行参数
./image_server --no-pico
./image_server --pico-host 0.0.0.0 --pico-port 13579 --pico-camera-name VR
./image_server --head               # 未配置旋转键时，将 USB 双目头部旋转 180 度
./image_server --realsense          # 兼容参数：使用 D405 腕部相机
```
使用 `Ctrl+C`（`SIGINT`）或 `SIGTERM` 优雅退出，以确保由 `image_server` 接管的 `video_hub_pc4` 能正常恢复。

### systemd 开机自启示例
创建 `/etc/systemd/system/image_server.service`：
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
启用并启动：
```bash
sudo systemctl daemon-reload
sudo systemctl enable --now image_server.service
sudo systemctl status image_server.service
```

## `camera.config` 参数说明

默认模板位置：`services/image_server/configs/camera.config`。

| 参数 | 默认值 | 说明 |
|---|---|---|
| `target` | `"127.0.0.1"` | UDP 目标地址（数采本机用 `"127.0.0.1"`，也可填远端 IP、组播、广播或 `"auto"`） |
| `port` | `8823` | UDP 目标端口 |
| `fps` | `30` | 输出流帧率 |
| `jpeg_quality` | `100` | JPEG 编码质量（`1..100`） |
| `depth_zstd_level` | `1` | 深度 Zstd 压缩等级（`0` 关闭压缩，发送原始 Z16） |
| `depth_output_fps` | `0` | 仅限制深度发送帧率（`0` 表示与 `fps` 一致） |
| `head_mode` | `"stereo"` | `"stereo"`（USB 双目）、`"d435i"`（RealSense D435i）或 `"none"` |
| `wrist_mode` | `"d405"` | `"d405"`（双 RealSense D405）、`"rgb"`（双 USB RGB）或 `"none"` |
| `head_left_rotation` / `head_right_rotation` | `0` | 顺时针绝对旋转角度（`0/90/180/270`） |
| `wrist_left_rotation` / `wrist_right_rotation` | `0` | 顺时针绝对旋转角度（`0/90/180/270`） |
| `rotation_mode` | `"service"` | `"service"` 在服务端作用于 PICO 推流；`"preview"` 仅作元数据 |
| `pico_enabled` | `1` | 是否启用内置 PICO XRoboToolkit 推流（`0` / `1`） |
| `pico_host` | `"0.0.0.0"` | PICO TCP 控制监听地址 |
| `pico_port` | `13579` | PICO TCP 控制监听端口 |
| `pico_camera_name` | `"VR"` | 接受的相机名（同时兼容 `PICO4U`） |
| `api_enabled` | `1` | 是否启用 HTTP 管理接口 |
| `api_host` / `api_port` | `"127.0.0.1"` / `8824` | HTTP 管理接口监听地址与端口 |
| `udev_rules_path` | `"/etc/udev/rules.d/99-usb-cameras.rules"` | USB 相机固定符号链接规则路径（留空禁用写入） |
| `video_hub_control` | `"auto"` | 原厂 `video_hub_pc4` 控制策略：`auto` / `enabled` / `disabled` |
| `network_interface` | `"eth0"` | `ServiceSwitch` RPC 使用的 DDS 网卡名 |

## 硬件组合配置示例

### 1. USB 双目头部 + 双 D405 腕部（默认）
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

### 2. D435i 头部（RGB + 深度）+ 双 D405 腕部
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

### 3. 仅 D435i 头部（无腕部）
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

## 视频流协议与数采接入

- **UDP 视频流（默认 `127.0.0.1:8823`）**：分片 UDP 报文，头信息携带 `image_id`（`0x01..0x07`）、`frame_id` 及编码格式（JPEG、原始 Z16 或 Zstd 压缩 Z16）。可用 `image_client` 验证接收：
  ```bash
  ./image_client --port 8823
  ```
- **数采程序接入（`wbc_pico_teleop_cpp`）**：
  - 保持 `camera.config` 中 `"target": "127.0.0.1"`、`"port": 8823`。
  - `wbc_pico_teleop_cpp` 监听 `0.0.0.0:8823`，自动将双目 `0x01` 拆分为 `color_0`/`color_1`，腕部写入 `color_2`/`color_3` 与 `depth_0`/`depth_1`，D435i 写入 `head_rgb`（`0x06`）与 `head_depth`（`0x07`）。
  - 相机内参与 `depth_scale` 通过 `http://127.0.0.1:8824/api/camera/status` 读取。
- **PICO XRoboToolkit 推流（TCP `13579`）**：
  - 监听 `0.0.0.0:13579`，接收 `OPEN_CAMERA` / `CLOSE_CAMERA`（`camera="VR"` 或 `"PICO4U"`），反向连接头显 TCP 并推送带 `4B BE` 长度前缀的 H.264 Annex-B 视频流。

## 常见故障排查

- **数采收不到图像**：确认 `camera.config` 中 `target` 为 `"127.0.0.1"`、`port` 为 `8823`；先用 `./image_client --port 8823` 验证 UDP 包。
- **D435i / D405 未识别**：执行 `./get_realsense` 检查 USB 3.0 枚举和序列号，确认用户具备 USB 访问权限。
- **G1+ 头部相机被占用**：保持 `"video_hub_control": "auto"` 并确认 `"network_interface"` 指向正确的 DDS 网卡。
- **PICO 无画面**：确认头显可访问机器人 `13579/tcp` 端口，且 `pico_enabled` 为 `1`（未加 `--no-pico`）。
- **缺少动态库**：执行 `ldd ./image_server`，确认 `libs/` 目录位于可执行文件同级或先 `source ./env.sh`。
