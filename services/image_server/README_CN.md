# Image Server（图像推流与相机管理服务）

相机采集 -> JPEG/Z16/H.264 编码 -> UDP 数采推流 + ZMQ 实时预览（`wbc_web` / WBC-Toolbox）+ PICO XRoboToolkit H.264 推流 + HTTP 相机管理。

- 支持 `x86_64` 与 `aarch64`（Jetson Orin NX）
- 头部与腕部相机独立配置、9 种组合自由切换，与末端执行器类型解耦：
  - 头部：USB 双目（`stereo`）/ RealSense D435i（`d435i`，RGB + 深度）/ 关闭（`none`）
  - 腕部：双 RealSense D405（`d405`，RGB + 深度）/ 双 USB RGB（`rgb`）/ 关闭（`none`）
- 内置 PICO XRoboToolkit 原生兼容推流（TCP `0.0.0.0:13579` 控制 + 反向 TCP H.264 Annex-B 视频流），与 UDP 录制和 ZMQ 预览共享同一路头部采集，支持多客户端并发连接
- 支持在线热切换模式、四路独立预览旋转（`0/90/180/270`）、左右腕交换、状态持久化、USB 相机 UDEV 固定软链接、G1+ `video_hub_pc4` 服务协调与有效帧健康检查

## 1. 编译

推荐在仓库根目录通过 `./build.sh` 一键编译打包，也可单独通过 CMake 构建：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target image_server image_client get_realsense -j$(nproc)
```

系统依赖：`libzmq3-dev`、`libzstd-dev`、`libavcodec-dev`、`libavutil-dev`、`libswscale-dev`，以及运行库 `libudev1`、`libusb-1.0-0`。随仓库提供的 `libturbojpeg.so.0` 与 `librealsense2.so.2.58` 自动拷贝至可执行文件同级 `libs/` 并通过 `$ORIGIN/libs` 相对 RPATH 加载。

## 2. 配置

运行时可修改配置位于 `<安装根目录>/configs/camera.config`（可用 `WBC_CAMERA_CONFIG` 覆盖），首次启动时从只读模板 `configs.default/camera.config` 自动初始化。通过 HTTP 接口修改的模式、序列号和旋转持久化至 `$WBC_CAMERA_STATE`（默认 `~/.wbc_toolbox/camera_server.json`），优先级高于 `camera.config`。

核心配置项：

| 键 | 说明 | 默认值 |
| --- | --- | --- |
| `target` / `port` | UDP 推流目标（IP、IP:端口、`auto` 或数组）与端口 | `127.0.0.1` / `8823` |
| `head_mode` / `wrist_mode` | 头部（`stereo` / `d435i` / `none`）与腕部（`d405` / `rgb` / `none`）模式 | `stereo` / `d405` |
| `head_camera_type` / `head_camera` | `usb`（如 `/dev/cam_head`）或 `realsense`（D435i 序列号） | `usb` / `/dev/cam_head` |
| `left_camera_type` / `left_camera`、`right_*` | 左右腕相机类型（`usb` 或 `realsense`）与节点/序列号 | `realsense` / 序列号 |
| `*_rotation` / `rotation_mode` | 四路预览顺时针旋转角（`0/90/180/270`）与旋转模式（`service` / `preview`） | `0` / `service` |
| `preview_*_port` | ZMQ 预览端口（`5555` 合成、`5556` 双目头部、`5562` D435i 头部、`5557/5558` 左右腕、`5559..5561` 深度） | 见 `camera.config` |
| `pico_enabled` / `pico_host` / `pico_port` / `pico_camera_name` | PICO XRoboToolkit TCP 控制与 H.264 推流配置 | `1` / `0.0.0.0` / `13579` / `VR` |
| `api_enabled` / `api_host` / `api_port` | 本机相机管理 HTTP 接口 | `1` / `127.0.0.1` / `8824` |
| `health_window_ms` / `health_min_fps` / `freeze_timeout_ms` | 有效帧窗口、最低有效帧率与冻结帧判定阈值 | `3000` / `5` / `5000` |
| `udev_rules_path` | USB 腕部相机 UDEV 规则路径（空字符串关闭写入） | `/etc/udev/rules.d/99-usb-cameras.rules` |
| `network_interface` / `video_hub_control` | SDK2 通信网卡（G1 常用 `eth0`，G1+ 常用 `eth10`）与 `video_hub_pc4` 控制模式 | `eth0` / `auto` |

命令行参数：

```text
image_server [--head] [--realsense] [--realsense-config PATH]
             [--no-pico] [--pico-host HOST] [--pico-port N] [--pico-camera-name NAME]
```

## 3. 输出通道

- **UDP 数采流（端口 `8823`）**：`0x01` 双目头部 JPEG、`0x02/0x03` 左腕 RGB/深度、`0x04/0x05` 右腕 RGB/深度、`0x06/0x07` D435i 头部 RGB/深度（深度支持原始 Z16 或 Zstd 无损压缩）。
- **ZMQ 预览流（`5555..5562`）**：预览旋转仅作用于 ZMQ 与 PICO 画面，不影响 UDP 原始录制数据。
- **PICO H.264 推流（TCP `13579`）**：接收 XRoboToolkit `OPEN_CAMERA` / `CLOSE_CAMERA`（支持 `VR` / `PICO4U`），主动反向 TCP 推送 `4B BE` 长度前缀 H.264 Annex-B 视频流。

## 4. HTTP 相机管理接口（默认 `http://127.0.0.1:8824`）

| 方法与路径 | 说明 |
| --- | --- |
| `GET /api/camera/status` | 当前相机组合、序列号、在线设备、各流统计、RealSense 内参及健康状态 |
| `GET /api/camera/health` | 有效帧健康检查（非黑帧/非占位图/非冻结且达到 `health_min_fps` 返回 `200`，否则 `503`） |
| `GET /api/camera/modes` | 支持的头部与腕部相机模式 |
| `POST /api/camera/mode` | 在线切换 `head_type` / `wrist_type` 及序列号，失败自动回滚 |
| `POST /api/camera/swap` | 交换左右腕相机源映射（保持旋转角不变） |
| `GET /api/camera/rotation` | 查询四路旋转角度与 `rotation_mode` |
| `POST /api/camera/rotation` | 在线更新 `head_left`、`head_right`、`wrist_left`、`wrist_right`（`0/90/180/270`） |
| `POST /api/camera/rotation_mode` | 设置 `{"mode": "service" \| "preview"}` |
| `GET /api/camera/preview?camera=head\|left\|right&kind=rgb\|depth` | 获取最近一帧 JPEG 预览 |
| `GET /api/camera/depth.meta?camera=head\|left\|right` | 获取最近一帧原始深度元数据 |
