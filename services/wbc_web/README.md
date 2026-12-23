# wbc_web

全身遥操作与数据采集系统的 Web 控制台服务：提供同端口 HTTPS/HTTP 控制台界面（默认端口 `12369`）、多路实时相机预览、`/api/wbc/*` 遥操与录制控制代理、`/api/camera/*` 相机管理代理，以及主程序与 `image_server` 的进程启停管理。

## 编译

推荐在工程根目录执行 `./build.sh` 一键构建，或单独编译 `wbc_web` 目标：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target wbc_web -j$(nproc)
```

依赖系统 OpenCV、OpenSSL >= 1.1.1（兼容 1.1.1 与 3.x）、`libzmq`，以及工程 `libs/` 内置的 `cpp-httplib`（v0.32.0）和 `nlohmann/json`。

## 启动

```bash
./build/services/wbc_web/wbc_web \
  [--pico_dir DIR] [--image_server_dir DIR] \
  [--image_server_api HOST[:PORT]] [--network_interface IFACE] [--name MODE]
```

- 默认监听 `0.0.0.0:12369`（启动时自动在内存中生成自签名证书，同时兼容 HTTPS 与 HTTP 访问）。
- 默认从 `127.0.0.1` 订阅 ZMQ 预览并连接 `127.0.0.1:8085` 主程序 API；可通过环境变量 `WBC_WEB_STREAM_HOST` 与 `WBC_WEB_API_HOST` 覆盖。
- 相机管理接口默认转发至 `127.0.0.1:8824`，可通过 `--image_server_api` 或 `WBC_WEB_IMAGE_SERVER_API` 覆盖。
- 从页面启动服务时自动探测当前部署目录树（如 `~/wbc_nx/release/wbc_pico_teleop_cpp` 与 `~/wbc_nx/image_server/release/image_server`），也支持通过 `--pico_dir` / `--image_server_dir` 或环境变量 `WBC_WEB_PICO_DIR` / `WBC_WEB_IMAGE_SERVER_DIR` 指定。

## 功能概览

- **9 种相机组合自适应**：轮询 `/api/camera/status`，自动适配头部 `stereo`（端口 `5556` 左右拆分）/ `d435i`（端口 `5562` 单幅）/ `none` 与腕部 `d405` / `rgb`（端口 `5557/5558`）/ `none` 及可选深度预览（`5559..5561`），切换模式时自动清理旧画面。
- **在线相机配置**：支持在控制台直接切换头部/腕部相机模式、绑定序列号、左右腕交换及四路独立画面旋转（`0/90/180/270`）。
- **遥操与数采控制**：支持末端类型选择（`none` / `dex1` / `dex1_internal` / `dex3` / `brainco` / `inspire_ftp` / `inspire_dfx` / `inspire_h1`）、505 遥操模式选择、FSM 状态切换、姿态暂停/恢复、录制启停以及磁盘/带宽/电量状态监控。
