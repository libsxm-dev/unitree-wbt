#pragma once
// XRoboToolkit PC 端服务：接收 Pico 头显发来的设备状态数据。
//
// 角色分工：头显是 TCP 客户端，主动连接本程序的 63901 端口；本程序另起一个
// UDP 设备发现线程（29888 端口），向指定网卡所在网段的每个主机地址单播通告本机 IP，
// 头显据此发现并连接本程序。头显的网卡驱动收不到广播，所以不用广播。
// 单播在 start() 后立即开始、循环轮流发送；头显连接成功后停止。
//
// 报文格式（小端）：head(1) cmd(1) length(4) payload(length) timestamp(8) tail(1)
//   头显 → PC：head = 0x3F；PC → 头显：head = 0xCF；tail 固定 0xA5。
//   设备状态数据使用 cmd = 0x6D，payload 为 JSON。

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "vr/vr_state.h"

namespace wbc::vr {

// 协议常量。
constexpr int kTcpPort = 63901;
constexpr int kDiscoveryPort = 29888;
constexpr uint8_t kClientHead = 0x3F;
constexpr uint8_t kServerHead = 0xCF;
constexpr uint8_t kTail = 0xA5;
constexpr uint8_t kCmdConnect = 0x19;
constexpr uint8_t kCmdBattery = 0x1A;
constexpr uint8_t kCmdSensor = 0x1B;
constexpr uint8_t kCmdHeartbeat = 0x23;
constexpr uint8_t kCmdDeviceState = 0x6D;
constexpr uint8_t kCmdVersion = 0x6C;
constexpr uint8_t kCmdTcpIp = 0x7E;

// 判定"VR 已勾选 Send 并正在发送数据"的超时时间：超过该时间未收到 0x6D 即视为断开。
constexpr int64_t kStreamTimeoutNs = 500'000'000;  // 0.5 s

// 按协议格式把一条报文打包成字节流（head + cmd + length + payload + timestamp + tail）。
std::vector<uint8_t> buildPacket(uint8_t head, uint8_t cmd, const std::string& payload);

// 解析一条 0x6D 报文负载（外层 JSON 字符串，value 字段内嵌设备状态 JSON）。
// 成功返回 true 并更新 snapshot 中出现的字段；payload 不是合法 JSON 时返回 false，
// 且不抛异常、不修改 snapshot。
bool parseDeviceStateJson(const std::string& payload, VrSnapshot& snapshot);

class XrServer {
 public:
  // 端口参数仅用于测试；默认使用协议规定的 63901 / 29888。
  // discovery_interface：设备发现单播使用的网卡名；为空时不做设备发现。
  explicit XrServer(int tcp_port = kTcpPort, int discovery_port = kDiscoveryPort,
                    std::string discovery_interface = {});
  ~XrServer();
  XrServer(const XrServer&) = delete;
  XrServer& operator=(const XrServer&) = delete;

  // 启动 TCP 监听与 UDP 广播。端口被占用等原因失败时返回 false。
  bool start();
  void stop();

  // 最近一帧设备状态快照（线程安全）。
  VrSnapshot snapshot() const;

  // 是否有头显通过 TCP 连接。
  bool hasClient() const;

  // 是否正在收到设备状态数据（即头显已勾选 Send）。
  bool isStreaming() const;

  // 当前头显连接的来源 IP；没有头显连接时为空。
  std::string clientIp() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wbc::vr
