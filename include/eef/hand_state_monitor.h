#pragma once
// 末端状态与指令的订阅（用于数据采集）。
//
// 各末端的维度与话题（与旧版一致）：
//   dex3          14（左 7 + 右 7）  rt/dex3/{left,right}/{state,cmd}
//   dex1          2                  G1D / H2D：rt/dex1/{left,right}/{state,cmd}；wbc：状态取 rt/lowstate 电机 31 / 33，
//   dex1_internal 2                  指令取 rt/hand_sdk（电机 0 / 2）。dex1_internal 的 G1D / H2D：状态同上，
//                                    指令取 rt/lowcmd（电机 31 / 33）。数值 q / 5.5
//   brainco       12（左 6 + 右 6）  rt/brainco/{left,right}/{state,cmd}
//   inspire_ftp   12（左 6 + 右 6）  rt/inspire_hand/{state,ctrl}/{l,r}，数值 angle / 1000
//   inspire_dfx   12                 与 inspire_ftp 相同（wbc 场景下的约定）
//   inspire_h1    12                 rt/inspire_h1/{left,right}/{state,cmd}, range [0, 1]
//   none          0

#include <memory>
#include <vector>

#include "common/config.h"

namespace wbc::eef {

class HandStateMonitor {
 public:
  // robot：dex1 / dex1_internal 的指令来源——wbc 为 rt/hand_sdk，g1d / h2d 为 rt/lowcmd。
  explicit HandStateMonitor(EefType eef, RobotType robot = RobotType::Wbc);
  ~HandStateMonitor();
  HandStateMonitor(const HandStateMonitor&) = delete;
  HandStateMonitor& operator=(const HandStateMonitor&) = delete;

  // 该末端在数据集中的 hand_state / hand_cmd 维度。
  static int dimension(EefType eef);

  // 最近一次收到的末端状态；未收到数据时为全 0。
  std::vector<double> state() const;

  // 最近一次收到的末端指令；未收到数据时为全 0。
  std::vector<double> command() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wbc::eef
