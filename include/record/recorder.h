#pragma once
// 数据采集器：把遥操作过程中的图像、机器人状态与控制指令写入 MCAP 数据集。
//
// 目录结构：<dataset_dir>/<task_name>/<YYYY_MM_DD>/episode_XXXX.mcap
//
// 每帧消息（/whole_body/frame）：
//   idx, sample_time_ns, colors, depths, states, actions, tactiles, audios, sim_state
//   - colors  ：color_0 头左目、color_1 头右目、color_2 左腕、color_3 右腕；
//   - depths  ：depth_0 左腕深度、depth_1 右腕深度（没有深度流时为空对象）；
//               深度按 image_server 发来的格式自动选择流程：zstd 帧原样保存，
//               未压缩的 Z16 编码为 16 位 PNG（见 record/depth_format.h）；
//   - states  ：robot_q_current（36 维）、hand_state；
//   - actions ：name（该帧下发时的控制模式名）、frame、hand_cmd。
// 图像服务未启动或某一路缺失时，对应图像用黑屏（黑图 / 全 0 深度占位帧）替代。

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "common/config.h"
#include "eef/hand_state_monitor.h"
#include "record/image_stream.h"
#include "robot/robot_state.h"

namespace wbc::record {

struct RecorderConfig {
  std::string dataset_dir;
  std::string task_name;
  std::string task_goal;
  EefType eef = EefType::None;
  int frequency = 30;  // 采集帧率（Hz）
  // 图像拉流监听的 UDP 端口（绑定 0.0.0.0）。默认 8823，即 image_server 的推流端口；
  // 单元测试改用各自的端口，避免与真实 image_server 的广播帧混在一起。
  int image_port = ImageStreamReceiver::kDefaultPort;
};

class Recorder {
 public:
  // robot_state / hand_state 为外部持有的状态订阅对象，本类只引用、不拥有。
  Recorder(const RecorderConfig& config, const robot::RobotStateMonitor& robot_state,
           const eef::HandStateMonitor& hand_state);
  ~Recorder();
  Recorder(const Recorder&) = delete;
  Recorder& operator=(const Recorder&) = delete;

  // 开始一条新的 episode。失败返回 false。
  // 不阻塞调用方：上一条 episode 仍在收尾（stop() 之后写盘线程还在写盘）时立即返回 false，
  // 调用方应等 isFinalizing() 变为 false 后再重试（主循环线程不能被写盘收尾阻塞）。
  bool start();

  // 结束当前 episode。立即返回：isRecording() 随即变为 false，不再接收新帧，
  // 505 指令得以继续下发。写盘线程在队列排空后写汇总、关闭文件，完成时
  // episodeSaved() 变为 true 并调用保存回调（见 setSaveCallback）。
  void stop();

  // 设置保存回调：每条 episode 收尾完成时由写盘线程调用一次，saved 表示文件是否
  // 成功保存。回调在写盘线程上执行，不要在回调里做耗时操作。
  void setSaveCallback(std::function<void(bool saved)> callback);

  // 暂停 / 请求恢复：暂停期间采样线程停止采样，不写入帧；恢复请求在下一帧提交时生效，
  // 采样网格从恢复时刻重新开始。
  void pause();
  void requestResume();

  // 删除上一条已保存的 episode。录制中、没有可删除的 episode，或上一条 episode
  // 仍在收尾（isFinalizing() 为 true）时返回 false；同样不阻塞调用方。
  bool deleteLastEpisode();

  bool isRecording() const;
  bool isPaused() const;
  // 上一条 episode 是否仍在由写盘线程收尾（排空队列、写汇总、关闭文件）。
  // 收尾期间 start() / deleteLastEpisode() 会立即返回 false。
  bool isFinalizing() const;
  // 最近一条 episode 是否已成功保存（stop() 之后由写盘线程在收尾完成时置位）。
  bool episodeSaved() const;
  std::string currentEpisodePath() const;
  // 数据集存放目录（<dataset_dir>/<task_name>/<YYYY_MM_DD>），构造后不再变化。
  std::string datasetDirectory() const;

  // 取某一路最近一帧完整图像的只读快照（只复制指针，不拷贝图像数据）。
  // 语义同 ImageStreamReceiver::latestShared()：流不存在或超时未更新时返回 false。
  // 头部双目（HeadStereo）在设置了 setHeadImageSource() 时取自该来源。
  bool latestImage(ImageId id, std::shared_ptr<const ImageFrame>& frame) const;

  // 头部双目改由外部来源提供（例如 head_cam_source = internal 时 H2D 方法的双目）：
  // source 返回最近一帧 1280×480 的头部双目 JPEG（左右并排，与 image_server 的头部双目帧同格式），
  // 没有可用帧时返回 false。设置后录制与 latestImage(HeadStereo) 都取自它，不再取
  // image_server 的头部双目；腕部图像与深度仍然取自 image_server。
  // source 在采样线程 / 调用线程上执行，只应复制指针。传空表示恢复为 image_server。
  // 应在开始录制之前调用；录制过程中更换来源时，正在排队的帧仍使用旧来源的图像。
  void setHeadImageSource(std::function<bool(std::shared_ptr<const ImageFrame>&)> source);

  // 提交一帧待记录的控制指令（主循环每次下发指令后调用）。
  //   name         ：该帧下发时使用的控制模式名（actions.name）；
  //   action_frame ：actions.frame 的内容。
  // 不做节流、立即返回：只保存最近一次提交，最近一次提交会被下一个采样时刻采用。
  // 采样由独立的采样线程按固定网格（1 / frequency）等间隔进行，sample_time_ns 取名义
  // 网格时刻，因此相邻帧的间隔都是周期的整数倍（至少一个周期）：
  //   - 没有新的提交时不产生帧，间隔是多个周期；
  //   - 采样线程落后超过一个周期（被抢占、进程被挂起等）时，网格沿原网格跳过整数个周期，
  //     不重新锚定到系统时钟，并记一条限频 WARN 日志；名义时刻因此会比系统时钟落后这段时间；
  //   - 写盘队列满而丢帧时，文件里相邻两帧也相差多个周期。
  // 暂停后恢复、或开始新 episode 时，网格从该时刻重新开始。
  void submitFrame(const std::string& name, const std::vector<double>& action_frame);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wbc::record
