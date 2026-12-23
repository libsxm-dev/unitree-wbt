#pragma once
// unitree 格式数据采集器：按 reference/xr_teleoperate/teleop/utils/episode_writer.py 的
// 磁盘格式写入 episode（data.json + colors/ + depths/ + audios/）。
//
// 目录结构：<dataset_dir>/<task_name>/episode_%04d/
//   data.json ：流式写出的 JSON 文本，依次是 "info"、 "text"、 "data" 三段；
//               "data" 数组的每一项在写盘时追加，episode 保存（补上 "\n]\n}"）之后才是合法 JSON；
//   colors/   ：%06d_color_N.jpg（N = 0..3；帧序号零填充 6 位；JPEG 质量 95、4:2:0）；
//   depths/   、audios/：每条 episode 都会创建，本采集器不写入内容。
//
// 线程结构（主循环线程不会被编码与写盘阻塞）：
//   - 主循环线程：submitFrame() / start() / stop() / pause() / requestResume() /
//     deleteLastEpisode() 与各状态查询只做短暂加锁；start() 的目录、文件操作在状态锁之外
//     进行（磁盘操作由另一把锁串行化）；deleteLastEpisode() 只做一次目录改名；
//   - 采样线程：录制中且未暂停时按固定网格（1e9 / frequency 纳秒）等间隔采样，
//     只有上一采样时刻之后有新提交时才取最近一次提交，推入写盘队列
//     （上限 8 帧，写盘跟不上时丢弃最旧的一帧并记限频 WARN）；
//   - 写盘线程：逐帧把各路彩色图编码为 JPEG 写入 colors/，再把该帧的 JSON 文本追加到
//     data.json；stop() 之后在队列排空后补上 "\n]\n}"、关闭文件，置 episodeSaved()
//     并调用保存回调。单帧失败只记日志、跳过这一帧。
// stop() 立即返回，收尾全部由写盘线程完成；收尾期间 start() / deleteLastEpisode() 立即返回 false；
// 只有析构函数会等待收尾完成（带超时）。
// deleteLastEpisode() 立即返回：目录先改名，再由清理线程在后台删除（可能有上万个文件）。

#include <array>
#include <functional>
#include <memory>
#include <string>

#include <nlohmann/json.hpp>

#include "common/rgb_image.h"

namespace wbc::record {

struct UnitreeRecorderConfig {
  std::string dataset_dir;
  std::string task_name = "default_task";
  std::string task_goal = "default_goal";
  int frequency = 30;  // 采样帧率（Hz）
};

struct UnitreeFrame {
  std::array<wbc::RgbImagePtr, 4> colors;  // color_0..color_3；空指针表示该路本帧缺失
  nlohmann::ordered_json states;
  nlohmann::ordered_json actions;
};

class UnitreeRecorder {
 public:
  // 构造时创建 <dataset_dir>/<task_name>（失败只记 WARN），并扫描其中已有的 episode 编号：
  // 取名字含 "episode_" 且不以 ".zip" 结尾的条目里字典序最大者，解析最后一个 '_' 之后的数字，
  // 下一条 episode 的编号为它加 1（空目录的第一条是 episode_0001）。
  explicit UnitreeRecorder(const UnitreeRecorderConfig& config);
  ~UnitreeRecorder();  // 析构时若仍在录制则保存
  UnitreeRecorder(const UnitreeRecorder&) = delete;
  UnitreeRecorder& operator=(const UnitreeRecorder&) = delete;

  // 开始一条新的 episode：新建 episode 目录（colors/ depths/ audios/）并写 data.json 头。
  // 上一条 episode 仍在收尾（isFinalizing()）时立即返回 false，调用方应稍后重试；
  // 已在录制时返回 true（忽略重复调用）。
  bool start();

  // 结束当前 episode。立即返回：isRecording() 随即变为 false，不再接收新帧。
  // 写盘线程在队列排空后补上 "\n]\n}" 并关闭 data.json，完成时 episodeSaved() 变为 true
  // 并调用一次保存回调。
  void stop();

  // 设置保存回调：每条 episode 收尾完成时由写盘线程调用一次，saved 表示文件是否成功保存。
  // 回调在写盘线程上执行，不要在回调里做耗时操作。
  void setSaveCallback(std::function<void(bool saved)> callback);

  // 暂停 / 请求恢复：暂停期间不采样、不写入帧；恢复请求在下一帧提交时生效，
  // 采样网格从恢复时刻重新开始。
  void pause();
  void requestResume();

  // 删除上一条 episode 的整个目录。录制中、上一条 episode 仍在收尾，或没有可删除的
  // episode 时返回 false；成功后 episode 编号减 1（下一条 episode 沿用该编号）。
  // 立即返回：目录先改名为待清理目录，真正的删除在后台线程进行。
  bool deleteLastEpisode();

  bool isRecording() const;
  bool isPaused() const;
  // 上一条 episode 是否仍在由写盘线程收尾（排空队列、补文件尾、关闭文件）。
  bool isFinalizing() const;
  // 最近一条 episode 是否已成功保存。
  bool episodeSaved() const;
  // 当前（最近一条）episode 的目录；尚未开始或已删除时为空。
  std::string currentEpisodePath() const;
  // 数据集存放目录（<dataset_dir>/<task_name>），构造后不再变化。
  std::string datasetDirectory() const;

  // 提交一帧待记录的数据（主循环每次下发指令后调用）。不做节流、立即返回：只保留最近一次
  // 提交，由采样线程在下一个采样时刻采用。没有新的提交时采样线程不产生帧。
  void submitFrame(const UnitreeFrame& frame);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wbc::record
