#pragma once
// 语音提示（TTS）的异步封装。
//
// AudioClient::TtsMaker 是同步阻塞调用，由本类在独立线程中排队执行，
// 调用方只需 speak() 后立即返回。

#include <memory>
#include <string>

namespace wbc::robot {

class TtsWorker {
 public:
  TtsWorker();
  ~TtsWorker();
  TtsWorker(const TtsWorker&) = delete;
  TtsWorker& operator=(const TtsWorker&) = delete;

  bool start();
  void stop();

  // 播报一段文本。speaker_id 与旧版一致为 1。
  void speak(const std::string& text, int speaker_id = 1);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wbc::robot
