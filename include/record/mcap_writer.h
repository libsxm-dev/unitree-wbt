#pragma once
// MCAP 文件写入器（JSON 消息）。
//
// 数据集文件包含两个通道（与旧版完全一致）：
//   /episode/meta      schema "whole_body.meta"   每条 episode 的元信息与结束汇总
//   /whole_body/frame  schema "whole_body.frame"  逐帧数据
// schema 编码为 jsonschema，消息编码为 json。

#include <cstdint>
#include <memory>
#include <string>

namespace wbc::record {

class McapJsonWriter {
 public:
  McapJsonWriter();
  ~McapJsonWriter();
  McapJsonWriter(const McapJsonWriter&) = delete;
  McapJsonWriter& operator=(const McapJsonWriter&) = delete;

  // 创建文件并写入文件头、schema 与 channel。失败时抛出 std::runtime_error。
  void open(const std::string& path);

  bool isOpen() const;

  // 写入一条 /episode/meta 消息。
  void writeMeta(const std::string& json, uint64_t timestamp_ns);

  // 写入一条 /whole_body/frame 消息。
  void writeFrame(const std::string& json, uint64_t timestamp_ns);

  // 写入文件尾并关闭。文件未打开时不做任何事。
  void finish();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wbc::record
