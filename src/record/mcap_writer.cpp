// 职责：基于 mcap 官方 C++ 库的 JSON 消息写入器。
//
// 文件布局与旧版 record.cpp 完全一致：profile 为空串，两个 schema
// （whole_body.meta / whole_body.frame，jsonschema）与两个 channel
// （/episode/meta / /whole_body/frame，json）。与旧版不同的是这里用官方库写入，
// 文件带 chunk、summary 与 footer，标准 mcap 读取器都能读。

#include "record/mcap_writer.h"

#include <cstddef>
#include <cstdint>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include <mcap/writer.hpp>
#include <nlohmann/json.hpp>

namespace wbc::record {
namespace {

using json = nlohmann::json;

constexpr const char* kSchemaEncoding = "jsonschema";
constexpr const char* kMessageEncoding = "json";
constexpr const char* kMetaSchemaName = "whole_body.meta";
constexpr const char* kFrameSchemaName = "whole_body.frame";
constexpr const char* kMetaTopic = "/episode/meta";
constexpr const char* kFrameTopic = "/whole_body/frame";

// 旧版约定的 schema / channel 编号。
constexpr mcap::SchemaId kMetaSchemaId = 1;
constexpr mcap::SchemaId kFrameSchemaId = 2;
constexpr mcap::ChannelId kMetaChannelId = 1;
constexpr mcap::ChannelId kFrameChannelId = 2;

json metaSchema() {
  return {
      {"type", "object"},
      {"properties", {{"info", {{"type", "object"}}}, {"text", {{"type", "object"}}}}},
      {"required", {"info", "text"}},
  };
}

json frameSchema() {
  return {
      {"type", "object"},
      {"properties",
       {
           {"idx", {{"type", "integer"}}},
           {"sample_time_ns", {{"type", "integer"}}},
           {"colors", {{"type", "object"}}},
           {"depths", {{"type", "object"}}},
           {"states", {{"type", "object"}}},
           {"actions", {{"type", "object"}}},
           {"tactiles", {{"type", {"object", "null"}}}},
           {"audios", {{"type", {"object", "null"}}}},
           {"sim_state", json::object()},
       }},
      {"required", {"idx", "sample_time_ns", "colors", "states", "actions"}},
  };
}

// 记录写入失败的输出端。McapWriter 的写入接口不返回状态，这里把 ofstream
// 的错误保存下来，由调用方在写消息与 finish() 时检查并转成异常。
class FileOutput final : public mcap::IWritable {
 public:
  void open(const std::string& path) {
    stream_.open(path, std::ios::binary | std::ios::trunc);
    if (!stream_) {
      throw std::runtime_error("无法创建 MCAP 文件: " + path);
    }
  }

  bool failed() const { return failed_; }

 protected:
  void handleWrite(const std::byte* data, uint64_t size) override {
    stream_.write(reinterpret_cast<const char*>(data), static_cast<std::streamsize>(size));
    size_ += size;
    if (!stream_) {
      failed_ = true;
    }
  }

  void end() override {
    stream_.flush();
    stream_.close();
    if (stream_.fail()) {
      failed_ = true;
    }
  }

  void flush() override {
    stream_.flush();
    if (!stream_) {
      failed_ = true;
    }
  }

  uint64_t size() const override { return size_; }

 private:
  std::ofstream stream_;
  uint64_t size_ = 0;
  bool failed_ = false;
};

}  // namespace

struct McapJsonWriter::Impl {
  // 每次 open 都新建：库按添加顺序从 1 开始编号，新建才能保证 id 固定为 1、2。
  std::unique_ptr<mcap::McapWriter> writer;
  FileOutput output;
  bool opened = false;
  uint32_t meta_sequence = 0;
  uint32_t frame_sequence = 0;

  void writeMessage(mcap::ChannelId channel_id, uint32_t sequence, const std::string& payload,
                    uint64_t timestamp_ns) {
    if (!opened) {
      throw std::runtime_error("MCAP 写入器尚未打开");
    }
    mcap::Message message;
    message.channelId = channel_id;
    message.sequence = sequence;
    message.logTime = timestamp_ns;
    message.publishTime = timestamp_ns;
    message.data = reinterpret_cast<const std::byte*>(payload.data());
    message.dataSize = payload.size();
    const mcap::Status status = writer->write(message);
    if (!status.ok()) {
      throw std::runtime_error("写入 MCAP 消息失败: " + status.message);
    }
    if (output.failed()) {
      throw std::runtime_error("写入 MCAP 文件失败（磁盘已满或不可写）");
    }
  }
};

McapJsonWriter::McapJsonWriter() : impl_(std::make_unique<Impl>()) {}

McapJsonWriter::~McapJsonWriter() {
  // 未 finish() 就析构：只丢弃未落盘的数据，不补写文件尾。
  if (impl_->opened) {
    impl_->writer->terminate();
    impl_->writer.reset();
    impl_->opened = false;
  }
}

void McapJsonWriter::open(const std::string& path) {
  if (impl_->opened) {
    throw std::runtime_error("MCAP 写入器已打开");
  }
  impl_->output.open(path);

  auto writer = std::make_unique<mcap::McapWriter>();
  mcap::McapWriterOptions options("");
  // 第三方依赖里没有 lz4 / zstd，chunk 不压缩。
  options.compression = mcap::Compression::None;
  writer->open(impl_->output, options);

  mcap::Schema meta_schema(kMetaSchemaName, kSchemaEncoding, metaSchema().dump());
  writer->addSchema(meta_schema);
  mcap::Channel meta_channel(kMetaTopic, kMessageEncoding, meta_schema.id);
  writer->addChannel(meta_channel);

  mcap::Schema frame_schema(kFrameSchemaName, kSchemaEncoding, frameSchema().dump());
  writer->addSchema(frame_schema);
  mcap::Channel frame_channel(kFrameTopic, kMessageEncoding, frame_schema.id);
  writer->addChannel(frame_channel);

  if (meta_schema.id != kMetaSchemaId || frame_schema.id != kFrameSchemaId ||
      meta_channel.id != kMetaChannelId || frame_channel.id != kFrameChannelId) {
    writer->terminate();
    throw std::runtime_error("MCAP schema / channel 编号与约定不符");
  }
  if (impl_->output.failed()) {
    writer->terminate();
    throw std::runtime_error("写入 MCAP 文件头失败: " + path);
  }

  impl_->writer = std::move(writer);
  impl_->opened = true;
  impl_->meta_sequence = 0;
  impl_->frame_sequence = 0;
}

bool McapJsonWriter::isOpen() const { return impl_->opened; }

void McapJsonWriter::writeMeta(const std::string& json_text, uint64_t timestamp_ns) {
  impl_->writeMessage(kMetaChannelId, impl_->meta_sequence++, json_text, timestamp_ns);
}

void McapJsonWriter::writeFrame(const std::string& json_text, uint64_t timestamp_ns) {
  impl_->writeMessage(kFrameChannelId, impl_->frame_sequence++, json_text, timestamp_ns);
}

void McapJsonWriter::finish() {
  if (!impl_->opened) {
    return;
  }
  impl_->writer->close();  // 写 summary 与 footer 并关闭文件
  impl_->writer.reset();
  impl_->opened = false;
  impl_->meta_sequence = 0;
  impl_->frame_sequence = 0;
  if (impl_->output.failed()) {
    throw std::runtime_error("关闭 MCAP 文件失败（磁盘已满或不可写）");
  }
}

}  // namespace wbc::record
