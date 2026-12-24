// 职责：读取并校验 configs/robot.config（wbc 模式的机器人型号配置）。
//
// 解析是严格的：任何看不懂的行、未知键、重复键、缺失或重复的运控编号都报错并带行号，
// 不做"尽力而为"的猜测——运控编号配错会让程序把机器人切到意料之外的状态。

#include "common/robot_config.h"

#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "common/config.h"

namespace wbc {
namespace {

constexpr const char* kKeyRobotModel = "robot_model";
constexpr const char* kKeyWalkRun = "walk_run_fsm_id";
constexpr const char* kKeyTeleop = "teleop_fsm_id";
constexpr const char* kKeyHeadCamSource = "head_cam_source";
constexpr const char* kKeyTeleopVersion = "teleop_version";

// 型号名的合法字符：字母、数字、点、连字符、下划线。
constexpr const char* kModelChars =
    "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789._-";
constexpr size_t kMaxModelLength = 64;

std::string trim(const std::string& text) {
  constexpr const char* kSpace = " \t\r\n";
  const size_t begin = text.find_first_not_of(kSpace);
  if (begin == std::string::npos) {
    return {};
  }
  const size_t end = text.find_last_not_of(kSpace);
  return text.substr(begin, end - begin + 1);
}

// 解析编号：只接受纯数字（允许前导零），取值不能超过 int 的最大值。
// 失败时 *overflow 为 true 表示"全是数字但超出范围"，否则表示不是非负整数。
bool parseId(const std::string& text, int& out, bool* overflow) {
  *overflow = false;
  if (text.empty() || text.find_first_not_of("0123456789") != std::string::npos) {
    return false;
  }
  long long value = 0;
  for (const char digit : text) {
    value = value * 10 + (digit - '0');
    if (value > std::numeric_limits<int>::max()) {
      *overflow = true;  // 提前退出：value 不会溢出
      return false;
    }
  }
  out = static_cast<int>(value);
  return true;
}

bool isValidModelName(const std::string& name) {
  return !name.empty() && name.size() <= kMaxModelLength &&
         name.find_first_not_of(kModelChars) == std::string::npos;
}

// 配置文件里的一个 [型号] 段落。
struct Section {
  std::string name;
  int line = 0;
  bool has_walk_run = false;
  bool has_teleop = false;
  bool has_head_cam_source = false;
  bool has_teleop_version = false;
  int walk_run = 0;
  int teleop = 0;
  HeadCamSource head_cam_source = HeadCamSource::Usb;
  TeleopVersion teleop_version = TeleopVersion::New;
};

[[noreturn]] void failAt(const std::string& path, int line, const std::string& message) {
  throw std::runtime_error(path + " 第 " + std::to_string(line) + " 行：" + message);
}

[[noreturn]] void failFile(const std::string& path, const std::string& message) {
  throw std::runtime_error(path + "：" + message);
}

// 用顿号连接段落名，用于报错信息。
std::string joinNames(const std::vector<Section>& sections) {
  std::string text;
  for (const Section& section : sections) {
    if (!text.empty()) {
      text += "、";
    }
    text += section.name;
  }
  return text;
}

}  // namespace

const char* toString(HeadCamSource source) {
  return source == HeadCamSource::Internal ? "internal" : "usb";
}

bool parseHeadCamSource(const std::string& text, HeadCamSource& source) {
  if (text == "usb") {
    source = HeadCamSource::Usb;
    return true;
  }
  if (text == "internal") {
    source = HeadCamSource::Internal;
    return true;
  }
  return false;
}

const char* toString(TeleopVersion version) {
  return version == TeleopVersion::Old ? "old" : "new";
}

bool parseTeleopVersion(const std::string& text, TeleopVersion& version) {
  if (text == "new") {
    version = TeleopVersion::New;
    return true;
  }
  if (text == "old") {
    version = TeleopVersion::Old;
    return true;
  }
  return false;
}

std::string robotConfigPath() {
  return (std::filesystem::path(projectRootDir()) / "configs" / "robot.config").string();
}

RobotConfig loadRobotConfig(const std::string& path) {
  std::ifstream input(path, std::ios::binary);
  if (!input.is_open()) {
    throw std::runtime_error("无法打开机器人配置文件 " + path);
  }

  std::vector<Section> sections;
  bool has_selector = false;
  std::string selector;
  int selector_line = 0;

  std::string raw;
  int line_no = 0;
  while (std::getline(input, raw)) {
    ++line_no;
    if (line_no == 1 && raw.compare(0, 3, "\xEF\xBB\xBF") == 0) {
      raw.erase(0, 3);  // UTF-8 BOM（Windows 编辑器保存的文件）
    }
    // '#' 之后是注释（编号里不会有 '#'）。
    const size_t hash = raw.find('#');
    if (hash != std::string::npos) {
      raw.erase(hash);
    }
    const std::string line = trim(raw);
    if (line.empty()) {
      continue;
    }

    if (line.front() == '[') {
      if (line.back() != ']') {
        failAt(path, line_no, "段落名缺少右方括号：" + line);
      }
      Section section;
      section.name = trim(line.substr(1, line.size() - 2));
      section.line = line_no;
      if (!isValidModelName(section.name)) {
        failAt(path, line_no,
               "型号名 \"" + section.name + "\" 非法（只能包含字母、数字、点、连字符、下划线，"
               "最长 " + std::to_string(kMaxModelLength) + " 个字符）");
      }
      for (const Section& existing : sections) {
        if (existing.name == section.name) {
          failAt(path, line_no,
                 "型号段落 [" + section.name + "] 重复（第一次出现在第 " +
                     std::to_string(existing.line) + " 行）");
        }
      }
      sections.push_back(std::move(section));
      continue;
    }

    const size_t equals = line.find('=');
    if (equals == std::string::npos) {
      failAt(path, line_no,
             "无法识别的内容 \"" + line +
                 "\"（应为 [型号]、robot_model = 型号 或 配置项 = 取值）");
    }
    const std::string key = trim(line.substr(0, equals));
    const std::string value = trim(line.substr(equals + 1));

    if (key == kKeyRobotModel) {
      if (!sections.empty()) {
        failAt(path, line_no, "robot_model 必须写在所有 [型号] 段落之前");
      }
      if (has_selector) {
        failAt(path, line_no,
               "robot_model 重复（第一次出现在第 " + std::to_string(selector_line) + " 行）");
      }
      if (!isValidModelName(value)) {
        failAt(path, line_no, "robot_model 的取值 \"" + value + "\" 不是合法的型号名");
      }
      has_selector = true;
      selector = value;
      selector_line = line_no;
      continue;
    }

    if (sections.empty()) {
      failAt(path, line_no, "配置项 " + key + " 必须写在某个 [型号] 段落内");
    }
    Section& section = sections.back();

    if (key == kKeyHeadCamSource) {
      if (section.has_head_cam_source) {
        failAt(path, line_no, "[" + section.name + "] 段落里 " + key + " 重复");
      }
      if (!parseHeadCamSource(value, section.head_cam_source)) {
        failAt(path, line_no,
               key + " 的取值 \"" + value + "\" 非法（可选 usb | internal）");
      }
      section.has_head_cam_source = true;
      continue;
    }

    if (key == kKeyTeleopVersion) {
      if (section.has_teleop_version) {
        failAt(path, line_no, "[" + section.name + "] 段落里 " + key + " 重复");
      }
      if (!parseTeleopVersion(value, section.teleop_version)) {
        failAt(path, line_no, key + " 的取值 \"" + value + "\" 非法（可选 new | old）");
      }
      section.has_teleop_version = true;
      continue;
    }

    // 先看配置项名再解析取值：写错的配置项名（哪怕取值不是数字）报"未知的配置项"，不误导用户去改取值。
    if (key != kKeyWalkRun && key != kKeyTeleop) {
      failAt(path, line_no,
             "未知的配置项 \"" + key + "\"（可用：" + kKeyWalkRun + "、" + kKeyTeleop + "、" +
                 kKeyHeadCamSource + "、" + kKeyTeleopVersion + "）");
    }
    int id = 0;
    bool overflow = false;
    if (!parseId(value, id, &overflow)) {
      failAt(path, line_no,
             key + " 的取值 \"" + value + "\" " +
                 (overflow ? "超出范围（最大 " + std::to_string(std::numeric_limits<int>::max()) + "）"
                           : "不是非负整数"));
    }
    if (key == kKeyWalkRun) {
      if (section.has_walk_run) {
        failAt(path, line_no, "[" + section.name + "] 段落里 " + key + " 重复");
      }
      section.has_walk_run = true;
      section.walk_run = id;
    } else if (key == kKeyTeleop) {
      if (section.has_teleop) {
        failAt(path, line_no, "[" + section.name + "] 段落里 " + key + " 重复");
      }
      section.has_teleop = true;
      section.teleop = id;
    }
  }
  if (input.bad()) {
    throw std::runtime_error("读取机器人配置文件 " + path + " 失败");
  }

  if (sections.empty()) {
    failFile(path, "没有任何机器人型号段落（应形如 [unitree_g1]）");
  }

  const Section* chosen = nullptr;
  if (has_selector) {
    for (const Section& section : sections) {
      if (section.name == selector) {
        chosen = &section;
        break;
      }
    }
    if (chosen == nullptr) {
      failAt(path, selector_line,
             "robot_model = " + selector + " 在文件里没有对应的 [型号] 段落（现有：" +
                 joinNames(sections) + "）");
    }
  } else if (sections.size() == 1) {
    chosen = &sections.front();
  } else {
    failFile(path,
             "有多个机器人型号段落（" + joinNames(sections) +
                 "），请在段落之前用 robot_model = 型号 指定当前机器人");
  }

  std::string missing;
  const auto require = [&missing](bool present, const char* key) {
    if (!present) {
      if (!missing.empty()) {
        missing += "、";
      }
      missing += key;
    }
  };
  require(chosen->has_walk_run, kKeyWalkRun);
  require(chosen->has_teleop, kKeyTeleop);
  if (!missing.empty()) {
    failAt(path, chosen->line, "[" + chosen->name + "] 段落缺少：" + missing);
  }

  if (chosen->walk_run == chosen->teleop) {
    failAt(path, chosen->line,
           "[" + chosen->name + "] 段落里的两个运控编号必须互不相同（走跑 " +
               std::to_string(chosen->walk_run) + "，遥操 " + std::to_string(chosen->teleop) + "）");
  }

  // 706 是"蹲起切换"请求（每次请求切换一次），不是一种稳定的运控状态：程序对它有专门的
  // "每次都要下发"处理，不能把它当作走跑 / 遥操。
  if (chosen->walk_run == kFsmSquatToggle || chosen->teleop == kFsmSquatToggle) {
    failAt(path, chosen->line,
           "[" + chosen->name + "] 段落里的运控编号不能是 " + std::to_string(kFsmSquatToggle) +
               "：它是蹲起切换请求，不是一种稳定的运控状态");
  }

  RobotConfig config;
  config.model = chosen->name;
  config.walk_run = chosen->walk_run;
  config.teleop = chosen->teleop;
  config.head_cam_source = chosen->head_cam_source;
  config.teleop_version = chosen->teleop_version;
  return config;
}

}  // namespace wbc
