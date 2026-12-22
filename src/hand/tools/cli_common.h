// =============================================================================
//  cli_common.h  ——  所有测试脚本共用的命令行解析与打印工具
//
//  把「--channel / --base / --confirm / --dry-run」这套约定收在一处，
//  免得 7 个测试程序各写一份还写得不一致。
//
//  ★ 统一语义（与旧 test_positionctrl 完全一致）：
//      - 不加 --confirm 只打印计划，绝不发帧
//      - 加了 --dry-run 连总线都不打开
// =============================================================================
#pragma once

#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>

#include "time_util.h"

namespace hands {
namespace cli {

/// 所有测试程序共用的基础选项。
struct CommonOptions {
  std::string channel  = "can0";
  int         base_id  = 11;
  bool        confirm  = false;   ///< 真正驱动电机
  bool        dry_run  = false;   ///< 连总线都不打开
  bool        help     = false;
  int         group    = 1;       ///< 固件 profile group，只用于选 PID 预设
  double      speed_rpm = 8.0;    ///< 位置模式名义速度
  bool        zeroed   = false;   ///< 固件已标过零（下限变 0）
};

inline constexpr int kBaseIdMin = 11;
inline constexpr int kBaseIdMax = 120;

/// 打印一条分隔线。
inline void rule(char ch = '-', int width = 78) {
  std::string line(static_cast<size_t>(width), ch);
  std::printf("%s\n", line.c_str());
}

/// 章节标题。
inline void section(const char* title) {
  std::printf("\n");
  rule('=');
  std::printf("%s\n", title);
  rule('=');
}

inline void note(const char* fmt, ...)
#if defined(__GNUC__)
    __attribute__((format(printf, 1, 2)))
#endif
    ;

inline void note(const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  std::printf("  ");
  std::vprintf(fmt, ap);
  std::printf("\n");
  va_end(ap);
}

/// 解析 double，失败时打印原因并抛 std::invalid_argument。
inline double parseDouble(const char* text, const char* name) {
  char*        end   = nullptr;
  const double value = std::strtod(text, &end);
  if (end == text || *end != '\0') {
    throw std::invalid_argument(std::string(name) + " 需要是数字，收到 '" + text + "'");
  }
  return value;
}

inline long parseLong(const char* text, const char* name) {
  char*      end   = nullptr;
  const long value = std::strtol(text, &end, 10);
  if (end == text || *end != '\0') {
    throw std::invalid_argument(std::string(name) + " 需要是整数，收到 '" + text + "'");
  }
  return value;
}

/// 处理所有测试程序都认的公共选项。返回 true 表示这条已被消费。
/// 需要在各测试程序自己的 else-if 链**最前面**调用。
inline bool handleCommon(const std::string& arg, int argc, char** argv, int* i,
                         CommonOptions* opt) {
  auto needValue = [&](const char* name) -> const char* {
    if (*i + 1 >= argc) {
      throw std::invalid_argument(std::string(name) + " 需要一个值");
    }
    return argv[++(*i)];
  };

  if (arg == "-h" || arg == "--help") {
    opt->help = true;
    return true;
  }
  if (arg == "--channel") {
    opt->channel = needValue("--channel");
    return true;
  }
  if (arg == "--base") {
    const long v = parseLong(needValue("--base"), "--base");
    if (v < kBaseIdMin || v > kBaseIdMax) {
      throw std::invalid_argument("--base 必须在 " + std::to_string(kBaseIdMin) + ".." +
                                  std::to_string(kBaseIdMax));
    }
    opt->base_id = static_cast<int>(v);
    return true;
  }
  if (arg == "--group") {
    const long v = parseLong(needValue("--group"), "--group");
    if (v < 1 || v > 4) throw std::invalid_argument("--group 必须 1..4");
    opt->group = static_cast<int>(v);
    return true;
  }
  if (arg == "--speed") {
    opt->speed_rpm = parseDouble(needValue("--speed"), "--speed");
    return true;
  }
  if (arg == "--zeroed") {
    opt->zeroed = true;
    return true;
  }
  if (arg == "--confirm") {
    opt->confirm = true;
    return true;
  }
  if (arg == "--dry-run") {
    opt->dry_run = true;
    return true;
  }
  return false;
}

/// 打印公共选项（每个测试程序的 print_options 都调它）。
inline void printCommon(const CommonOptions& opt) {
  std::printf("  CAN 通道      : %s\n", opt.channel.c_str());
  std::printf("  基址 / group  : %d / %d\n", opt.base_id, opt.group);
  std::printf("  名义速度      : %.1f rpm\n", opt.speed_rpm);
  std::printf("  已标零        : %s\n", opt.zeroed ? "是（下限 0°）" : "否（下限 -30°）");
  std::printf("  驱动电机      : %s\n", opt.confirm ? "是（--confirm）" : "否，只打印计划");
  std::printf("  打开总线      : %s\n", opt.dry_run ? "否（--dry-run）" : "是");
}

/// 结尾的统一提示。
inline void printSafetyFooter() {
  rule();
  std::printf("安全：任一仍在被驱动的电机 500ms 内霍尔码无有效变化 → 立即发 STOP 断电。\n");
  std::printf("      固件侧 800ms 会自己锁故障，本程序总是比它早 300ms。\n");
}

/// 检查中断标志，被打断时抛 std::runtime_error。
inline void throwIfInterrupted() {
  if (hands::g_interrupt) throw std::runtime_error("用户中断（Ctrl+C）");
}

}  // namespace cli
}  // namespace hands
