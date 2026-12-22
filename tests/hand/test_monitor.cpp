// =============================================================================
//  test_monitor.cpp  ——  纯监听（不发任何动作命令）
//
//  ★ 本程序是唯一 100% 安全的在线程序：只喂心跳、只读反馈，
//    绝对不发 SET_TARGET / JOG / GRIP / SET_ZERO 等任何动作命令。
//    心跳（opcode 0x05）只是刷新固件的命令时间戳，不改变任何动作状态。
//
//  监控内容：
//    - 位置帧（base+1，20ms 一发）：三路角度、饱和告警
//    - 状态帧（base+2，100ms 一发）：state / fault_mask / 同步误差 / 命令龄
//    - 诊断帧（base+3，20ms 一发）：三路霍尔码、占空比
//  顺手把霍尔边沿统计出来，可以判断电机是否还在动。
//
//  用法: ./test_monitor [选项]
// =============================================================================
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

#include "test_common.h"
namespace claw_test_monitor {

namespace {

using hands::cli::CommonOptions;

struct Options {
  CommonOptions common;
  double        duration_s = 5.0;
  double        print_hz   = 5.0;    ///< 屏幕刷新频率
  std::string   log_path;            ///< 空 = 不写 CSV
};

void usage(const char* prog) {
  std::printf(
      "纯监听（MONITOR）—— 只喂心跳、只读反馈，不发任何动作命令\n"
      "\n"
      "用法: %s [选项]\n"
      "\n"
      "  -h, --help            显示本帮助\n"
      "      --seconds SEC     监听多少秒（默认 5，0 = 直到 Ctrl+C）\n"
      "      --hz HZ           屏幕刷新频率（默认 5，0 = 只写 CSV 不刷屏）\n"
      "      --log PATH        把收到的每一帧写成 CSV（16 列，可直接\n"
      "                        用 tools/plot_claw.py 画图）\n"
      "\n"
      "公共选项：--channel NAME / --base ID / --group 1..4\n"
      "          --dry-run      不打开总线\n"
      "          ★ --confirm 对本程序无意义（本程序本来就不发动作命令）\n"
      "\n"
      "★ 本程序绝对安全\n"
      "  只发 HEARTBEAT(0x05)，它仅刷新固件的命令超时时间戳，\n"
      "  不改变 state、不改变目标、不给电机通电。\n"
      "  除此之外只读反馈帧。可以放心在任何时候跑。\n",
      prog);
}

Options parseArgs(int argc, char** argv) {
  Options opt;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (hands::cli::handleCommon(arg, argc, argv, &i, &opt.common)) continue;
    if (arg == "--seconds") {
      opt.duration_s = hands::cli::parseDouble(argv[++i], "--seconds");
      if (opt.duration_s < 0.0) throw std::invalid_argument("--seconds 不能为负");
    } else if (arg == "--hz") {
      opt.print_hz = hands::cli::parseDouble(argv[++i], "--hz");
      if (opt.print_hz < 0.0) throw std::invalid_argument("--hz 不能为负");
    } else if (arg == "--log") {
      opt.log_path = argv[++i];
    } else {
      throw std::invalid_argument("未知选项: " + arg + "（--help 看用法）");
    }
  }
  return opt;
}

void printOptions(const Options& opt) {
  hands::cli::section("执行计划");
  hands::cli::printCommon(opt.common);
  if (opt.duration_s == 0.0)
    std::printf("  监听时长      : 直到 Ctrl+C\n");
  else
    std::printf("  监听时长      : %.1fs\n", opt.duration_s);
  if (opt.print_hz == 0.0)
    std::printf("  刷新频率      : 不刷屏（只写 CSV）\n");
  else
    std::printf("  刷新频率      : %.1f Hz\n", opt.print_hz);
  std::printf("  日志          : %s\n",
              opt.log_path.empty() ? "不写（未给 --log）" : opt.log_path.c_str());
  std::printf("  ★ 本程序只发 HEARTBEAT，不给电机通电\n");
}

int dryRun(const Options& opt) {
  std::printf("\n---------- DRY RUN：以下是将要发送的帧（不打开 CAN 总线）----------\n");
  const auto hb = hands2can::encode_command(1, hands2can::Opcode::Heartbeat, 0, 0, 0);
  std::printf("  [hb] ID=0x%03X opcode=HEARTBEAT(0x05)  %s\n", opt.common.base_id,
              hands2can::to_hex(hb.data(), hb.size()).c_str());
  std::printf("  ★ 除心跳外没有任何发送；位置/状态/诊断帧全是只读。\n");
  return 0;
}

const char* stateName(int state) {
  switch (state) {
    case 0: return "Idle";
    case 1: return "Moving";
    case 2: return "Hold";
    case 3: return "Fault";
    default: return "?";
  }
}

int run(const Options& opt) {
  hands::ClawConfig cfg = hands::ClawConfig::forGroup(opt.common.group);
  cfg.can_channel   = opt.common.channel;
  cfg.base_id       = static_cast<uint16_t>(opt.common.base_id);
  cfg.profile_group = opt.common.group;

  hands::ClawController ctrl(cfg);
  std::string error;
  if (!ctrl.open(&error)) {
    std::fprintf(stderr, "✗ 打不开 %s：%s\n", cfg.can_channel.c_str(), error.c_str());
    return 1;
  }

  hands::ClawLogger logger(opt.log_path, static_cast<uint16_t>(opt.common.base_id));
  const bool logging = !opt.log_path.empty() && logger.isOpen();
  if (!opt.log_path.empty() && !logging) {
    std::fprintf(stderr, "⚠ 打不开日志文件 %s，继续只刷屏\n", opt.log_path.c_str());
  } else if (logging) {
    std::printf("日志 → %s\n", logger.filename().c_str());
  }

  std::printf("\n开始监听（Ctrl+C 可随时结束）...\n");
  hands::cli::rule();

  // 刷屏节奏：--hz 0 表示只写 CSV，一行都不打。
  const bool   screen = opt.print_hz > 0.0;
  const double period = screen ? 1.0 / opt.print_hz : 0.0;
  if (screen) {
    std::printf("%-8s  %-24s  %-18s  %-7s  %-14s  %s\n", "t(s)", "M1 / M2 / M3 (°)", "霍尔码",
                "state", "占空比‰", "故障");
    hands::cli::rule();
  }
  double next_print_s = 0.0;

  int rc = 0;
  try {
    const auto on_feedback = [&](const hands2can::Feedback& fb) {
      if (!screen) return;
      const double now = hands::now_seconds();
      if (now < next_print_s) return;
      next_print_s = now + period;
      // 三路角度以位置帧为准，霍尔码/占空比以诊断帧为准；谁的帧到了就更新谁。
      const auto* pos  = ctrl.lastPosition();
      const auto* diag = ctrl.lastDiagnostic();
      const auto* st   = ctrl.lastStatus();
      char angles[32] = "---- / ---- / ----";
      if (pos)
        std::snprintf(angles, sizeof(angles), "%+7.2f / %+7.2f / %+7.2f", pos->angles_deg[0],
                      pos->angles_deg[1], pos->angles_deg[2]);
      char halls[24] = "-- / -- / --";
      char duties[24] = "-- / -- / --";
      if (diag) {
        std::snprintf(halls, sizeof(halls), "0x%02X / 0x%02X / 0x%02X", diag->hall_codes[0],
                      diag->hall_codes[1], diag->hall_codes[2]);
        std::snprintf(duties, sizeof(duties), "%d / %d / %d", diag->duty_permille[0],
                      diag->duty_permille[1], diag->duty_permille[2]);
      }
      const char* st_name = st ? stateName(static_cast<int>(st->state)) : "----";
      const char* fault   = (st && st->fault_mask) ? "有" : "无";
      std::printf("%-8.2f  %-24s  %-18s  %-7s  %-14s  %s\n", now, angles, halls, st_name,
                  duties, fault);
      std::fflush(stdout);
      (void)fb;
    };
    rc = ctrl.monitor(opt.duration_s, logging ? &logger : nullptr, &error, on_feedback) ? 0 : 3;
    if (rc != 0) std::fprintf(stderr, "✗ %s\n", error.c_str());
  } catch (const std::exception& exc) {
    std::fprintf(stderr, "\n✗ %s\n", exc.what());
    rc = 2;
  }

  if (logging) logger.close();

  const auto* pos = ctrl.lastPosition();
  const auto* st  = ctrl.lastStatus();
  const auto* diag = ctrl.lastDiagnostic();
  hands::cli::section("最终状态");
  if (pos) {
    for (int m = 0; m < 3; ++m) {
      std::printf("  M%d 位置 %+8.2f°  %s\n", m + 1, pos->angles_deg[m],
                  posctrl::position_saturated(pos->angles_deg[m]) ? "⚠ 已饱和（读数不可信）" : "");
    }
  } else {
    std::printf("  位置帧：一帧都没收到\n");
  }
  if (diag) {
    std::printf("  霍尔码 {0x%02X, 0x%02X, 0x%02X}   占空比 {%d, %d, %d}‰\n",
                diag->hall_codes[0], diag->hall_codes[1], diag->hall_codes[2],
                diag->duty_permille[0], diag->duty_permille[1], diag->duty_permille[2]);
  }
  if (st) {
    std::printf("  状态 %s  故障位 0x%02X  %s\n", stateName(static_cast<int>(st->state)),
                st->fault_mask,
                st->fault_mask ? hands2can::fault_text(st->fault_mask).c_str() : "（无）");
  }
  if (logging) std::printf("  CSV 已写入 %s\n", logger.filename().c_str());

  ctrl.close();
  return rc;
}

}  // namespace

int run_cli(int argc, char** argv) {
  hands::install_interrupt_handler();
  try {
    const Options opt = parseArgs(argc, argv);
    if (opt.common.help) { usage(argv[0]); return 0; }
    printOptions(opt);
    hands::cli::printSafetyFooter();
    if (opt.common.dry_run) return dryRun(opt);
    return run(opt);
  } catch (const std::exception& exc) {
    std::fprintf(stderr, "参数错误：%s\n", exc.what());
    return 64;
  }
}

}  // namespace claw_test_monitor
