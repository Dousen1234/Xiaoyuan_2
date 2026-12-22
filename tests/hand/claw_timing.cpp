// =============================================================================
//  claw_timing.cpp  ——  手爪夹取 / 张开 单次动作耗时测量
//
//  目的：测「夹住一块板要多久」「完全打开要多久」。
//
//  ┌──────────────────────────────────────────────────────────────────────────┐
//  │  流程                                                                     │
//  ├──────────────────────────────────────────────────────────────────────────┤
//  │  ① 开机自检（与 claw_demo 完全一致：通讯 → 清故障 → 读参数 → 确认       │
//  │     → SEEK_OPEN 张开 → SET_ZERO 标零）                                    │
//  │  ② 按 c 回车 → 测「夹取时间」：GRIP 发出 → 固件报 HOLD / target_reached    │
//  │  ③ 按 o 回车 → 测「打开时间」：SEEK_OPEN 发出 → 固件报 Idle / Hold /       │
//  │     target_reached                                                        │
//  │  ④ 循环 ②③，按 q 退出                                                     │
//  └──────────────────────────────────────────────────────────────────────────┘
//
//  ★ 计时口径（已与用户确认）
//    - 起点：真正发出 GRIP / SEEK_OPEN 那一帧之前的时刻（t0 紧贴 ctrl.grip() /
//      ctrl.seekOpen() 调用）。
//    - 终点：该调用返回 true 的时刻。
//    - 不含前面的 STOP（清 grip_active）与 direction_settle_s 换向静默期。
//    - 被固件「立刻拒绝」（<0.3s）的那次不计入；清故障重试后成功的那一次才计时。
//    - 自检末尾已张开并标零，所以第一次夹取直接对着摆好的板 GRIP，不再额外张开。
//    - 结果只打印到终端，不写汇总 CSV。
//
//  ★ 安全约定（与 claw_demo 相同）
//    - 不加 --confirm 只打印计划，绝不打开总线、不发任何帧。
//    - 退出（q / Ctrl+C / stdin 关闭）统一走 STOP → 关日志 → 关总线。
//    - 每次动作前先 ensureReadyForMotion()，避免固件停在 FAULT 时命令被直接拒。
// =============================================================================
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

#include "../../tools/hand/claw_demo_common.h"

namespace cli   = hands::cli;
namespace pc    = posctrl;
namespace proto = hands2can;

using namespace hands::clawdemo;

namespace {

constexpr const char* kProgName = "claw_timing";

// ============================== 命令行选项 ==============================
struct Options {
  cli::CommonOptions common;
  std::string        log_path;          ///< --log PATH，空 = 用默认路径
  bool               no_log = false;    ///< --no-log 完全不写日志
  int                repeat = 1;        ///< --repeat N，每个动作连续测几次
  double             interval_s = 1.0;  ///< --interval S，重复之间的间隔
  bool               loop_forever = false;  ///< --repeat 0 → 一直循环到 q
};

void usage(const char* prog) {
  std::printf(
      "手爪动作耗时测量（夹取时间 / 打开时间）\n"
      "\n"
      "用法: %s [选项]\n"
      "\n"
      "流程：\n"
      "  ① 开机自检（与 claw_demo 完全相同）\n"
      "  ② 按 c 回车 → 测一次夹取（GRIP → 固件 HOLD）\n"
      "  ③ 按 o 回车 → 测一次打开（SEEK_OPEN → 固件到端点）\n"
      "  ④ 重复 ②③；q / quit / exit / Ctrl+C / Ctrl+D 退出\n"
      "\n"
      "计时口径：\n"
      "  从真正发出 GRIP / SEEK_OPEN 那一刻开始，到控制器确认动作完成结束。\n"
      "  ★ 不含前面的 STOP 清 grip_active 与换向静默期（%.2fs）。\n"
      "  ★ 被固件立刻拒绝的那次不计入，清故障重试成功后只计成功那次。\n"
      "\n"
      "选项：\n"
      "  --channel <名称>  CAN 通道，默认 can0\n"
      "  --base <ID>       板基地址，默认 11（11..120）\n"
      "  --group <1..4>    PID 预设组号，默认 1\n"
      "  --repeat <N>      每个动作连续测 N 次，默认 1；0 = 一直循环到 q\n"
      "  --interval <S>    重复测量之间的间隔秒数，默认 1.0\n"
      "  --log <路径>      CSV 日志路径，默认 <log_dir>/claw_timing.csv\n"
      "  --no-log          不写日志\n"
      "  --zeroed          声明本上电周期已标过零\n"
      "  --confirm         ★ 真正驱动电机（不加则只打印计划，绝不发帧）\n"
      "  --dry-run         连总线都不打开\n"
      "  -h, --help        显示本帮助\n"
      "\n"
      "★ 没有 --confirm 时本程序一行帧都不会发。\n"
      "★ 所有输入都要回车，运动过程中不读键盘。\n"
      "\n",
      prog, hands::ClawConfig::forGroup(1).direction_settle_s);
}

Options parseArgs(int argc, char** argv) {
  Options opt;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (cli::handleCommon(arg, argc, argv, &i, &opt.common)) continue;
    if (arg == "--log") {
      if (i + 1 >= argc) throw std::invalid_argument("--log 需要一个路径");
      opt.log_path = argv[++i];
    } else if (arg == "--no-log") {
      opt.no_log = true;
    } else if (arg == "--repeat") {
      if (i + 1 >= argc) throw std::invalid_argument("--repeat 需要一个整数");
      const long v = cli::parseLong(argv[++i], "--repeat");
      if (v < 0) throw std::invalid_argument("--repeat 不能是负数（0 = 一直循环）");
      opt.repeat      = static_cast<int>(v);
      opt.loop_forever = (v == 0);
    } else if (arg == "--interval") {
      if (i + 1 >= argc) throw std::invalid_argument("--interval 需要一个秒数");
      opt.interval_s = cli::parseDouble(argv[++i], "--interval");
      if (opt.interval_s < 0.0) throw std::invalid_argument("--interval 不能是负数");
    } else {
      throw std::invalid_argument("未知选项：" + arg + "（用 --help 看用法）");
    }
  }
  return opt;
}

void printBanner(const Options& opt) {
  cli::section("HANDS 手爪动作耗时测量");
  cli::printCommon(opt.common);
  std::printf("  日志文件      : %s\n",
              opt.no_log ? "（--no-log，不写）"
                         : (opt.log_path.empty() ? "默认值（见下方运行信息）"
                                                 : opt.log_path.c_str()));
  std::printf("  重复次数      : %s\n",
              opt.loop_forever ? "一直循环（--repeat 0）"
                               : hands2can::sfmt("%d 次", opt.repeat).c_str());
  std::printf("  重复间隔      : %.2f s\n", opt.interval_s);
  std::printf("  执行模式      : %s\n",
              (opt.common.confirm && !opt.common.dry_run) ? "★ 真机（会发帧）"
                                                         : "演练（不发任何帧）");
  cli::printSafetyFooter();
}

// ============================== 统计 ==============================
/// 一组耗时样本的基本统计。样本为空时 valid() 为 false。
struct TimingStat {
  std::vector<double> samples;

  void add(double seconds) { samples.push_back(seconds); }
  bool valid() const { return !samples.empty(); }
  size_t count() const { return samples.size(); }

  double min() const {
    double v = samples.front();
    for (double s : samples) v = std::min(v, s);
    return v;
  }
  double max() const {
    double v = samples.front();
    for (double s : samples) v = std::max(v, s);
    return v;
  }
  double mean() const {
    double sum = 0.0;
    for (double s : samples) sum += s;
    return sum / static_cast<double>(samples.size());
  }
  /// 样本标准差（n-1 分母）；只有 1 个样本时返回 0。
  double stdev() const {
    if (samples.size() < 2) return 0.0;
    const double m = mean();
    double       acc = 0.0;
    for (double s : samples) acc += (s - m) * (s - m);
    return std::sqrt(acc / static_cast<double>(samples.size() - 1));
  }
};

/// 单次测量过程中看到的附加信息，用来判断这次的数字可不可信。
struct ActionTrace {
  bool    retried    = false;  ///< 是否经历过「立刻被拒 → 清故障重试」
  double  rejected_s = 0.0;    ///< 被拒那次花了多少秒
  bool    has_angles = false;  ///< 有没有采到前后角度
  double  start_deg[3] = {0.0, 0.0, 0.0};
  double  end_deg[3]   = {0.0, 0.0, 0.0};

  /// 记下动作前的三路角度（采不到就保持 has_angles = false）。
  void captureStart(const hands::ClawController& ctrl) {
    const auto* pos = ctrl.lastPosition();
    if (pos == nullptr) return;
    for (int m = 0; m < 3; ++m) start_deg[m] = pos->angles_deg[m];
    has_angles = true;
  }
  /// 记下动作后的三路角度。
  void captureEnd(const hands::ClawController& ctrl) {
    const auto* pos = ctrl.lastPosition();
    if (pos == nullptr) { has_angles = false; return; }
    for (int m = 0; m < 3; ++m) end_deg[m] = pos->angles_deg[m];
  }
};

/// 打印一条耗时结果（含前后角度，便于判断手指是否真的走了）。
void printResult(const char* what, double dt, const ActionTrace& trace) {
  std::printf("\n  ✓ %s：%.3f s", what, dt);
  if (trace.retried) std::printf("  （首次被拒 %.2fs 已排除）", trace.rejected_s);
  std::printf("\n");
  if (trace.has_angles) {
    std::printf("    角度     :");
    for (int m = 0; m < 3; ++m) {
      std::printf("  M%d %6.1f°→%6.1f° (Δ%+6.1f°)", m + 1, trace.start_deg[m],
                  trace.end_deg[m], trace.end_deg[m] - trace.start_deg[m]);
    }
    std::printf("\n");
  }
}

/// 打印一组样本的统计。
void printStat(const char* what, const TimingStat& stat) {
  if (!stat.valid()) {
    cli::note("%s：本次没有有效样本。", what);
    return;
  }
  if (stat.count() == 1) {
    std::printf("  %s：%.3f s（1 次）\n", what, stat.samples.front());
    return;
  }
  std::printf("  %s：%zu 次  min %.3f  max %.3f  mean %.3f  sd %.3f  s\n", what, stat.count(),
              stat.min(), stat.max(), stat.mean(), stat.stdev());
}

// ============================== 单次动作测量 ==============================
/// 测一次夹取。成功返回 true 并通过 *out_dt 给出耗时。
bool measureGrip(hands::ClawController& ctrl, double* out_dt, ActionTrace* trace) {
  const hands::ClawConfig& cfg = ctrl.config();
  std::string              ignored;

  if (!ensureReadyForMotion(ctrl, "夹紧")) return false;

  // STOP + 换向静默：不计入耗时，但必须做，否则固件回 BUSY。
  ctrl.stop(&ignored);
  ctrl.settle(cfg.direction_settle_s);

  refreshStatus(ctrl, 0.05);
  trace->captureStart(ctrl);

  double      t0 = hands::now_seconds();
  std::string err;
  bool        ok = ctrl.grip(true, &err);
  double      dt = hands::now_seconds() - t0;

  // 「立刻被拒」（< 0.3s，远小于 grip 的等待窗）说明命令没被接受，
  // 手指根本没动 —— 这次不能计入统计，清故障后重试一次再计时。
  if (!ok && dt < 0.3) {
    trace->retried    = true;
    trace->rejected_s = dt;
    cli::note("GRIP 在 %.3fs 就被拒绝（%s）→ 清故障后重试一次，被拒那次不计入",
              dt, err.c_str());
    if (!ensureReadyForMotion(ctrl, "重试夹紧")) return false;
    ctrl.stop(&ignored);
    ctrl.settle(cfg.direction_settle_s);
    err.clear();
    t0 = hands::now_seconds();
    ok = ctrl.grip(true, &err);
    dt = hands::now_seconds() - t0;
  }

  refreshStatus(ctrl, 0.1);
  trace->captureEnd(ctrl);

  if (!ok) {
    std::printf("\n  ✗ 夹取失败（耗时 %.3fs）：%s\n", dt, err.c_str());
    printClearFaultHints();
    return false;
  }
  *out_dt = dt;
  return true;
}

/// 测一次张开。成功返回 true 并通过 *out_dt 给出耗时。
bool measureOpen(hands::ClawController& ctrl, double* out_dt, ActionTrace* trace) {
  const hands::ClawConfig& cfg = ctrl.config();
  std::string              ignored;

  if (!ensureReadyForMotion(ctrl, "张开")) return false;

  ctrl.stop(&ignored);
  ctrl.settle(cfg.direction_settle_s);

  refreshStatus(ctrl, 0.05);
  trace->captureStart(ctrl);

  const double wait_s = cfg.seek_timeout_ms / 1000.0 + 1.0;
  double       t0     = hands::now_seconds();
  std::string  err;
  bool         ok = ctrl.seekOpen(pc::kAllMotorMask, true, &err, wait_s);
  double       dt = hands::now_seconds() - t0;

  if (!ok && dt < 0.3) {
    trace->retried    = true;
    trace->rejected_s = dt;
    cli::note("SEEK_OPEN 在 %.3fs 就被拒绝（%s）→ 清故障后重试一次，被拒那次不计入",
              dt, err.c_str());
    if (!ensureReadyForMotion(ctrl, "重试张开")) return false;
    ctrl.stop(&ignored);
    ctrl.settle(cfg.direction_settle_s);
    err.clear();
    t0 = hands::now_seconds();
    ok = ctrl.seekOpen(pc::kAllMotorMask, true, &err, wait_s);
    dt = hands::now_seconds() - t0;
  }

  refreshStatus(ctrl, 0.1);
  trace->captureEnd(ctrl);

  if (!ok) {
    std::printf("\n  ✗ 张开失败（耗时 %.3fs）：%s\n", dt, err.c_str());
    printClearFaultHints();
    return false;
  }
  *out_dt = dt;
  return true;
}

// ============================== 交互循环 ==============================
void printMenu() {
  cli::rule();
  std::printf("  c = 测一次夹取时间（GRIP）        o = 测一次打开时间（SEEK_OPEN）\n");
  std::printf("  p = 打印当前状态与角度            s = 重跑开机自检\n");
  std::printf("  q = 退出（Ctrl+C / Ctrl+D 等效）\n");
  cli::rule();
}

enum class Want { Grip, Open };

/// 跑一组测量（repeat 次或无限循环）。
void runBatch(hands::ClawController& ctrl, hands::ClawLogger& logger, Want want,
              const Options& opt) {
  const char* what = (want == Want::Grip) ? "夹取时间" : "打开时间";
  cli::section(hands2can::sfmt("测量%s", what).c_str());

  TimingStat stat;
  int        total = opt.loop_forever ? -1 : opt.repeat;
  int        failed = 0;

  for (int round = 1; total < 0 || round <= total; ++round) {
    if (hands::interrupted()) break;

    if (total < 0) {
      std::printf("\n  ── 第 %d 次（q 退出）──\n", round);
    } else if (total > 1) {
      std::printf("\n  ── 第 %d / %d 次 ──\n", round, total);
    }

    ActionTrace   trace;
    double        dt = 0.0;
    const bool    ok = (want == Want::Grip) ? measureGrip(ctrl, &dt, &trace)
                                           : measureOpen(ctrl, &dt, &trace);
    if (ok) {
      stat.add(dt);
      printResult(what, dt, trace);
      if (logger.isOpen()) logger.flushRow(hands::now_seconds());
    } else {
      ++failed;
    }

    // 组内还有下一轮才间隔等待；等待期间继续喂心跳，避免固件通信超时。
    if ((total < 0 || round < total) && opt.interval_s > 0.0 && !hands::interrupted()) {
      refreshStatus(ctrl, opt.interval_s);
    }
  }

  cli::rule();
  printStat(what, stat);
  if (failed > 0) cli::note("失败 %d 次（未计入统计）。", failed);
  if (stat.valid() && stat.count() > 1) {
    cli::note("离散度 %.1f%%（sd / mean）。",
              100.0 * stat.stdev() / (stat.mean() > 1e-9 ? stat.mean() : 1e-9));
  }
}

int mainLoop(hands::ClawController& ctrl, hands::ClawLogger& logger, const Options& opt) {
  printMenu();

  while (!hands::interrupted()) {
    if (logger.isOpen()) logger.flushRow(hands::now_seconds());

    std::string     line;
    const LineState ls = waitLine(ctrl, "\n  请输入命令（c/o/p/s/q）后回车: ", &line);
    if (ls == LineState::Interrupted) {
      std::printf("\n  收到 Ctrl+C → 退出\n");
      break;
    }
    if (ls == LineState::Eof) {
      std::printf("\n  stdin 已关闭 → 退出\n");
      break;
    }
    if (line.empty()) continue;

    const std::string cmd = toLower(line);
    if (cmd == "q" || cmd == "quit" || cmd == "exit") {
      std::printf("  收到退出指令。\n");
      break;
    }
    if (cmd == "c" || cmd == "close" || cmd == "grip" || cmd == "夹紧") {
      runBatch(ctrl, logger, Want::Grip, opt);
    } else if (cmd == "o" || cmd == "open" || cmd == "张开") {
      runBatch(ctrl, logger, Want::Open, opt);
    } else if (cmd == "p" || cmd == "param" || cmd == "params" || cmd == "参数") {
      printTrioNow(ctrl);
      printStatus(ctrl);
    } else if (cmd == "s" || cmd == "selfcheck" || cmd == "selftest" || cmd == "自检") {
      runSelfCheck(ctrl);
    } else if (cmd == "h" || cmd == "help" || cmd == "?" || cmd == "菜单") {
      printMenu();
    } else {
      std::printf("  ✗ 未知指令 「%s」：只认 c / o / p / s / q（h 看菜单）\n", line.c_str());
    }
  }
  return 0;
}

// ============================== 主流程 ==============================
int run(const Options& opt) {
  hands::ClawConfig cfg = hands::ClawConfig::forGroup(opt.common.group);
  cfg.can_channel       = opt.common.channel;
  cfg.base_id           = static_cast<uint16_t>(opt.common.base_id);
  cfg.profile_group     = opt.common.group;

  const bool live = opt.common.confirm && !opt.common.dry_run;

  std::string log_path;
  if (!opt.no_log) {
    log_path = opt.log_path.empty() ? (cfg.log_dir + "/claw_timing.csv") : opt.log_path;
  }

  if (!live) {
    cli::section("演练模式：不会打开总线，也不会发任何帧");
    cli::note("真实运行时请加 --confirm（且不要加 --dry-run）。");
    cli::note("本程序会发送的命令：CLEAR_FAULT / SEEK_OPEN / GRIP / SET_ZERO / STOP");
    cli::note("日志路径：%s", log_path.empty() ? "（不写日志）" : log_path.c_str());
    cli::note("交互指令：c=测夹取  o=测打开  p=打印状态  s=重跑自检  q=退出");
    cli::printSafetyFooter();
    return 0;
  }

  hands::ClawController ctrl(cfg);
  ctrl.setZeroed(opt.common.zeroed);

  std::printf("\n  正在打开 %s ... ", cfg.can_channel.c_str());
  std::fflush(stdout);
  std::string open_error;
  if (!ctrl.open(&open_error)) {
    std::printf("失败\n");
    std::fflush(stdout);
    std::fprintf(stderr, "✗ 打不开 %s：%s\n", cfg.can_channel.c_str(), open_error.c_str());
    std::fprintf(stderr, "  提示：%s 需要先 up（由你自己执行，本程序不动网络配置）。\n",
                 cfg.can_channel.c_str());
    return 1;
  }
  std::printf("OK\n");

  // 总线通了才创建/截断日志文件，失败退出时不留下空 CSV。
  hands::ClawLogger logger(log_path, cfg.base_id);
  if (logger.isOpen()) {
    ctrl.setLogger(&logger);
    std::printf("  日志 → %s\n", logger.filename().c_str());
  } else if (!log_path.empty()) {
    std::fprintf(stderr, "  ⚠ 打不开日志 %s，继续无日志运行\n", log_path.c_str());
  }

  int rc = 0;
  try {
    runSelfCheck(ctrl);
    mainLoop(ctrl, logger, opt);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "\n✗ %s\n", e.what());
    rc = 2;
  }

  // 统一收尾：STOP → 关日志 → 关总线
  std::printf("\n  停机 ... ");
  std::fflush(stdout);
  std::string stop_error;
  if (ctrl.stop(&stop_error)) {
    std::printf("OK\n");
  } else {
    std::printf("（%s）\n", stop_error.c_str());
  }
  ctrl.setLogger(nullptr);
  if (logger.isOpen()) {
    logger.close();
    std::printf("  日志已写入 %s\n", logger.filename().c_str());
  }
  ctrl.close();
  return rc;
}

}  // namespace

int main(int argc, char** argv) {
  hands::install_interrupt_handler();
  try {
    const Options opt = parseArgs(argc, argv);
    if (opt.common.help) {
      usage(argv[0]);
      return 0;
    }
    printBanner(opt);
    return run(opt);
  } catch (const std::invalid_argument& e) {
    std::fprintf(stderr, "参数错误：%s\n", e.what());
    return 64;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "✗ %s\n", e.what());
    return 1;
  }
}