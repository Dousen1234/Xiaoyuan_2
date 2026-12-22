// =============================================================================
//  claw_demo.cpp  ——  手爪交付演示程序
//
//  交付给现场人员使用的一体化 demo：标准开机自检 + 交互式开合 + 参数打印 + CSV 日志。
//
//  ┌──────────────────────────────────────────────────────────────────────────┐
//  │  ★ 安全约定                                                              │
//  ├──────────────────────────────────────────────────────────────────────────┤
//  │  1. 不加 --confirm 只打印计划，绝不打开总线、不发任何帧。                  │
//  │  2. 所有输入都是「一行 + 回车」，不存在按单个键就立刻动电机的路径。         │
//  │  3. 每次动作前先 STOP（清 grip_active）再等换向静默期，否则固件回 BUSY     │
//  │     （claw_control.c:442-490 要求 300ms 内该通道无霍尔边沿）。             │
//  │  4. 退出（q / Ctrl+C / stdin 关闭）走同一条收尾路径：STOP → 关日志 → 关总线。│
//  │  5. 每次动作前先自查固件状态：若停在 FAULT 就自动清故障再动作，否则        │
//  │     SEEK_OPEN / GRIP 会被固件直接拒绝（result=Fault），三路 PWM 一次都不通。│
//  │     命令若被「立刻」拒绝（耗时 < 0.3s），清故障后自动重试一次。            │
//  └──────────────────────────────────────────────────────────────────────────┘
//
//  五项功能：
//    ① 开机自检：通讯检查 → 清故障 → 读参数 → 等确认 → SEEK_OPEN 张开
//                → 标零 → 等确认（到此处即一次完整标准开机流程）
//    ② 交互式张开（o，SEEK_OPEN，三路同帧同步）
//    ③ 交互式夹紧（c，GRIP，堵转后转 hold PWM 保持）
//    ④ 随时打印可读参数（p）
//    ⑤ 随时重跑开机自检（s）
//    退出：q / quit / exit / Ctrl+C / Ctrl+D
//
//  ★ 参数打印为什么不用 paramSnapshot()：
//    固件 parameter_read()（claw_control.c:604）对 channel / id 有严格配对规则：
//        channel == 0  → 只认 id 10/11/12/13/15/16（全局参数）
//        channel 1..3  → 只认 id 1..9/14/17/18（单路参数）
//    错配的组合固件回 result=INVALID。paramSnapshot() 会盲扫 18×3=54 格而必然失败，
//    所以本程序按规则分两批发，并把每一格的结果如实打出来。
// =============================================================================
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

#include "claw_demo_common.h"

namespace cli   = hands::cli;
namespace pc    = posctrl;
namespace proto = hands2can;

// 共用助手（输入 / 状态打印 / 参数打印 / 故障提示 / 自检 / 故障门）
using namespace hands::clawdemo;

namespace {

// ============================== 命令行选项 ==============================
struct Options {
  cli::CommonOptions common;
  std::string        log_path;        ///< --log PATH，空 = 用默认路径
  bool               no_log = false;  ///< --no-log 完全不写日志
};

void usage(const char* prog) {
  std::printf(
      "手爪交付演示程序（自检 + 开合 + 参数打印 + CSV 日志）\n"
      "\n"
      "用法: %s [选项]\n"
      "\n"
      "运行流程中的五项功能：\n"
      "  ① 开机自检：通讯检查 → 清故障 → 读参数 → 回车确认 → SEEK_OPEN 张开\n"
      "              → SET_ZERO 标零 → 回车确认\n"
      "  ② o  张开手爪（SEEK_OPEN，三路同帧同步张开）\n"
      "  ③ c  夹紧手爪（GRIP，堵转后自动转 hold PWM 保压）\n"
      "  ④ p  打印当前能读到的全部电机参数（含占空比）\n"
      "  ⑤ s  重跑一遍开机自检\n"
      "  q / quit / exit / Ctrl+C / Ctrl+D   退出\n"
      "\n"
      "选项：\n"
      "  --channel <名称>  CAN 通道，默认 can0\n"
      "  --base <ID>       板基地址，默认 11（11..120）\n"
      "  --group <1..4>    PID 预设组号，默认 1\n"
      "  --log <路径>      CSV 日志路径，默认 <log_dir>/claw_demo.csv\n"
      "  --no-log          不写日志\n"
      "  --zeroed          声明本上电周期已标过零（下限 0°，否则 -30°）\n"
      "  --confirm         ★ 真正驱动电机（不加则只打印计划，绝不发帧）\n"
      "  --dry-run         连总线都不打开\n"
      "  -h, --help        显示本帮助\n"
      "\n"
      "★ 没有 --confirm 时本程序一行帧都不会发。\n"
      "★ 所有输入都要回车，运动过程中不读键盘。\n"
      "\n",
      prog);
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
    } else {
      throw std::invalid_argument("未知选项：" + arg + "（用 --help 看用法）");
    }
  }
  return opt;
}

void printBanner(const Options& opt) {
  cli::section("HANDS 手爪交付演示程序");
  cli::printCommon(opt.common);
  std::printf("  日志文件      : %s\n",
              opt.no_log ? "（--no-log，不写）"
                         : (opt.log_path.empty() ? "默认值（见下方运行信息）"
                                                 : opt.log_path.c_str()));
  std::printf("  执行模式      : %s\n",
              (opt.common.confirm && !opt.common.dry_run) ? "★ 真机（会发帧）"
                                                         : "演练（不发任何帧）");
  cli::printSafetyFooter();
}

// ============================== 交互动作：张开 ==============================
bool actOpen(hands::ClawController& ctrl, hands::ClawLogger& logger) {
  cli::section("张开手爪（SEEK_OPEN，三路同帧同步）");
  const hands::ClawConfig& cfg = ctrl.config();

  cli::note("流程：STOP 清 grip_active → 等 %.2fs 换向静默 → SEEK_OPEN(0x07)",
            cfg.direction_settle_s);
  if (!confirmNow(ctrl, "让三指张开到机械限位")) {
    std::printf("  已取消。\n");
    return false;
  }

  // ★ 夹紧后固件可能已被霍尔抖动打成 FAULT，FAULT 态的 SEEK_OPEN 会被直接
  //   拒绝、PWM 一次都不通 → 必须先把故障清掉再发动作。
  if (!ensureReadyForMotion(ctrl, "张开")) return false;

  std::string ignored;
  ctrl.stop(&ignored);
  ctrl.settle(cfg.direction_settle_s);

  const double wait_s = cfg.seek_timeout_ms / 1000.0 + 1.0;
  double       dt     = 0.0;
  std::string  err;
  double       t0 = hands::now_seconds();
  bool         ok = ctrl.seekOpen(pc::kAllMotorMask, true, &err, wait_s);
  dt              = hands::now_seconds() - t0;

  // ★ 被「立刻」拒绝（耗时 < 0.3s，远小于 6s 等待窗）说明命令根本没被接受：
  //   大概率是检查完之后动作瞬间又触发了一次故障（换向时的霍尔抖动）。清故障重试一次。
  if (!ok && dt < 0.3) {
    cli::note("SEEK_OPEN 在 %.2fs 就被拒绝 → 命令没有被接受，手指没有动作（%s）", dt,
              err.c_str());
    cli::note("清故障后自动重试一次 ...");
    if (ensureReadyForMotion(ctrl, "重试张开")) {
      ctrl.stop(&ignored);
      ctrl.settle(cfg.direction_settle_s);
      err.clear();
      t0 = hands::now_seconds();
      ok = ctrl.seekOpen(pc::kAllMotorMask, true, &err, wait_s);
      dt = hands::now_seconds() - t0;
      cli::note("重试结束（耗时 %.2fs）。", dt);
    }
  }

  refreshStatus(ctrl, 0.6);
  if (logger.isOpen()) logger.flushRow(hands::now_seconds());

  if (ok) {
    std::printf("  ✓ 三指已张开到机械限位（耗时 %.2fs）\n", dt);
  } else {
    std::printf("  ✗ 张开失败（耗时 %.2fs）：%s\n", dt, err.c_str());
    if (dt < 0.3) {
      cli::note("耗时极短 → 命令被固件拒绝，手指完全没动。看下面的「故障位」「上条结果」；");
      cli::note("  若故障位是 0x01/0x02/0x04（单路电机故障），多半是那一路霍尔线或被卡住；");
      cli::note("  若故障位是 0x40/0x80（同步/通信超时），按 s 重跑自检可清掉。");
    } else {
      cli::note("耗时接近等待窗 → 命令被接受，但 %.0fms 内没检测到霍尔边沿（没到位）。",
                static_cast<double>(cfg.seek_no_progress_ms));
      cli::note("  可能原因：机械卡在夹紧端 / 占空比不够 / 霍尔线松 / 被物体挡住；");
      cli::note("  手指可能已经张开一部分，用 p 看读数确认。");
    }
  }
  printTrioNow(ctrl);
  printStatus(ctrl);
  return ok;
}

// ============================== 交互动作：夹紧 ==============================
bool actGrip(hands::ClawController& ctrl, hands::ClawLogger& logger) {
  cli::section("夹紧手爪（GRIP，堵转后转 hold PWM 保压）");
  const hands::ClawConfig& cfg = ctrl.config();

  cli::note("流程：STOP 清 grip_active → 等 %.2fs 换向静默 → GRIP", cfg.direction_settle_s);
  if (!confirmNow(ctrl, "让三指夹紧")) {
    std::printf("  已取消。\n");
    return false;
  }

  std::string ignored;
  // ★ 张开的 seek 分支收尾是 IDLE 且 fault=0，但仍可能残留故障位；
  //   夹紧前同样先自查，避免 GRIP 被固件直接拒绝。
  if (!ensureReadyForMotion(ctrl, "夹紧")) return false;

  ctrl.stop(&ignored);
  ctrl.settle(cfg.direction_settle_s);

  double       t0 = hands::now_seconds();
  std::string  err;
  bool         ok = ctrl.grip(true, &err);
  double       dt = hands::now_seconds() - t0;

  // 与张开对称：「立刻被拒」说明命令没被接受，清故障后重试一次。
  if (!ok && dt < 0.3) {
    cli::note("GRIP 在 %.2fs 就被拒绝 → 命令没有被接受（%s）", dt, err.c_str());
    cli::note("清故障后自动重试一次 ...");
    if (ensureReadyForMotion(ctrl, "重试夹紧")) {
      ctrl.stop(&ignored);
      ctrl.settle(cfg.direction_settle_s);
      err.clear();
      t0 = hands::now_seconds();
      ok = ctrl.grip(true, &err);
      dt = hands::now_seconds() - t0;
      cli::note("重试结束（耗时 %.2fs）。", dt);
    }
  }

  refreshStatus(ctrl, 0.6);
  if (logger.isOpen()) logger.flushRow(hands::now_seconds());

  if (ok) {
    std::printf("  ✓ 已夹紧并进入保持（耗时 %.2fs，之后由 hold PWM 持续保压）\n", dt);
    cli::note("★ 固件此刻 grip_active=true，下次动作前本程序会自动先发 STOP。");
    cli::note("★ 保持期间电机会持续通电发热，不需要时请及时 q 退出或 c 之后 o 张开。");
  } else {
    std::printf("  ✗ 夹紧失败（耗时 %.2fs）：%s\n", dt, err.c_str());
  }
  printTrioNow(ctrl);
  printStatus(ctrl);
  return ok;
}

// ============================== 主循环 ==============================
void printMenu() {
  cli::rule();
  std::printf("  o = 张开手爪（SEEK_OPEN）        c = 夹紧手爪（GRIP）\n");
  std::printf("  p = 打印可读参数（含占空比）      s = 重跑开机自检\n");
  std::printf("  q = 退出（Ctrl+C / Ctrl+D 等效）\n");
  cli::rule();
}

int mainLoop(hands::ClawController& ctrl, hands::ClawLogger& logger) {
  printMenu();

  while (!hands::interrupted()) {
    if (logger.isOpen()) logger.flushRow(hands::now_seconds());

    std::string line;
    const LineState ls = waitLine(ctrl, "\n  请输入命令（o/c/p/s/q）后回车: ", &line);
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
    if (cmd == "o" || cmd == "open" || cmd == "张开") {
      actOpen(ctrl, logger);
    } else if (cmd == "c" || cmd == "close" || cmd == "grip" || cmd == "夹紧" ||
               cmd == "close_grip") {
      actGrip(ctrl, logger);
    } else if (cmd == "p" || cmd == "param" || cmd == "params" || cmd == "参数") {
      printReadableParams(ctrl);
    } else if (cmd == "s" || cmd == "selfcheck" || cmd == "selftest" || cmd == "自检") {
      runSelfCheck(ctrl);
    } else if (cmd == "h" || cmd == "help" || cmd == "?" || cmd == "菜单") {
      printMenu();
    } else {
      std::printf("  ✗ 未知指令 「%s」：只认 o / c / p / s / q（h 看菜单）\n", line.c_str());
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
    log_path = opt.log_path.empty() ? (cfg.log_dir + "/claw_demo.csv") : opt.log_path;
  }

  if (!live) {
    cli::section("演练模式：不会打开总线，也不会发任何帧");
    cli::note("真实运行时请加 --confirm（且不要加 --dry-run）。");
    cli::note("本程序会发送的命令：CLEAR_FAULT / SEEK_OPEN / GRIP / SET_ZERO / STOP");
    cli::note("日志路径：%s", log_path.empty() ? "（不写日志）" : log_path.c_str());
    cli::note("交互指令：o=张开  c=夹紧  p=打印参数  s=重跑自检  q=退出");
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
    mainLoop(ctrl, logger);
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
