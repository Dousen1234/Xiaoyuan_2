// =============================================================================
//  test_rotate.cpp  ——  功能 1：三指同速往复旋转（跑合）
//
//  一组手爪（3 个电机）同时以某速度持续旋转一段时间，
//  再以同样速度反向旋转同样时间，如此往复若干轮。
//
//  用法
//  ---------------------------------------------------------------------------
//    ./test_rotate --help                    # 查看全部参数
//    ./test_rotate --dry-run                 # 不碰硬件，只打印将要发的帧
//    ./test_rotate                           # 打印计划，不发帧
//    ./test_rotate --confirm                 # 真机运行
//    ./test_rotate --confirm --seconds 3 --cycles 2
//
//  运行前必须已经：
//    sudo ip link set can0 type can bitrate 1000000 && sudo ip link set can0 up
//  （本条由你在终端手动执行；本程序不会自己改总线状态。）
// =============================================================================
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "test_common.h"
namespace claw_test_rotate {

using hands::cli::CommonOptions;

namespace {

// #############################################################################
// #                   ★★★   需要你修改的变量都在这里   ★★★                    #
// #############################################################################

// ---- 0. 模式选择 -----------------------------------------------------------
//  kModeRunIn    : 用固件 RUN_IN 命令 → 真正无限制连续旋转，占空比由固件写死
//                  1000‰，所以 kRotateSpeedRpm **不生效**，只有 kRotateSeconds 生效。
//                  这是最接近"持续旋转一段时间"的实现。
//                  ★ RUN_IN 不参与固件的 15s 运动超时（claw_control.c:1040 提前
//                    return），也不需要位置反馈；只靠上位机每 500ms 喂心跳。
//  kModePosition : 用相对位移命令 → kRotateSpeedRpm 生效，但行程被固件限制在
//                  0..120°，所以只能"转过去再转回来"（摆幅 = 速度 × 时间，
//                  超 120° 会被截断）。
enum Mode { kModeRunIn, kModePosition };
constexpr Mode kMode = kModeRunIn;

// ---- 1. 核心参数（你主要改这两行）------------------------------------------
constexpr double kRotateSeconds  = 30.0;   // ★ 每个方向持续多少秒
constexpr double kRotateSpeedRpm = 8.0;    // ★ 旋转速度(rpm)，仅 position 模式生效
//  注意：合法区间是 4.0..17.0 rpm。旧版这里写 0.5，在 position 模式下一定会被
//  固件判 RANGE 拒绝 —— 已在此改成合法默认值。

// ---- 2. 往复次数与方向 -----------------------------------------------------
constexpr int kCycles     = 100;   // 正转→反转 算 1 轮，共做几轮
constexpr int kDirForward = 1;     // 第一段的原始 DIR 电平，0 或 1；第二段自动取反

// ---- 3. 通信参数 -----------------------------------------------------------
constexpr const char* kChannel   = "can0";  // 一块驱动板 = 一条总线
constexpr uint16_t    kBaseId    = 11;      // 固件默认 11；改过 ID 的手爪填实际基地址
constexpr uint8_t     kMotorMask = 0x2;     // 7 = 三个电机全动；1/2/4 只动单个
//  当前只接了 M2 一个电机，所以用 2。注意：mask 必须只包含**真正接着电机**的通道，
//  否则那些悬空通道的霍尔读到 0x07（非法），固件会立刻 latch fault 并拒绝启动。

// ---- 4. 安全限制 -----------------------------------------------------------
constexpr double kMaxTotalSecondsDefault = 30000.0;  // 累计运动时间硬上限，防止误改参数跑飞

// #############################################################################
// #                       ★★★   以下一般不用改   ★★★                         #
// #############################################################################

constexpr double kSegmentTimeoutMargin = 3.0;    // position 模式等到位时额外给的余量(秒)
constexpr double kMaxTravelDeg         = 120.0;  // 固件 CLAW_MAX_TARGET_MDEG

struct Plan {
  Mode        mode        = kMode;
  double      seconds     = kRotateSeconds;
  double      speed_rpm   = kRotateSpeedRpm;
  int         cycles      = kCycles;
  int         dir_forward = kDirForward;
  int         dir_reverse = 1 - kDirForward;
  uint8_t     motor_mask  = kMotorMask;
  uint16_t    base_id     = kBaseId;
  std::string channel     = kChannel;
  int         group       = 1;
  double      max_total_s = kMaxTotalSecondsDefault;  ///< 累计运动时间硬上限

  // position 模式才有意义
  double angle_deg           = 0.0;  ///< 速度 × 时间 算出来的名义摆幅
  double effective_angle_deg = 0.0;  ///< 被 120° 截断后的真实摆幅
  bool   angle_clipped       = false;

  double total_motion_seconds() const { return seconds * 2.0 * cycles; }
};

/// 校验并补全派生字段。代码里的常量值和命令行覆盖值都走这里，保证规则只有一份。
void validateAndFill(Plan& plan) {
  if (plan.seconds <= 0.0) throw std::invalid_argument("每段时长必须大于 0");
  if (plan.cycles <= 0) throw std::invalid_argument("往复轮数必须大于 0");
  if (plan.dir_forward != 0 && plan.dir_forward != 1)
    throw std::invalid_argument("正向 DIR 只能是 0 或 1");
  if (plan.motor_mask == 0 || plan.motor_mask > posctrl::kAllMotorMask)
    throw std::invalid_argument("电机掩码只能在 1..7");
  if (plan.base_id < hands::cli::kBaseIdMin || plan.base_id > hands::cli::kBaseIdMax)
    throw std::invalid_argument("CAN 基地址必须在 " + std::to_string(hands::cli::kBaseIdMin) +
                                ".." + std::to_string(hands::cli::kBaseIdMax));

  plan.dir_reverse = 1 - plan.dir_forward;

  if (plan.total_motion_seconds() > plan.max_total_s)
    throw std::invalid_argument(
        hands2can::sfmt("累计运动时间 %.1fs 超过安全上限 %.0fs，请减小时长或轮数",
                        plan.total_motion_seconds(), plan.max_total_s));

  if (plan.mode == kModeRunIn) {
    plan.angle_deg           = 0.0;
    plan.effective_angle_deg = 0.0;
    plan.angle_clipped       = false;
    return;
  }

  if (plan.speed_rpm < posctrl::kMinSpeedRpm || plan.speed_rpm > posctrl::kMaxSpeedRpm)
    throw std::invalid_argument(
        hands2can::sfmt("position 模式下速度必须落在 %.1f..%.1f rpm，当前 %.2f",
                        posctrl::kMinSpeedRpm, posctrl::kMaxSpeedRpm, plan.speed_rpm));
  if (!posctrl::firmware_supported_mask(plan.motor_mask))
    throw std::invalid_argument(
        hands2can::sfmt("position 模式不支持掩码 0x%02X —— 固件只认三路(0x07)或单路",
                        plan.motor_mask));
  if (!posctrl::firmware_supported_mask(plan.motor_mask) &&
      posctrl::mask_motor_count(plan.motor_mask) > 1)
    throw std::invalid_argument("position 模式的多路组合会被拆成顺序执行，摆幅不再同步");

  // 摆幅 = 速度(rpm) × 时间(min) × 360(°/圈) ÷ 60 = rpm × 6 × 秒
  plan.angle_deg           = plan.speed_rpm * 6.0 * plan.seconds;
  plan.effective_angle_deg = std::min(plan.angle_deg, kMaxTravelDeg);
  plan.angle_clipped       = plan.angle_deg > kMaxTravelDeg + 1e-9;
}

// ============================ 计划打印 ============================
void printPlan(const Plan& p) {
  hands::cli::section("执行计划");
  std::printf("  CAN 通道        : %s\n", p.channel.c_str());
  std::printf("  基址 / group    : %u / %d\n", p.base_id, p.group);
  std::printf("  模式            : %s\n",
              p.mode == kModeRunIn ? "run_in（固件 1000‰ 连续转）" : "position（相对位移）");
  std::printf("  电机掩码        : %s（0x%02X）\n", posctrl::mask_text(p.motor_mask).c_str(),
              p.motor_mask);
  std::printf("  每段时长        : %.2fs\n", p.seconds);
  if (p.mode == kModeRunIn) {
    std::printf("  旋转速度        : 固件写死 1000‰（kRotateSpeedRpm 不生效）\n");
  } else {
    std::printf("  旋转速度        : %.2f rpm（合法 %.1f..%.1f）\n", p.speed_rpm,
                posctrl::kMinSpeedRpm, posctrl::kMaxSpeedRpm);
    std::printf("  名义摆幅        : %.1f°\n", p.angle_deg);
    if (p.angle_clipped)
      std::printf("  ⚠ 实际摆幅      : %.1f°（被固件 %.0f° 截断）\n", p.effective_angle_deg,
                  kMaxTravelDeg);
    else
      std::printf("  实际摆幅        : %.1f°\n", p.effective_angle_deg);
  }
  std::printf("  往复轮数        : %d（每轮 正向→反向）\n", p.cycles);
  std::printf("  DIR 电平        : 正向=%d  反向=%d\n", p.dir_forward, p.dir_reverse);
  std::printf("  累计运动时间    : %.1fs（上限 %.0fs）\n", p.total_motion_seconds(),
              p.max_total_s);
  hands::cli::note("RUN_IN 不受固件 15s 运动超时约束，只靠上位机每 500ms 喂心跳。");
}

// ============================ DRY RUN ============================
int dryRun(const Plan& p) {
  std::printf("\n---------- DRY RUN：以下是将要发送的帧（不打开 CAN 总线）----------\n");
  uint8_t seq = 0;

  if (p.mode == kModeRunIn) {
    for (int cycle = 1; cycle <= p.cycles; ++cycle) {
      for (int pass = 0; pass < 2; ++pass) {
        const char* label     = (pass == 0) ? "正向" : "反向";
        const int   direction = (pass == 0) ? p.dir_forward : p.dir_reverse;
        const auto  f = hands2can::encode_run_in(++seq, static_cast<uint8_t>(direction),
                                                 p.motor_mask);
        std::printf("  第%d轮 %s RUN_IN  id=0x%03X data=[%s]  保持 %.2fs\n", cycle, label,
                    p.base_id, hands2can::to_hex(f.data(), f.size()).c_str(), p.seconds);
        if (cycle == 1 && pass == 0)
          std::printf("                   ↓ 期间每 200ms 发一次 HEARTBEAT（固件看门狗 500ms）\n");
      }
      std::printf("                   → 每段之间停机并静默 %.2fs\n",
                  hands::ClawConfig::forGroup(p.group).direction_settle_s);
      if (cycle == 2) {
        std::printf("  ...（剩余 %d 轮略，格式相同）\n", p.cycles - 2);
        break;
      }
    }
  } else {
    for (int cycle = 1; cycle <= p.cycles; ++cycle) {
      for (int pass = 0; pass < 2; ++pass) {
        const char* label = (pass == 0) ? "正向" : "反向";
        const double sign = (pass == 0) ? +1.0 : -1.0;
        const auto   f    = hands2can::encode_command(
            ++seq, hands2can::Opcode::SetTarget, hands2can::kFlagRelative,
            static_cast<int16_t>(std::lround(sign * p.effective_angle_deg * 100.0)),
            static_cast<uint8_t>(std::lround(p.speed_rpm * 10.0)));
        std::printf("  第%d轮 %s 相对位移 id=0x%03X data=[%s]  %+.1f°\n", cycle, label,
                    p.base_id, hands2can::to_hex(f.data(), f.size()).c_str(),
                    sign * p.effective_angle_deg);
      }
      if (cycle == 2) {
        std::printf("  ...（剩余 %d 轮略，格式相同）\n", p.cycles - 2);
        break;
      }
    }
  }
  std::printf("---------- DRY RUN 结束，未发送任何数据 ----------\n");
  return 0;
}

// ============================ 动作 ============================
/// RUN_IN 一段。控制器内部负责心跳续期与固件故障监视。
bool runSegmentRunIn(hands::ClawController& ctrl, const Plan& p, int direction,
                     const char* label) {
  std::printf("  → %s：RUN_IN 1000‰，DIR=%d，持续 %.2fs\n", label, direction, p.seconds);
  std::fflush(stdout);
  std::string error;
  if (!ctrl.runIn(direction, p.motor_mask, p.seconds, true, &error)) {
    std::fprintf(stderr, "    ✗ %s\n", error.c_str());
    return false;
  }
  std::printf("    %s结束，已发 STOP\n", label);
  return true;
}

/// 相对位移一段。等到位 / 堵转 / 超时由控制器判定。
bool runSegmentPosition(hands::ClawController& ctrl, const Plan& p, int direction,
                        const char* label) {
  const double angle = p.effective_angle_deg * (direction == p.dir_forward ? 1.0 : -1.0);
  std::printf("  → %s：相对位移 %+.1f° @ %.1f rpm\n", label, angle, p.speed_rpm);
  std::fflush(stdout);

  const auto outcome = ctrl.moveRelative(angle, p.motor_mask, p.speed_rpm, true, nullptr);
  std::printf("    %s：%s", label, outcome.kind_name());
  if (!outcome.detail.empty()) std::printf("（%s）", outcome.detail.c_str());
  std::printf("  用时 %.2fs\n", outcome.elapsed_s);
  return outcome.kind == hands::MoveOutcome::Kind::Reached;
}

// ============================ 命令行 ============================
void usage(const char* prog) {
  std::printf(
      "三指同速往复旋转（跑合）——  功能 1\n"
      "\n"
      "用法: %s [选项]\n"
      "\n"
      "  -h, --help            显示本帮助\n"
      "      --mode MODE       run_in（默认）| position\n"
      "                          run_in   : 固件 1000‰ 连续转，只有 --seconds 生效\n"
      "                          position : 相对位移，--speed 生效但行程受 0..120° 限制\n"
      "      --seconds S       每段持续秒数（默认 %.1f）\n"
      "      --speed RPM       仅 position 模式生效，合法 %.1f..%.1f（默认 %.1f）\n"
      "      --cycles N        往复轮数（默认 %d；正向+反向算 1 轮）\n"
      "      --dir-fwd N       第一段的 DIR 电平 0/1（默认 %d）\n"
      "      --motors COMB     电机组合（默认 2），写法 1 / 12 / 123 / 1,2\n"
      "                        ★ 只填真正接着电机的通道，否则悬空霍尔读到 0x07 会锁故障\n"
      "      --max-total S     累计运动时间硬上限（默认 %.0f 秒）\n"
      "      --confirm         确认驱动电机（不加只打印计划）\n"
      "      --dry-run         不打开总线，只打印要发的帧\n"
      "\n"
      "公共选项：--channel NAME / --base ID / --group 1..4\n"
      "\n"
      "★ 旧版源码里 kRotateSpeedRpm = 0.5 不在合法区间 4..17，position 模式必被拒；\n"
      "  本版默认改为 8.0。\n"
      "\n"
      "运行前必须已手动执行：\n"
      "  sudo ip link set can0 type can bitrate 1000000 && sudo ip link set can0 up\n"
      "\n"
      "安全：500ms 内某个仍在被驱动的电机霍尔码无有效变化 → 立即发 STOP 断电。\n",
      prog, kRotateSeconds, posctrl::kMinSpeedRpm, posctrl::kMaxSpeedRpm, kRotateSpeedRpm,
      kCycles, kDirForward, kMaxTotalSecondsDefault);
}

Plan parseArgs(int argc, char** argv, CommonOptions* common) {
  Plan plan;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (hands::cli::handleCommon(arg, argc, argv, &i, common)) continue;
    if (arg == "--mode") {
      const std::string v = argv[++i];
      if (v == "run_in" || v == "runin" || v == "run-in") plan.mode = kModeRunIn;
      else if (v == "position" || v == "pos") plan.mode = kModePosition;
      else throw std::invalid_argument("--mode 只能是 run_in 或 position");
    } else if (arg == "--seconds") {
      plan.seconds = hands::cli::parseDouble(argv[++i], "--seconds");
    } else if (arg == "--speed") {
      plan.speed_rpm = hands::cli::parseDouble(argv[++i], "--speed");
    } else if (arg == "--cycles") {
      const long v = hands::cli::parseLong(argv[++i], "--cycles");
      if (v <= 0 || v > 100000) throw std::invalid_argument("--cycles 必须 1..100000");
      plan.cycles = static_cast<int>(v);
    } else if (arg == "--dir-fwd") {
      const long v = hands::cli::parseLong(argv[++i], "--dir-fwd");
      if (v != 0 && v != 1) throw std::invalid_argument("--dir-fwd 只能是 0 或 1");
      plan.dir_forward = static_cast<int>(v);
    } else if (arg == "--motors") {
      plan.motor_mask = posctrl::parse_motor_mask(argv[++i]);
    } else if (arg == "--max-total") {
      plan.max_total_s = hands::cli::parseDouble(argv[++i], "--max-total");
      if (plan.max_total_s <= 0.0) throw std::invalid_argument("--max-total 必须大于 0");
    } else {
      throw std::invalid_argument("未知选项: " + arg + "（--help 看用法）");
    }
  }
  plan.channel = common->channel;
  plan.base_id = static_cast<uint16_t>(common->base_id);
  plan.group   = common->group;
  if (plan.mode == kModeRunIn && std::fabs(plan.speed_rpm - kRotateSpeedRpm) > 1e-9)
    std::printf("注：run_in 模式下 --speed 不生效（固件写死 1000‰）。\n");
  validateAndFill(plan);
  return plan;
}

int run(const Plan& p) {
  printPlan(p);

  hands::ClawConfig cfg = hands::ClawConfig::forGroup(p.group);
  cfg.can_channel   = p.channel;
  cfg.base_id       = p.base_id;
  cfg.profile_group = p.group;

  hands::ClawController ctrl(cfg);
  std::string error;
  if (!ctrl.open(&error)) {
    std::fprintf(stderr, "✗ 打不开 %s：%s\n", cfg.can_channel.c_str(), error.c_str());
    return 1;
  }

  // ---- 1. 清故障，确保从干净的 IDLE 起步 ----
  std::printf("\n[1/3] 清故障并确认固件在线 ...\n");
  if (!ctrl.clearFault(&error))
    std::printf("      ⚠ 清故障未确认：%s（继续）\n", error.c_str());
  else
    std::printf("      OK\n");
  ctrl.settle();

  // ---- 2. 往复旋转 ----
  std::printf("\n[2/3] 开始往复旋转，共 %d 轮\n", p.cycles);
  const double motion_started = hands::now_seconds();
  bool         ok             = true;

  for (int cycle = 1; cycle <= p.cycles; ++cycle) {
    if (hands::interrupted()) { std::printf("\n用户中断。\n"); break; }
    std::printf("\n--- 第 %d/%d 轮 ---\n", cycle, p.cycles);

    if (p.mode == kModeRunIn) {
      if (!runSegmentRunIn(ctrl, p, p.dir_forward, "正向")) { ok = false; break; }
      ctrl.settle();
      if (!runSegmentRunIn(ctrl, p, p.dir_reverse, "反向")) { ok = false; break; }
      ctrl.settle();
    } else {
      if (!runSegmentPosition(ctrl, p, p.dir_forward, "正向")) { ok = false; break; }
      ctrl.settle();
      if (!runSegmentPosition(ctrl, p, p.dir_reverse, "反向")) { ok = false; break; }
      ctrl.settle();
    }

    const double spent = hands::now_seconds() - motion_started;
    if (spent > p.max_total_s) {
      std::fprintf(stderr, "  ⚠ 累计运行 %.1fs 已达上限，提前结束\n", spent);
      break;
    }
  }

  // ---- 3. 收尾 ----
  std::printf("\n[3/3] 停机\n");
  if (ctrl.stop(&error)) std::printf("      OK\n");
  else std::printf("      ⚠ %s\n", error.c_str());

  const auto st = ctrl.lastStatus();
  if (st) {
    std::printf("      状态=%s 故障位=0x%02X\n", hands2can::state_name(st->state),
                st->fault_mask);
    if (st->fault_mask != 0) {
      std::fprintf(stderr, "      ⚠ %s\n", hands2can::fault_text(st->fault_mask).c_str());
      ok = false;
    }
  }

  ctrl.close();
  return ok ? 0 : 3;
}

}  // namespace

int run_cli(int argc, char** argv) {
  hands::install_interrupt_handler();
  try {
    CommonOptions common;
    common.channel  = kChannel;
    common.base_id  = kBaseId;
    common.help     = false;
    const Plan plan = parseArgs(argc, argv, &common);
    if (common.help) { usage(argv[0]); return 0; }
    hands::cli::printSafetyFooter();
    if (common.dry_run) return dryRun(plan);
    if (!common.confirm) {
      std::printf("\n只打印计划，不发帧。确认要动电机请加 --confirm。\n");
      return 0;
    }
    return run(plan);
  } catch (const std::exception& exc) {
    std::fprintf(stderr, "参数错误：%s\n", exc.what());
    return 64;
  }
}

}  // namespace claw_test_rotate
