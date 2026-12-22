// =============================================================================
//  test_jog.cpp  ——  模式 4：点动（单次短脉冲）
//
//  固件行为（claw_control.c start_jog）：
//    - 单次脉冲，200ms 后自动断电，最多走 CLAW_JOG_MAX_COUNTS = 10 个霍尔计数
//      （10 × 0.095466° ≈ 0.95°）
//    - group 2 + M2 + dir=0 时上限放宽到 30 个计数（CLAW_JOG_M6_DIR0_MAX_COUNTS）
//    - 固定占空比 CLAW_JOG_DUTY_PERMILLE = 200‰，速度参数只用来放电机编号
//    - 发命令后 300ms 内的点动/霍尔边沿会让固件回 BUSY
//
//  为什么单独有点动：位置模式的 PID 需要时间建立，点动是唯一能"几乎不动"
//  地验证「使能是否有效、方向是否正确、霍尔是否跳变」的手段。
//
//  用法: ./test_jog [选项]
// =============================================================================
#include <cstdio>
#include <cstring>
#include <string>

#include "test_common.h"
namespace claw_test_jog {

namespace {

using hands::cli::CommonOptions;

struct Options {
  CommonOptions common;
  int           motor     = 2;    ///< 1..3，默认与旧脚本一致取 M2
  int           direction = 1;    ///< 0 = DIR 低, 1 = DIR 高
  int           repeat    = 1;    ///< 连做几次，每次之间等静默期
};

void usage(const char* prog) {
  std::printf(
      "手爪点动（模式 4 / JOG）—— 单次短脉冲，最多约 0.95°\n"
      "\n"
      "用法: %s [选项]\n"
      "\n"
      "  -h, --help            显示本帮助\n"
      "      --motor 1|2|3     点动哪一路（默认 2）\n"
      "      --dir 0|1         方向电平（默认 1）\n"
      "      --repeat N        连续点动 N 次，每次之间自动等 350ms 静默期（默认 1，上限 20）\n"
      "\n"
      "公共选项：--channel NAME / --base ID / --group 1..4 / --zeroed\n"
      "          --confirm      确认驱动电机（不加只打印计划）\n"
      "          --dry-run      不打开总线\n"
      "\n"
      "★ 固件约束\n"
      "  - 固定占空比 200‰（不管 --speed）\n"
      "  - 单次最多 10 个霍尔计数 ≈ 0.95°；group2+M2+dir0 时 30 个 ≈ 2.86°\n"
      "  - 上一条点动结束后 300ms 内再发会回 BUSY，所以 --repeat 会自动等\n"
      "  - FAULT / MOVING 状态下固件直接拒绝\n",
      prog);
}

Options parseArgs(int argc, char** argv) {
  Options opt;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (hands::cli::handleCommon(arg, argc, argv, &i, &opt.common)) continue;
    if (arg == "--motor") {
      const long v = hands::cli::parseLong(argv[++i], "--motor");
      if (v < 1 || v > 3) throw std::invalid_argument("--motor 必须 1..3");
      opt.motor = static_cast<int>(v);
    } else if (arg == "--dir") {
      const long v = hands::cli::parseLong(argv[++i], "--dir");
      if (v != 0 && v != 1) throw std::invalid_argument("--dir 只能是 0 或 1");
      opt.direction = static_cast<int>(v);
    } else if (arg == "--repeat") {
      const long v = hands::cli::parseLong(argv[++i], "--repeat");
      if (v < 1 || v > 20) throw std::invalid_argument("--repeat 必须 1..20");
      opt.repeat = static_cast<int>(v);
    } else {
      throw std::invalid_argument("未知选项: " + arg + "（--help 看用法）");
    }
  }
  return opt;
}

void printOptions(const Options& opt) {
  hands::cli::section("执行计划");
  hands::cli::printCommon(opt.common);
  std::printf("  点动电机      : M%d\n", opt.motor);
  std::printf("  方向电平      : %d\n", opt.direction);
  std::printf("  次数          : %d\n", opt.repeat);
  const long cap = (opt.common.group == 2 && opt.motor == 2 && opt.direction == 0) ? 30 : 10;
  std::printf("  单次计数上限  : %ld 个霍尔计数  ≈ %.2f°（固件侧）\n",
              cap, static_cast<double>(cap) * posctrl::kDegPerHallCount);
  std::printf("  占空比        : 200‰（固件常量，不随 --speed 变）\n");
}

int dryRun(const Options& opt) {
  std::printf("\n---------- DRY RUN：以下是将要发送的帧（不打开 CAN 总线）----------\n");
  for (int n = 1; n <= opt.repeat; ++n) {
    const auto frame = hands2can::encode_command(
        static_cast<uint8_t>(n), hands2can::Opcode::Jog,
        static_cast<uint8_t>(opt.direction), 0,
        static_cast<uint8_t>(opt.motor));
    std::printf("  [%d] ID=0x%03X opcode=JOG(0x09) dir=%d motor=M%d  %s\n", n,
                opt.common.base_id,
                opt.direction, opt.motor,
                hands2can::to_hex(frame.data(), frame.size()).c_str());
  }
  std::printf("\n  提示：点动固定 200‰ 占空比、200ms 后自动断电。\n");
  return 0;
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

  int rc = 0;
  try {
    hands::cli::section("启动自检");
    if (!ctrl.preflight(static_cast<uint8_t>(posctrl::motor_mask_of(opt.motor)), &error)) {
      std::fprintf(stderr, "✗ 自检失败：%s\n", error.c_str());
      ctrl.close();
      return 3;
    }

    hands::cli::section("点动");
    for (int n = 1; n <= opt.repeat; ++n) {
      hands::cli::throwIfInterrupted();
      std::printf("\n--- 第 %d/%d 次 ---\n", n, opt.repeat);
      if (!ctrl.jog(opt.motor, opt.direction, true, &error)) {
        std::fprintf(stderr, "✗ 第 %d 次点动失败：%s\n", n, error.c_str());
        rc = 3;
        break;
      }
      std::printf("  ✓ 已下发并完成\n");
      // 固件要求点动结束后 300ms 内无同通道霍尔边沿，留 350ms 余量
      ctrl.settle(0.35);
    }
  } catch (const std::exception& exc) {
    std::fprintf(stderr, "✗ %s\n", exc.what());
    rc = 2;
  }

  std::printf("\n停机 ... ");
  std::fflush(stdout);
  if (ctrl.stop(&error)) {
    std::printf("OK\n");
  } else {
    std::printf("（%s）\n", error.c_str());
  }
  ctrl.close();
  return rc;
}

}  // namespace

int run_cli(int argc, char** argv) {
  hands::install_interrupt_handler();
  try {
    const Options opt = parseArgs(argc, argv);
    if (opt.common.help) {
      usage(argv[0]);
      return 0;
    }
    printOptions(opt);
    hands::cli::printSafetyFooter();
    if (opt.common.dry_run) return dryRun(opt);
    if (!opt.common.confirm) {
      std::printf("\n只打印计划，不发帧。确认要动电机请加 --confirm。\n");
      return 0;
    }
    return run(opt);
  } catch (const std::exception& exc) {
    std::fprintf(stderr, "参数错误：%s\n", exc.what());
    return 64;
  }
}

}  // namespace claw_test_jog
