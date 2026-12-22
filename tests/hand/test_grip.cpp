// =============================================================================
//  test_grip.cpp  ——  模式 6：夹持（PWM 递增 + 堵转保持）
//
//  固件行为（claw_control.c start_seek_open 的 GRIP 分支）：
//    - 与 SEEK_OPEN 共用同一段代码，唯一区别是方向：GRIP **正转**（DIR 高），
//      SEEK_OPEN 反转（DIR 低）
//    - 占空比取 grip_duty[电机]（M1/M2/M3 均 950‰）
//    - 500ms 内该路霍尔码无变化 → 判定夹住，切到 hold_duty[电机]（950‰）保持
//    - 5000ms 总超时保护
//    - GRIP 命令 [6] 字节必须是 0（不接受单路），一次夹三路
//
//  ★ 与位置控制的区别：夹持不用位置目标，靠机械堵转判定完成，
//    所以夹持力由占空比决定，跟 PID 参数（kp/ki/kd）无关。
//
//  用法: ./test_grip [选项]
// =============================================================================
#include <cstdio>
#include <cstring>
#include <string>

#include "test_common.h"
namespace claw_test_grip {

namespace {

using hands::cli::CommonOptions;

struct Options {
  CommonOptions common;
  int           hold_s = 2;   ///< 夹住后保持多久再退出（0 = 立即松）
};

void usage(const char* prog) {
  std::printf(
      "夹持（模式 6 / GRIP）—— PWM 递增夹住并保持\n"
      "\n"
      "用法: %s [选项]\n"
      "\n"
      "  -h, --help            显示本帮助\n"
      "      --hold SEC        夹住后保持多少秒再松（默认 2，0..60）\n"
      "                        ★ 0 表示一夹住就立即发 STOP 松开\n"
      "\n"
      "公共选项：--channel NAME / --base ID / --group 1..4 / --zeroed\n"
      "          --confirm / --dry-run\n"
      "\n"
      "★ 固件约束\n"
      "  - GRIP 一次夹三路，[6] 字节必须为 0，不能只夹一路\n"
      "  - 占空比按电机固定：M1 900‰ / M2 965‰ / M3 900‰（不随 group 变）\n"
      "  - 夹住后切 hold_duty=950‰ 保持；保持期间每 1s 有一次 20ms 的 CLD 重置脉冲\n"
      "  - 500ms 无霍尔变化 = 夹住；5000ms 总超时\n"
      "\n"
      "★ 安全\n"
      "  - 夹持会持续输出力矩，手指之间不要放东西\n"
      "  - Ctrl+C 会立刻发 STOP 断电\n",
      prog);
}

Options parseArgs(int argc, char** argv) {
  Options opt;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (hands::cli::handleCommon(arg, argc, argv, &i, &opt.common)) continue;
    if (arg == "--hold") {
      const long v = hands::cli::parseLong(argv[++i], "--hold");
      if (v < 0 || v > 60) throw std::invalid_argument("--hold 必须 0..60");
      opt.hold_s = static_cast<int>(v);
    } else {
      throw std::invalid_argument("未知选项: " + arg + "（--help 看用法）");
    }
  }
  return opt;
}

void printOptions(const Options& opt) {
  hands::cli::section("执行计划");
  hands::cli::printCommon(opt.common);
  const auto cfg = hands::ClawConfig::forGroup(opt.common.group);
  std::printf("  夹持电机      : 三路一起（GRIP 命令没有单路形式）\n");
  std::printf("  夹持占空比    : M1 %d‰ / M2 %d‰ / M3 %d‰\n",
              cfg.grip_duty[0], cfg.grip_duty[1], cfg.grip_duty[2]);
  std::printf("  保持占空比    : M1 %d‰ / M2 %d‰ / M3 %d‰\n",
              cfg.hold_duty[0], cfg.hold_duty[1], cfg.hold_duty[2]);
  std::printf("  保持时长      : %ds%s\n", opt.hold_s,
              opt.hold_s == 0 ? "（夹住即松）" : "");
}

int dryRun(const Options& opt) {
  std::printf("\n---------- DRY RUN：以下是将要发送的帧（不打开 CAN 总线）----------\n");
  const auto grip = hands2can::encode_command(1, hands2can::Opcode::Grip, 0, 0, 0);
  std::printf("  [1] ID=0x%03X opcode=GRIP(0x0D) [6]=0  %s\n", opt.common.base_id,
              hands2can::to_hex(grip.data(), grip.size()).c_str());
  if (opt.hold_s > 0) {
    const auto stop = hands2can::encode_command(2, hands2can::Opcode::Stop, 0, 0, 0);
    std::printf("  [2] ID=0x%03X opcode=STOP(0x02)  （%ds 后松手）  %s\n",
                opt.common.base_id, opt.hold_s,
                hands2can::to_hex(stop.data(), stop.size()).c_str());
  }
  std::printf("\n  ★ 夹持不使用位置目标，靠 500ms 无霍尔变化判定夹住。\n");
  std::printf("    夹持力由占空比决定，与 PID 的 kp/ki/kd 无关。\n");
  return 0;
}

int run(const Options& opt) {
  hands::ClawConfig cfg = hands::ClawConfig::forGroup(opt.common.group);
  cfg.can_channel   = opt.common.channel;
  cfg.base_id       = static_cast<uint16_t>(opt.common.base_id);
  cfg.profile_group = opt.common.group;

  hands::ClawController ctrl(cfg);
  ctrl.setZeroed(opt.common.zeroed);
  std::string error;
  if (!ctrl.open(&error)) {
    std::fprintf(stderr, "✗ 打不开 %s：%s\n", cfg.can_channel.c_str(), error.c_str());
    return 1;
  }

  int rc = 0;
  try {
    hands::cli::section("启动自检");
    if (!ctrl.preflight(0x07, &error)) {
      std::fprintf(stderr, "✗ 自检失败：%s\n", error.c_str());
      ctrl.close();
      return 3;
    }

    hands::cli::section("夹持");
    if (!ctrl.grip(true, &error)) {
      std::fprintf(stderr, "✗ 夹持失败：%s\n", error.c_str());
      rc = 3;
    } else if (opt.hold_s > 0) {
      std::printf("\n保持 %ds（期间固件每 1s 有一次 20ms 的 CLD 重置脉冲）...\n",
                  opt.hold_s);
      std::fflush(stdout);
      if (!ctrl.monitor(static_cast<double>(opt.hold_s), nullptr, &error))
        std::fprintf(stderr, "  ⚠ 保持期间读取异常：%s\n", error.c_str());
      std::printf("  ✓ 保持结束\n");
    }
  } catch (const std::exception& exc) {
    std::fprintf(stderr, "✗ %s\n", exc.what());
    rc = 2;
  }

  std::printf("\n松开（STOP）... ");
  std::fflush(stdout);
  if (ctrl.stop(&error)) std::printf("OK\n");
  else std::printf("（%s）\n", error.c_str());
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

}  // namespace claw_test_grip
