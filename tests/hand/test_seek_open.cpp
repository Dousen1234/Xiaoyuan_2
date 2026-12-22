// =============================================================================
//  test_seek_open.cpp  ——  模式 5：找张开端（撞机械限位）
//
//  固件行为（claw_control.c start_seek_open）：
//    - 逐路连续反转（DIR 低），占空比取 seek_duty[电机]（M1/M2/M3 均 1000‰）
//    - 500ms 内该路霍尔码无变化 → 判定顶到限位，单独给这一路断电
//    - 5000ms 总超时保护
//    - 事后 state 回到 Idle/Hold，不自动设零
//
//  ★ 为什么不自动设零：固件 SET_ZERO 是「一次清三路」，三路必须都顶到限位
//    才能标零。只找开一路就标零会把另外两路的当前位置当成 0°，
//    整个行程限幅随之错位。所以本程序只在三路都找开之后才提示可以标零。
//
//  用法: ./test_seek_open [选项]
// =============================================================================
#include <cstdio>
#include <cstring>
#include <string>

#include "test_common.h"
namespace claw_test_seek_open {

namespace {

using hands::cli::CommonOptions;

struct Options {
  CommonOptions common;
  uint8_t       motor_mask = 0x07;   ///< 默认三路一起找开
  int           timeout_s  = 8;      ///< 上位机侧等待上限（拆帧时每路各一份）
  bool          then_zero  = false;  ///< 三路找开后接着发 SET_ZERO
};

void usage(const char* prog) {
  std::printf(
      "找张开端（模式 5 / SEEK_OPEN）—— 连续反转撞机械限位\n"
      "\n"
      "用法: %s [选项]\n"
      "\n"
      "  -h, --help            显示本帮助\n"
      "      --motors COMB     要一起找开的电机组合（默认 123）\n"
      "                        COMB 写法：1 / 2 / 3 / 12 / 13 / 23 / 123，也接受 1,2 或 1+2\n"
      "                        123 走一条 [6]=0 的帧，固件同一控制周期给三路通电 → 三指同步张开；\n"
      "                        两路组合没有单帧编码，才会拆成两条命令顺序执行。\n"
      "      --timeout SEC     上位机等待上限（默认 8s；固件 500ms 无进展就断电，5s 兜底）\n"
      "                        123 只等一次；两路组合拆帧时**每一路**各自套用这个上限\n"
      "      --set-zero        找开成功后接着发一次 SET_ZERO（把这里定义为 0°）\n"
      "                        ★ 三路必须全部找开，否则行程限幅会错位\n"
      "\n"
      "公共选项：--channel NAME / --base ID / --group 1..4 / --zeroed\n"
      "          --confirm / --dry-run\n"
      "\n"
      "★ 安全\n"
      "  - 会真的撞机械限位，声音和电流都比平时大，属正常\n"
      "  - 500ms 无霍尔变化就断电，不会长时间堵着\n"
      "  - 找开后位置在限位上，此时才能 SET_ZERO\n"
      "  - ★ 固件零点只存 RAM，掉电即失效，每次上电都要重做一次\n",
      prog);
}

Options parseArgs(int argc, char** argv) {
  Options opt;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (hands::cli::handleCommon(arg, argc, argv, &i, &opt.common)) continue;
    if (arg == "--motors") {
      opt.motor_mask = posctrl::parse_motor_mask(argv[++i]);
    } else if (arg == "--timeout") {
      const long v = hands::cli::parseLong(argv[++i], "--timeout");
      if (v < 1 || v > 30) throw std::invalid_argument("--timeout 必须 1..30");
      opt.timeout_s = static_cast<int>(v);
    } else if (arg == "--set-zero") {
      opt.then_zero = true;
    } else {
      throw std::invalid_argument("未知选项: " + arg + "（--help 看用法）");
    }
  }
  return opt;
}

void printOptions(const Options& opt) {
  hands::cli::section("执行计划");
  hands::cli::printCommon(opt.common);
  std::printf("  电机组合      : %s（0x%02X）\n",
              posctrl::mask_text(opt.motor_mask).c_str(), opt.motor_mask);
  const auto parts = posctrl::split_move_masks(opt.motor_mask);
  if (parts.size() > 1) {
    std::printf("  固件拆帧      : %zu 条顺序执行（固件没有两路单帧）\n", parts.size());
    for (size_t k = 0; k < parts.size(); ++k)
      std::printf("                  第 %zu 条: %s\n", k + 1,
                  posctrl::mask_text(parts[k]).c_str());
  }
  std::printf("  等待上限      : %ds%s（固件 500ms 无进展就断电，5s 兜底）\n", opt.timeout_s,
              parts.size() > 1 ? " / 每路" : "");
  std::printf("  事后标零      : %s\n", opt.then_zero ? "是（--set-zero）" : "否");
}

int dryRun(const Options& opt) {
  std::printf("\n---------- DRY RUN：以下是将要发送的帧（不打开 CAN 总线）----------\n");
  const auto parts = posctrl::split_move_masks(opt.motor_mask);
  uint8_t    seq   = 0;
  for (size_t k = 0; k < parts.size(); ++k) {
    // SEEK_OPEN 的 [6] 字节：单路写电机编号 1..3，三路写 0
    uint8_t motor_code = 0;
    if (parts[k] == 0x01) motor_code = 1;
    if (parts[k] == 0x02) motor_code = 2;
    if (parts[k] == 0x04) motor_code = 3;
    const auto frame = hands2can::encode_command(++seq, hands2can::Opcode::SeekOpen,
                                                 0, 0, motor_code);
    std::printf("  [%zu] ID=0x%03X opcode=SEEK_OPEN(0x0A) mask=0x%02X motor_code=%d  %s\n",
                k + 1, opt.common.base_id, parts[k], motor_code,
                hands2can::to_hex(frame.data(), frame.size()).c_str());
  }
  if (opt.then_zero) {
    const auto frame = hands2can::encode_command(++seq, hands2can::Opcode::SetZero, 0, 0, 0);
    std::printf("  [z] ID=0x%03X opcode=SET_ZERO(0x04)  %s\n",
                opt.common.base_id,
                hands2can::to_hex(frame.data(), frame.size()).c_str());
  }
  std::printf("\n  ★ 找开是撞限位，会听到明显的\"哒哒\"声，属正常。\n");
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
    if (!ctrl.preflight(opt.motor_mask, &error)) {
      std::fprintf(stderr, "✗ 自检失败：%s\n", error.c_str());
      ctrl.close();
      return 3;
    }

    hands::cli::section("找张开端");
    if (!ctrl.seekOpen(opt.motor_mask, true, &error, static_cast<double>(opt.timeout_s))) {
      std::fprintf(stderr, "✗ 找开失败：%s\n", error.c_str());
      rc = 3;
    } else {
      // 找开是撞限位结束的，固件会把它当成一次正常停止
      std::printf("  ✓ 找开完成（固件在 500ms 无进展时自行断电）\n");
      ctrl.settle();
      const auto trio = ctrl.readTrio(1.0);
      if (trio) {
        std::printf("  当前读数：M1 %+.2f°  M2 %+.2f°  M3 %+.2f°\n",
                    trio->deg[0], trio->deg[1], trio->deg[2]);
      }
    }

    if (rc == 0 && opt.then_zero) {
      hands::cli::section("标零");
      if (opt.motor_mask != 0x07) {
        std::printf("  ⚠ 你只找开了 %s，但 SET_ZERO 会一次清三路。\n",
                    posctrl::mask_text(opt.motor_mask).c_str());
        std::printf("    另外两路的当前位置会被一起定义成 0°，行程限幅随之错位。\n");
        std::printf("    跳过标零。要标零请用 --motors 123 重新跑一次。\n");
      } else if (!ctrl.setZero(true, &error)) {
        std::fprintf(stderr, "✗ 标零失败：%s\n", error.c_str());
        rc = 3;
      } else {
        std::printf("  ✓ 已标零，现在这一点的位置是 0°\n");
        std::printf("  ★ 只写 RAM，掉电失效，下次上电必须重做\n");
      }
    }
  } catch (const std::exception& exc) {
    std::fprintf(stderr, "✗ %s\n", exc.what());
    rc = 2;
  }

  std::printf("\n停机 ... ");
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

}  // namespace claw_test_seek_open
