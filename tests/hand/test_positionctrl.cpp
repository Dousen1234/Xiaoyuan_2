// =============================================================================
//  test_positionctrl.cpp  ——  模式 1/2：位置控制（交互式）
//
//  这是旧 testcmd_ssj1110/test_positionctrl.cpp 的重构版：
//  原来散在 main 里的 5 步启动自检、交互循环、运动执行，现在全部走
//  hands::ClawController；本文件只剩「命令行解析 + 交互 UI」。
//
//  符号约定（与旧版一致，全仓库统一）：
//    位置 / 角度    正 = 逆时针（从电机轴看向减速箱）
//    速度           正 = 与位置正方向同向
//    力矩 / 占空比  正 = 驱动电机朝位置正方向出力
//    M1 / M2 / M3   从左到右（面向手爪手指）
//
//  ★ 多路目标的坐标语义（固件 claw_control.c:772，必须知道）：
//       target = 选中各路当前位置的**平均值** + D
//    所以各路起点不同时，每路实际转角并不相等。本程序会打印每路实际转角。
//    若确实需要每路都转过 D，请逐路单独控制。
//
//  用法: ./test_positionctrl [选项]
// =============================================================================
#include <cmath>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

#include "test_common.h"
namespace claw_test_positionctrl {

namespace {

using hands::cli::CommonOptions;
using hands::MoveOutcome;

struct Options {
  CommonOptions common;
  uint8_t       motors   = 0x02;   ///< 启动时的电机组合，默认 M2
  double        sign     = 1.0;    ///< +1 / -1，实测方向反了就改
  int           max_pwm  = 0;      ///< 0 = 不改；>0 = 把选中每路 maximum/startup 抬到此值
  bool          set_zero = false;  ///< 启动时发一次 SET_ZERO
  std::string   replan;            ///< 非交互模式：一串增量，逗号分隔
  std::string   log_path;          ///< CSV 日志路径
};

void usage(const char* prog) {
  std::printf(
      "手爪位置控制（模式 1/2）——  单路或多路\n"
      "\n"
      "对一块手爪上的一个或多个电机做相对/绝对位置控制。\n"
      "默认进交互模式，用键盘输入角度；给 --replan 则跑完一串就退出。\n"
      "\n"
      "用法: %s [选项]\n"
      "\n"
      "  -h, --help            显示本帮助\n"
      "      --motors COMB     控制哪几路（默认 2）\n"
      "                        COMB 写法：1 / 2 / 3 / 12 / 13 / 23 / 123\n"
      "                        也接受 1,2 或 1+2\n"
      "                        ★ 固件位置掩码只认三路(0x07)或单路(0x01/0x02/0x04)，\n"
      "                          两路组合会拆成两条命令**顺序**执行，\n"
      "                          最终位置相同但不是同时动。\n"
      "      --sign +1|-1      方向修正；+10° 实际转反了就改 -1\n"
      "      --speed RPM       名义速度（4.0..17.0，默认 8.0）\n"
      "      --max-pwm N       用 PARAM_SET 把选中每路的 maximum/startup 改成 N‰\n"
      "                        （只改 RAM，掉电恢复）；0 = 不改\n"
      "      --set-zero        启动时发一次 SET_ZERO（把当前位置定义为 0°）\n"
      "                        ★ 不转电机；三路计数一起清；只写 RAM\n"
      "      --zeroed          固件已标过零，目标下限从 -30° 改为 0°\n"
      "                        （与 --set-zero 不同：不发帧，只改判定）\n"
      "      --replan LIST     非交互：跑一串增量后退出，如 --replan \"10,-5,20\"\n"
      "      --log PATH        把运动过程写成 CSV（16 列）\n"
      "      --confirm         确认驱动电机（不加只打印计划）\n"
      "      --dry-run         不打开总线，只打印要发的帧\n"
      "\n"
      "公共选项：--channel NAME / --base ID / --group 1..4\n"
      "\n"
      "交互命令：\n"
      "  10            相对当前 +10°\n"
      "  -25.5         相对当前 -25.5°\n"
      "  m1 / m12 / m123 / m1,3        切换电机组合\n"
      "  z / zero / 标零               发一次 SET_ZERO\n"
      "  s / show                      重新读一次三路角度\n"
      "  q / quit / exit               退出\n"
      "  ? / h / help                  帮助\n"
      "\n"
      "★ 多路目标的坐标语义（固件行为）\n"
      "      target = 选中各路当前位置的平均值 + D\n"
      "  所以各路起点不同时，每路实际转角并不相等。本程序会在执行前算出每路实际转角。\n"
      "\n"
      "安全：500ms 内某个仍在被驱动的电机霍尔码无有效变化，立即发 STOP 断电。\n"
      "      多路时某一路先到位（固件会单独给它断电）不算堵转。\n"
      "\n"
      "默认只打印计划；加 --confirm 才会真正驱动电机。\n",
      prog);
}

Options parseArgs(int argc, char** argv) {
  Options opt;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (hands::cli::handleCommon(arg, argc, argv, &i, &opt.common)) continue;
    if (arg == "--motor") {                     // 已弃用，等价于 --motors N
      const long v = hands::cli::parseLong(argv[++i], "--motor");
      if (v < 1 || v > 3) throw std::invalid_argument("--motor 必须 1..3");
      opt.motors = static_cast<uint8_t>(1u << (v - 1));
    } else if (arg == "--motors") {
      opt.motors = posctrl::parse_motor_mask(argv[++i]);
    } else if (arg == "--sign") {
      opt.sign = hands::cli::parseDouble(argv[++i], "--sign");
      if (opt.sign != 1.0 && opt.sign != -1.0)
        throw std::invalid_argument("--sign 只能是 +1 或 -1");
    } else if (arg == "--max-pwm") {
      const long v = hands::cli::parseLong(argv[++i], "--max-pwm");
      if (v < 0 || v > 1000) throw std::invalid_argument("--max-pwm 必须 0..1000");
      opt.max_pwm = static_cast<int>(v);
    } else if (arg == "--set-zero") {
      opt.set_zero = true;
    } else if (arg == "--replan") {
      opt.replan = argv[++i];
    } else if (arg == "--log") {
      opt.log_path = argv[++i];
    } else {
      throw std::invalid_argument("未知选项: " + arg + "（--help 看用法）");
    }
  }
  if (opt.common.speed_rpm < posctrl::kMinSpeedRpm - 1e-9 ||
      opt.common.speed_rpm > posctrl::kMaxSpeedRpm + 1e-9)
    throw std::invalid_argument("--speed 必须在 " + std::to_string(posctrl::kMinSpeedRpm) +
                                ".." + std::to_string(posctrl::kMaxSpeedRpm) + " rpm");
  return opt;
}

void printOptions(const Options& opt) {
  hands::cli::section("执行计划");
  hands::cli::printCommon(opt.common);
  std::printf("  电机组合      : %s（0x%02X）\n",
              posctrl::mask_text(opt.motors).c_str(), opt.motors);
  const auto parts = posctrl::split_move_masks(opt.motors);
  if (parts.size() > 1) {
    std::printf("  固件拆帧      : %zu 条顺序执行\n", parts.size());
    for (size_t k = 0; k < parts.size(); ++k)
      std::printf("                  第 %zu 条: %s\n", k + 1,
                  posctrl::mask_text(parts[k]).c_str());
  }
  std::printf("  方向修正      : %+.0f\n", opt.sign);
  std::printf("  max-pwm       : %s\n",
              opt.max_pwm > 0 ? (std::to_string(opt.max_pwm) + "‰").c_str() : "不改");
  std::printf("  启动时标零    : %s\n", opt.set_zero ? "是（--set-zero）" : "否");
  std::printf("  模式          : %s\n",
              opt.replan.empty() ? "交互" : ("非交互 " + opt.replan).c_str());
  std::printf("  日志          : %s\n",
              opt.log_path.empty() ? "不写（未给 --log）" : opt.log_path.c_str());
}

int dryRun(const Options& opt) {
  std::printf("\n---------- DRY RUN：以下是将要发送的帧（不打开 CAN 总线）----------\n");

  if (opt.max_pwm > 0) {
    std::printf("\n[启动] 抬高 PWM 上限到 %d‰（每路各设一次）\n", opt.max_pwm);
    uint8_t seq = 0;
    for (int m = 1; m <= 3; ++m) {
      if ((opt.motors & (1u << (m - 1))) == 0) continue;
      for (int id : {6, 7}) {   // 6 = maximum, 7 = startup，顺序不能反
        const auto f = hands2can::encode_command(++seq, hands2can::Opcode::ParamSet,
                                                 static_cast<uint8_t>(id),
                                                 static_cast<int16_t>(opt.max_pwm),
                                                 static_cast<uint8_t>(m));
        std::printf("  M%d id=%d (%s) = %d‰  %s\n", m, id, id == 6 ? "maximum" : "startup",
                    opt.max_pwm, hands2can::to_hex(f.data(), f.size()).c_str());
      }
    }
  }

  if (opt.set_zero) {
    const auto f = hands2can::encode_command(0, hands2can::Opcode::SetZero, 0, 0, 0);
    std::printf("\n[启动] SET_ZERO  %s\n", hands2can::to_hex(f.data(), f.size()).c_str());
    std::printf("       ★ 不转电机；三路计数一起清；只写 RAM\n");
  }

  // 用一组假设的起始角度演示计划（真实运行时用实际读数）
  const double assumed[3] = {0.0, 10.0, 20.0};
  const std::string list = opt.replan.empty() ? std::string("10,-5,20") : opt.replan;

  std::printf("\n[位移] 以下按「假设起点 M1=0° M2=10° M3=20°」演示计划\n");
  std::printf("       真实运行时用的是实时读数，每路实际转角会重新算。\n\n");

  size_t pos = 0;
  int    idx = 0;
  while (pos <= list.size()) {
    const size_t comma = list.find(',', pos);
    const std::string token =
        list.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos);
    pos = (comma == std::string::npos) ? list.size() + 1 : comma + 1;
    if (token.empty()) continue;

    double delta = 0.0;
    try {
      delta = hands::cli::parseDouble(token.c_str(), "角度");
    } catch (const std::exception& exc) {
      std::printf("  [%d] ✗ %s\n", ++idx, exc.what());
      continue;
    }
    delta *= opt.sign;

    // 多路目标 = 选中各路平均值 + D，所以要算出每路实际转角
    double ref = 0.0;
    int    sel = 0;
    for (int m = 1; m <= 3; ++m) {
      if ((opt.motors & (1u << (m - 1))) == 0) continue;
      ref += assumed[m - 1];
      ++sel;
    }
    ref = sel ? ref / sel : 0.0;
    const double target = ref + delta;

    std::printf("  [%d] %.2f° → target=%.2f°", ++idx, delta, target);
    for (int m = 1; m <= 3; ++m) {
      if ((opt.motors & (1u << (m - 1))) == 0) continue;
      std::printf("   M%d %+.2f°", m, target - assumed[m - 1]);
    }
    std::printf("\n");

    const auto chk = posctrl::check_target(ref, delta, opt.common.zeroed, false);
    if (!chk.ok()) {
      std::printf("       ✗ 拒绝：%s\n", chk.verdict_text());
      continue;
    }

    const double budget = posctrl::move_budget_seconds_multi(
        assumed, opt.motors, delta, opt.common.speed_rpm);
    std::printf("       预算 %.1fs（超过则发 STOP 判 Timeout）\n", budget);

    // 逐条打印固件拆帧
    uint8_t seq = 0;
    for (uint8_t part : posctrl::split_move_masks(opt.motors)) {
      const int16_t cdeg = static_cast<int16_t>(std::lround(delta * 100.0));
      const auto    f = hands2can::encode_command(
          ++seq, hands2can::Opcode::SetTarget, hands2can::kFlagRelative, cdeg,
          static_cast<uint8_t>(std::lround(opt.common.speed_rpm * 10.0)));
      std::printf("       mask=0x%02X  %s\n", part,
                  hands2can::to_hex(f.data(), f.size()).c_str());
    }
  }
  std::printf("\n  ★ 以上全部基于假设起点。真实运行时会先读实时角度再算。\n");
  return 0;
}

// ============================ 交互辅助 ============================
void printTrio(const hands::TrioAngles& trio, uint8_t mask) {
  for (int m = 1; m <= 3; ++m) {
    if ((mask & (1u << (m - 1))) == 0) continue;
    std::printf("  M%d %+8.2f°%s", m, trio.deg[m - 1],
                trio.saturated[m - 1] ? "  ⚠已饱和" : "");
  }
  std::printf("\n");
}

/// 执行一次位移并打印结果。
int executeOnce(hands::ClawController& ctrl, Options& opt, double raw_delta) {
  const double delta = raw_delta * opt.sign;

  std::printf("\n>>> 执行 %.2f°（方向修正后 %.2f°）\n", raw_delta, delta);
  const auto outcome = ctrl.moveRelative(delta, opt.motors, opt.common.speed_rpm, true, nullptr);

  std::printf("    结果：%s", outcome.kind_name());
  if (!outcome.detail.empty()) std::printf("（%s）", outcome.detail.c_str());
  std::printf("  用时 %.2fs  霍尔边沿 %d\n", outcome.elapsed_s, outcome.hall_edges);
  std::printf("    位置");
  for (int m = 1; m <= 3; ++m) {
    if ((opt.motors & (1u << (m - 1))) == 0) continue;
    std::printf("  M%d %+.2f → %+.2f°", m, outcome.start_deg[m - 1], outcome.end_deg[m - 1]);
  }
  std::printf("\n");

  if (outcome.kind == MoveOutcome::Kind::Stalled) {
    std::printf("    ⚠ M%d 被 500ms 看门狗断电。常见原因：\n", outcome.stalled_motor);
    std::printf("      - 已经顶到机械限位（这是你期望的停止方式）\n");
    std::printf("      - PID 上限太低，力矩不足以克服负载（试 --max-pwm 600）\n");
    std::printf("      - 机械卡死或电源掉压\n");
    if (posctrl::mask_motor_count(opt.motors) > 1)
      std::printf("      ★ 本次是多路顺序执行，剩下的电机没有再动，位置可能不同步。\n");
    return 1;
  }
  if (outcome.kind == MoveOutcome::Kind::Refused) return 1;
  if (outcome.kind == MoveOutcome::Kind::Timeout) return 1;
  return 0;
}

void printInteractiveHelp() {
  std::printf(
      "  ─────────────────────────────────────────────────────────────\n"
      "  10            相对当前 +10°（会乘 --sign）\n"
      "  -25.5         相对当前 -25.5°\n"
      "  m1 / m12 / m123 / m1,3        切换电机组合\n"
      "  z / zero / 标零               发一次 SET_ZERO\n"
      "  s / show                      重新读一次三路角度\n"
      "  q / quit / exit               退出\n"
      "  ? / h / help                  本帮助\n"
      "  ─────────────────────────────────────────────────────────────\n");
}

int runInteractive(hands::ClawController& ctrl, Options& opt) {
  hands::cli::section("启动自检");
  if (opt.max_pwm > 0) {
    std::printf("[1/4] 抬高 PWM 上限到 %d‰（每路各设一次，只改 RAM）\n", opt.max_pwm);
    for (int m = 1; m <= 3; ++m) {
      if ((opt.motors & (1u << (m - 1))) == 0) continue;
      std::printf("      M%d: ", m);
      std::fflush(stdout);
      std::string error;
      if (!ctrl.applyMaxPwm(m, opt.max_pwm, &error)) {
        std::fprintf(stderr, "✗ %s\n", error.c_str());
        return 3;
      }
      int16_t mn = 0, mx = 0, st = 0;
      if (ctrl.paramGet(hands2can::kParamMinPwm, m, &mn, &error) &&
          ctrl.paramGet(hands2can::kParamMaxPwm, m, &mx, &error) &&
          ctrl.paramGet(hands2can::kParamStartupPwm, m, &st, &error)) {
        std::printf("回读 minimum=%d‰  maximum=%d‰  startup=%d‰\n", mn, mx, st);
      } else {
        std::printf("（回读失败）\n");
      }
    }
  } else {
    std::printf("[1/4] 跳过 --max-pwm（未指定）\n");
  }

  std::printf("\n[2/4] 清故障 + 校验 %s 的霍尔 ...\n",
              posctrl::mask_text(opt.motors).c_str());
  {
    std::string error;
    if (!ctrl.preflight(opt.motors, &error)) {
      std::fprintf(stderr, "✗ %s\n", error.c_str());
      return 3;
    }
    ctrl.settle();
  }

  if (opt.set_zero) {
    std::printf("\n[3/4] SET_ZERO（把当前位置定义为 0°，不转电机）...\n");
    std::string error;
    if (!ctrl.setZero(true, &error)) {
      std::fprintf(stderr, "✗ 标零失败：%s\n", error.c_str());
      return 3;
    }
    std::printf("      ✓ 已标零\n");
  } else {
    std::printf("\n[3/4] 跳过 SET_ZERO（未加 --set-zero）\n");
  }

  std::printf("\n[4/4] 读取当前三路角度 ...\n");
  auto trio = ctrl.readTrio(3.0);
  if (!trio) {
    std::fprintf(stderr, "✗ 3s 内没收到位置帧（固件在线吗？基址对吗？）\n");
    return 3;
  }
  printTrio(*trio, opt.motors);

  if (trio->any_saturated() && !opt.set_zero) {
    std::fprintf(stderr,
                 "\n✗ 有电机的位置读数已饱和（±327.67°），真实位置读不到。\n"
                 "  固件内部用未饱和的 int32 计数，所以照上位机算的增量会出事故。\n"
                 "  请先标零（--set-zero）再运行。\n");
    return 3;
  }

  hands::cli::section("交互控制");
  std::printf("输入角度（正 = 逆时针），? 看帮助，q 退出。\n");
  printInteractiveHelp();

  int executed = 0;
  std::string line;
  while (true) {
    if (hands::interrupted()) break;
    std::printf("\n[%s | %s] 角度> ", posctrl::mask_text(opt.motors).c_str(),
                opt.common.zeroed ? "已标零" : "未标零");
    std::fflush(stdout);
    if (!std::getline(std::cin, line)) break;

    // 去掉首尾空白
    const size_t b = line.find_first_not_of(" \t\r\n");
    if (b == std::string::npos) continue;
    const size_t e = line.find_last_not_of(" \t\r\n");
    line = line.substr(b, e - b + 1);

    if (line == "q" || line == "Q" || line == "quit" || line == "exit") break;
    if (line == "?" || line == "h" || line == "help") { printInteractiveHelp(); continue; }
    if (line == "s" || line == "show") {
      auto now = ctrl.readTrio(1.0);
      if (now) printTrio(*now, opt.motors);
      else std::printf("  读不到位置帧\n");
      continue;
    }
    if (line == "z" || line == "Z" || line == "zero" || line == "标零") {
      std::string error;
      if (ctrl.setZero(true, &error)) {
        std::printf("  ✓ 已标零\n");
        opt.common.zeroed = true;
      } else {
        std::printf("  ✗ %s\n", error.c_str());
      }
      continue;
    }
    // 电机组合切换：m1 / m12 / m1,3
    if (line.size() > 1 && (line[0] == 'm' || line[0] == 'M') &&
        !std::isdigit(static_cast<unsigned char>(line[1])) == false) {
      try {
        opt.motors = posctrl::parse_motor_mask(line.substr(1));
        std::printf("  已切到 %s（0x%02X）\n",
                    posctrl::mask_text(opt.motors).c_str(), opt.motors);
        auto now = ctrl.readTrio(1.0);
        if (now) printTrio(*now, opt.motors);
      } catch (const std::exception& exc) {
        std::printf("  ✗ %s\n", exc.what());
      }
      continue;
    }

    double delta = 0.0;
    try {
      delta = hands::cli::parseDouble(line.c_str(), "角度");
    } catch (const std::exception& exc) {
      std::printf("  ✗ %s（? 看帮助）\n", exc.what());
      continue;
    }
    executeOnce(ctrl, opt, delta);
    ++executed;
  }

  std::printf("\n共执行 %d 次位移。\n", executed);
  return 0;
}

int runReplan(hands::ClawController& ctrl, Options& opt) {
  hands::cli::section("非交互执行 --replan");
  std::string error;
  if (!ctrl.preflight(opt.motors, &error)) {
    std::fprintf(stderr, "✗ %s\n", error.c_str());
    return 3;
  }
  ctrl.settle();

  int    rc  = 0;
  size_t pos = 0;
  int    idx = 0;
  while (pos <= opt.replan.size()) {
    if (hands::interrupted()) { rc = 2; break; }
    const size_t comma = opt.replan.find(',', pos);
    const std::string token =
        opt.replan.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos);
    pos = (comma == std::string::npos) ? opt.replan.size() + 1 : comma + 1;
    if (token.empty()) continue;

    double delta = 0.0;
    try {
      delta = hands::cli::parseDouble(token.c_str(), "角度");
    } catch (const std::exception& exc) {
      std::fprintf(stderr, "  [%d] ✗ %s\n", ++idx, exc.what());
      rc = 64;
      continue;
    }
    if (executeOnce(ctrl, opt, delta) != 0) {
      std::printf("    第 %d 步未成功，停止后续步骤。\n", ++idx);
      rc = 1;
      break;
    }
    ++idx;
  }
  std::printf("\n共执行 %d 步。\n", idx);
  return rc;
}

int run(const Options& opt_in) {
  Options opt = opt_in;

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

  hands::ClawLogger logger(opt.log_path, static_cast<uint16_t>(opt.common.base_id));
  if (!opt.log_path.empty()) {
    if (logger.isOpen()) {
      ctrl.setLogger(&logger);
      std::printf("日志 → %s\n", logger.filename().c_str());
    } else {
      std::fprintf(stderr, "⚠ 打不开日志 %s，继续无日志\n", opt.log_path.c_str());
    }
  }

  int rc = 0;
  try {
    rc = opt.replan.empty() ? runInteractive(ctrl, opt) : runReplan(ctrl, opt);
  } catch (const std::exception& exc) {
    std::fprintf(stderr, "\n✗ %s\n", exc.what());
    rc = 2;
  }

  std::printf("\n停机 ... ");
  std::fflush(stdout);
  std::string stop_error;
  if (ctrl.stop(&stop_error)) std::printf("OK\n");
  else std::printf("（%s）\n", stop_error.c_str());

  ctrl.setLogger(nullptr);
  if (logger.isOpen()) {
    logger.close();
    std::printf("日志已写入 %s\n", logger.filename().c_str());
  }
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

}  // namespace claw_test_positionctrl
