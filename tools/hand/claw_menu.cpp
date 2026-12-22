// =============================================================================
//  claw_menu.cpp  ——  手爪交互式菜单工具（数字键选择功能）
//
//  五项功能：
//    1  清除故障码
//    2  检测驱动组号 + 电机 CAN ID
//    3  检查某个电机是否在线
//    4  电机标零位
//    5  位置控制（键盘输入目标位置 + 总时长）
//
//  ★ 安全约定（与 tests/ 下其它脚本一致）：
//      · 不加 --confirm  —— 不打开总线，所有动作只打印计划
//      · 加   --dry-run  —— 同上，但用「--dry-run」的措辞
//      · 只有 --confirm  —— 才真的打开 can0 并发帧
//    心跳也是一条 CAN 帧，所以「打开总线」这个动作本身就要求 --confirm。
//
//  ★ 关于「五次多项式插值」——为什么不在这里实现：
//    固件的位置模式内部用**一阶线性斜坡**直接当 PID 的参考位置，没有任何
//    多段轨迹 / S 曲线的入口：
//        claw_control.c:1130  fraction = (now - motion_enable_tick) / trajectory_ms;
//        claw_control.c:1176  ClawPid_Step(&pid[m], p, fraction * path_counts[m], ...);
//    上位机唯一能影响的是 trajectory_ms：
//        claw_control.c:591   trajectory_ms = 角度_mdeg * 10 / (6 * speed_drpm)
//    而「上位机每 20ms 逐点下发五次多项式」这条路的三个硬阻塞：
//        ① start_move() 在 MOVING 状态直接 return BUSY（claw_control.c:504）
//        ② 换向静默 300ms 由霍尔 ISR 每来一个边沿就刷新 last_hall_tick
//           （claw_control.c:919），永远等不到（claw_control.c:527）
//        ③ stop_all() 只改 PWM/方向，不清 last_hall_tick（claw_control.c:261）
//    所以这里用**策略 A**：一次下发终点 + 反解 speed_drpm，把固件那条线性
//    斜坡的时长精确压到你要求的总时长 T。位置-时间曲线仍是线性的，但总时长
//    可控、没有 BUSY 重试、不会中途丢帧。
// =============================================================================

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include "../../tests/hand/test_common.h"

namespace cli   = hands::cli;
namespace pc    = posctrl;
namespace proto = hands2can;

namespace {

// ============================== 命令行选项 ==============================
struct Options {
  cli::CommonOptions common;
  std::string        log_path;                  ///< --log，空 = 不写日志
  uint8_t            default_mask = pc::kAllMotorMask;  ///< --motors
  int                once         = 0;          ///< --once N，0 = 交互模式
};

// ============================== 输入小工具 ==============================
/// 读一整行（去掉行尾换行和首尾空白）。返回 false 表示 stdin 已关闭。
bool readLine(std::string* out) {
  char buf[512];
  if (std::fgets(buf, sizeof(buf), stdin) == nullptr) return false;
  std::string s(buf);
  while (!s.empty() && (s.back() == '\n' || s.back() == '\r')) s.pop_back();
  const size_t first = s.find_first_not_of(" \t");
  if (first == std::string::npos) {
    out->clear();
    return true;
  }
  const size_t last = s.find_last_not_of(" \t");
  *out = s.substr(first, last - first + 1);
  return true;
}

/// 读一个 double；空行或非法输入返回 false（不改 *value）。
bool readDouble(const char* prompt, double* value) {
  std::printf("  %s", prompt);
  std::fflush(stdout);
  std::string line;
  if (!readLine(&line)) return false;
  if (line.empty()) return false;
  try {
    *value = cli::parseDouble(line.c_str(), "输入");
  } catch (const std::exception& e) {
    std::printf("  ✗ %s\n", e.what());
    return false;
  }
  return true;
}

/// 危险动作前的就地确认。只有输入 y / Y / yes 才返回 true。
bool confirmNow(const char* what) {
  std::printf("  ⚠ 即将%s。输入 y 回车执行，其它任何输入都取消: ", what);
  std::fflush(stdout);
  std::string line;
  if (!readLine(&line)) return false;
  return line == "y" || line == "Y" || line == "yes" || line == "YES";
}

/// 解析用户输入的作用范围。
///   posctrl::parse_motor_mask 只认 1/2/3 这些数字，但用户习惯把「三路」
///   写成 7（即 0x07）。这里先挡掉 7 / 0 / a / all，其余交给它。
uint8_t parseMaskInput(const std::string& text) {
  std::string low;
  for (char ch : text) low += static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  if (low == "7" || low == "0" || low == "a" || low == "all" || low == "全部" || low == "三路") {
    return pc::kAllMotorMask;
  }
  return pc::parse_motor_mask(text);
}

void pausePrompt(bool once) {
  if (once) return;
  std::printf("\n  回车回到菜单 ... ");
  std::fflush(stdout);
  std::string ignored;
  readLine(&ignored);
}

// ============================== 速度反解 ==============================
/// 固件 trajectory_ms = |Δ|_mdeg * 10 / (6 * drpm)，反解得到本结构。
struct SpeedPlan {
  bool        ok           = false;
  int         drpm         = 0;
  double      speed_rpm    = 0.0;
  double      t_request_s  = 0.0;
  double      t_actual_s   = 0.0;
  double      drpm_raw     = 0.0;   ///< 反解出来的连续值（未取整未夹）
  bool        clamped      = false;
  const char* clamp_note   = "";
  const char* reject_note  = "";
};

SpeedPlan planSpeed(double delta_deg, double t_request_s, int min_drpm, int max_drpm) {
  SpeedPlan p;
  p.t_request_s = t_request_s;
  const double mag = std::fabs(delta_deg);
  if (!(t_request_s > 0.0)) {
    p.reject_note = "总时长必须 > 0";
    return p;
  }
  if (!(mag > 0.0)) {
    p.reject_note = "位移为 0，没有东西可动";
    return p;
  }
  const double t_ms = t_request_s * 1000.0;
  p.drpm_raw = mag * 10000.0 / (6.0 * t_ms);

  double drpm = std::round(p.drpm_raw);
  if (drpm < static_cast<double>(min_drpm)) {
    drpm         = static_cast<double>(min_drpm);
    p.clamped    = true;
    p.clamp_note = "要求的时长太长：低于最低 drpm，实际运动会更快、更短";
  } else if (drpm > static_cast<double>(max_drpm)) {
    drpm         = static_cast<double>(max_drpm);
    p.clamped    = true;
    p.clamp_note = "要求的时长太短：高于最高 drpm，实际运动会更慢、更长";
  }
  p.drpm       = static_cast<int>(drpm);
  p.speed_rpm  = static_cast<double>(p.drpm) / 10.0;
  p.t_actual_s = mag * 10000.0 / (6.0 * static_cast<double>(p.drpm)) / 1000.0;
  p.ok         = true;
  return p;
}

// ============================== 打印工具 ==============================

/// 采一小段反馈（喂心跳、只读）。有故障时 monitor() 会立刻返回 false，
/// 这里故意把返回值丢掉 —— 我们只是想把 last_status_ 刷成最新值。
void refreshStatus(hands::ClawController& ctrl, double seconds) {
  try {
    std::string ignored;
    ctrl.monitor(seconds, ctrl.logger(), &ignored);
  } catch (const std::exception&) {
    // 中断/OLE 错误都只是采样失败，不影响后续读 lastStatus()
  }
}

void printStatus(const hands::ClawController& ctrl) {
  const auto* st = ctrl.lastStatus();
  if (st == nullptr) {
    cli::note("状态帧     : （还没收到任何状态帧）");
    return;
  }
  cli::note("状态       : %s", proto::state_name(st->state));
  cli::note("故障位     : 0x%02X  %s", st->fault_mask,
            proto::fault_text(st->fault_mask).c_str());
  cli::note("上条结果   : %s", proto::result_name(st->result));
  cli::note("同步误差   : %.2f°", st->sync_error_deg);
  cli::note("命令年龄   : %d ms（超过 500ms 固件自己会锁通信超时故障）", st->command_age_ms);
  cli::note("到位标志   : %s", st->target_reached ? "是" : "否");
}

void printTrio(const hands::TrioAngles& trio) {
  for (int m = 1; m <= 3; ++m) {
    std::printf("    M%d  %10.2f°%s\n", m, trio.deg[m - 1],
                trio.saturated[m - 1] ? "   ← ★ 读数已饱和，不可信" : "");
  }
}

/// 打印一条位置命令的 8 字节帧（演练用，不真发）。
void printMoveFrames(uint8_t mask, double delta_deg, double speed_rpm) {
  const auto masks = pc::split_move_masks(mask);
  uint8_t    seq   = 0;
  for (uint8_t one : masks) {
    try {
      const auto frame = proto::encode_relative_move(
          static_cast<uint8_t>(seq++), delta_deg, speed_rpm, one);
      std::printf("    mask=0x%02X  %s  %s\n", one, proto::to_hex(frame).c_str(),
                  pc::mask_text(one).c_str());
    } catch (const std::exception& e) {
      std::printf("    mask=0x%02X  ✗ %s\n", one, e.what());
    }
  }
  if (masks.size() > 1) {
    std::printf("    ⚠ 该组合固件没有单帧支持，会拆成 %zu 条顺序执行 → "
                "总时长 = %.2fs × %zu\n",
                masks.size(), std::fabs(delta_deg) / (speed_rpm * 6.0), masks.size());
  }
}

// ============================== 功能 1：清故障 ==============================
void actClearFault(hands::ClawController& ctrl, const Options& /*opt*/, bool live, bool once) {
  cli::section("功能 1：清除故障码");

  if (!live) {
    cli::note("演练模式：不发 CLEAR_FAULT 帧。真实执行时需要 --confirm。");
    cli::note("将要发送：opcode=0x03 CLEAR_FAULT，[6]=0，等待状态帧回执");
    cli::note("固件先校验三路霍尔码：悬空通道读成 0x07 时会回 result=FAULT，");
    cli::note("但只要 fault_mask 本来就是 0，ClawController 仍判为成功。");
    pausePrompt(once);
    return;
  }

  cli::note("先采 0.35s 反馈，看看现在的故障位 ...");
  refreshStatus(ctrl, 0.35);
  printStatus(ctrl);

  const auto* st = ctrl.lastStatus();
  const bool had_fault = (st != nullptr) && (st->fault_mask != 0 || st->state == proto::State::Fault);
  if (!had_fault) {
    cli::note("当前没有故障。清故障是幂等操作，仍发一次也无害。");
  } else {
    cli::note("★ 注意：0x80「通信超时」多半是 CAN 传输层锁的旧故障");
    cli::note("   （board.c 的 TX 三邮箱全忙 ≥100ms），只读程序永远清不掉。");
  }

  if (!confirmNow("发送 CLEAR_FAULT")) {
    std::printf("  已取消\n");
    pausePrompt(once);
    return;
  }

  // 最多试 3 次：Board_TakeFaults() 里 rx_tail = rx_head 会连带丢掉刚到的
  // CLEAR_FAULT 回执，偶发一次无回执属于正常现象。
  bool ok = false;
  for (int attempt = 1; attempt <= 3; ++attempt) {
    std::string err;
    cli::throwIfInterrupted();
    ok = ctrl.clearFault(&err);
    if (ok) {
      std::printf("  ✅ 第 %d 次清故障成功\n", attempt);
      break;
    }
    std::printf("  ✗ 第 %d 次失败：%s\n", attempt, err.c_str());
    if (attempt < 3) {
      cli::note("等 0.4s 重新采样后再试 ...");
      refreshStatus(ctrl, 0.4);
    }
  }

  if (!ok) {
    cli::rule();
    cli::note("清故障最终失败。按下面顺序排查：");
    cli::note("  ① CAN 是否真的通？回执都没收到就说明 base_id / can0 有问题；");
    cli::note("  ② can0 是否 BUS-OFF？需要 `ip -details link show can0` 由你自己看；");
    cli::note("  ③ 终端电阻 120Ω 是否只在一端？两头都有会锁错误帧；");
    cli::note("  ④ 板子 LED（PC13）快闪 = 有故障，慢闪 = 正常。");
  }

  cli::rule();
  cli::note("复查：");
  refreshStatus(ctrl, 0.35);
  printStatus(ctrl);
  pausePrompt(once);
}

// ============================== 功能 2：组号 + CAN ID ==============================
void actShowIds(hands::ClawController& ctrl, const Options& opt, bool live, bool once) {
  cli::section("功能 2：驱动组号 + 电机 CAN ID");

  const int base = opt.common.base_id;
  const char* role[6] = {"命令（上位机 → 板）", "位置反馈（板 → 上位机）",
                         "状态反馈（板 → 上位机）", "诊断反馈（板 → 上位机）",
                         "参数回执（板 → 上位机）", "故障反馈（板 → 上位机）"};

  cli::note("固件基址 base = %d。一条总线上每块板占 6 个连续 ID：", base);
  std::printf("\n      索引  CAN ID   方向/用途\n");
  for (int i = 0; i < 6; ++i) {
    std::printf("      +%d    %-5d  0x%03X  %s\n", i, base + i, base + i, role[i]);
  }
  std::printf("\n");
  cli::rule();
  cli::note("★ 三路电机**共用同一个 CAN ID**，不存在 M1/M2/M3 各自的 CAN ID。");
  cli::note("  区分哪一路靠位置帧的字节位置：");
  cli::note("    data[2..3] = M1 角度（int16 LE，0.01°）");
  cli::note("    data[4..5] = M2 角度");
  cli::note("    data[6..7] = M3 角度");
  cli::note("  诊断帧同理：data[1]=M1 霍尔码 data[2]=M2 data[3]=M3。");
  cli::rule();
  cli::note("改基址：固件命令 SET_CAN_ID（0x0F），target=int16 新基址(11..120)，");
  cli::note("        flags bit0 = 1 表示写入 Flash（掉电保留）。");
  cli::note("        ★ 本工具不提供改基址功能 —— 改错了就再也联系不上板子。");

  // ---- 组号：需要真的读固件全局参数 ----
  cli::rule();
  cli::note("驱动 profile group（固件把 PID 参数按组写死，只有 4 组）：");
  if (!live) {
    cli::note("  演练模式/未加 --confirm：读不到。预计发送 PARAM_GET id=13 ch=0。");
    cli::note("  命令行假设的组号 --group = %d（%s）", opt.common.group,
              opt.common.group == 2 ? "唯一 max_pwm=1000‰ 的组，能真正带载"
                                    : "max_pwm 可能只有 100‰，带载会堵转");
    pausePrompt(once);
    return;
  }

  int16_t     value = 0;
  std::string err;
  if (ctrl.paramGet(proto::kParamProfileGroup, 0, &value, &err)) {
    if (value >= 1 && value <= 4) {
      std::printf("  → 固件返回 profile_group = %d\n", value);
      if (value == 2) {
        cli::note("✅ 第 2 组：三路 max_pwm 都是 1000‰，是唯一能真正带载的组。");
      } else {
        cli::note("⚠ 第 %d 组：max_pwm 上限受限（第 1 组只有 100‰），带载运动大概率堵转。", value);
      }
      if (value != opt.common.group) {
        cli::note("⚠ 与你命令行给的 --group %d **不一致**！", opt.common.group);
        cli::note("   --group 只影响上位机选的 PID 预设（用于校验），");
        cli::note("   真正生效的是固件固化的第 %d 组。请用 --group %d 重跑。", value, value);
      } else {
        cli::note("与命令行 --group %d 一致。", opt.common.group);
      }
    } else {
      cli::note("⚠ 固件返回 %d，不在 1..4 范围内（固件版本不匹配？）", value);
    }
  } else {
    std::printf("  ✗ 读组号失败：%s\n", err.c_str());
    cli::note("  排查：base_id 是否正确、can0 是否 up、板子是否上电。");
  }

  // ---- 顺手把基址核对一遍：能不能收到位置/诊断帧 ----
  cli::rule();
  cli::note("核对基址（能否在 base=%d 收到位置帧）：", base);
  auto trio = ctrl.readTrio(1.0);
  if (trio) {
    cli::note("✅ 收到位置帧，基址 %d 正确。当前三路读数：", base);
    printTrio(*trio);
  } else {
    cli::note("✗ 1s 内没收到 base+1 的位置帧。可能原因：");
    cli::note("  ① base_id 不对（试 --base 12 / 13 ... 或先扫一遍）；");
    cli::note("  ② can0 没 up 或波特率不是 1M；");
    cli::note("  ③ 板子没上电 / CANH-CANL 接反。");
  }
  pausePrompt(once);
}

// ============================== 功能 3：电机在线检查 ==============================
void actProbeOnline(hands::ClawController& ctrl, const Options& /*opt*/, bool live, bool once) {
  cli::section("功能 3：检查电机是否在线");

  long which = 0;
  std::printf("  要检查哪一路？[1/2/3，回车 = 三路全查]: ");
  std::fflush(stdout);
  std::string line;
  if (!readLine(&line)) return;
  if (!line.empty()) {
    try {
      which = cli::parseLong(line.c_str(), "电机编号");
    } catch (const std::exception& e) {
      std::printf("  ✗ %s\n", e.what());
      pausePrompt(once);
      return;
    }
    if (which < 1 || which > 3) {
      std::printf("  ✗ 电机编号只能是 1 / 2 / 3\n");
      pausePrompt(once);
      return;
    }
  }

  if (!live) {
    cli::note("演练模式/未加 --confirm：不打开总线，无法读取在线状态。");
    cli::note("判定依据（真实运行时）：");
    cli::note("  ① 能在 base+1 收到位置帧 → 板子在线（三路一起判）；");
    cli::note("  ② 诊断帧 data[1..3] 的霍尔码 ∈ {1,5,4,6,2,3} → 该路霍尔正常；");
    cli::note("  ③ 霍尔码 0x0 / 0x7 → 该路霍尔线悬空或没接电机；");
    cli::note("  ④ 诊断帧 data[4..6] 占空比 > 0 → 该路正在通电驱动。");
    pausePrompt(once);
    return;
  }

  cli::note("读取位置帧与诊断帧 ...");
  auto trio = ctrl.readTrio(1.0);
  auto diag = ctrl.readDiagnostic(1.0);

  cli::rule();
  if (!trio && !diag) {
    cli::note("✗ 1s 内位置帧和诊断帧都没收到 → **整块驱动板不在线**。");
    cli::note("  这不是某一路电机的问题，先解决通讯：基址 / can0 / 供电 / 线序。");
    pausePrompt(once);
    return;
  }
  if (!trio) {
    cli::note("⚠ 收到诊断帧但没收到位置帧 —— 固件的 20ms 位置帧丢了，很奇怪；");
    cli::note("  继续用诊断帧判断霍尔，位置读数显示为 n/a。");
  }

  std::printf("\n  %-5s %-12s %-8s %-9s %-10s %-8s %s\n", "电机", "位置读数", "饱和", "霍尔码",
              "霍尔正常", "占空比", "结论");
  cli::rule();

  const int first = (which == 0) ? 1 : static_cast<int>(which);
  const int last  = (which == 0) ? 3 : static_cast<int>(which);

  int online = 0;
  for (int m = first; m <= last; ++m) {
    char pos[32];
    if (trio) std::snprintf(pos, sizeof(pos), "%.2f°", trio->deg[m - 1]);
    else      std::snprintf(pos, sizeof(pos), "n/a");

    const char* sat_txt = "-";
    if (trio) sat_txt = trio->saturated[m - 1] ? "是" : "否";

    int         hall_code = 0;
    int         duty      = 0;
    const char* hall_txt  = "n/a";
    bool        hall_ok   = false;
    if (diag) {
      hall_code = diag->hall_codes[m - 1];
      duty      = diag->duty_permille[m - 1];
      hall_ok   = pc::hall_code_valid(hall_code);
      hall_txt  = hall_ok ? "是" : "否";
    }

    const char* verdict = "离线（无霍尔信号）";
    if (hall_ok) {
      verdict = (duty > 0) ? "在线（正在驱动）" : "在线";
      ++online;
    }
    std::printf("  M%-4d %-12s %-8s 0x%-7X %-10s %-8s %s\n", m, pos, sat_txt, hall_code, hall_txt,
                diag ? hands2can::sfmt("%d‰", duty).c_str() : "n/a", verdict);
  }

  cli::rule();
  const int total = last - first + 1;
  std::printf("  判定：%d / %d 路在线\n", online, total);
  if (online == 0) {
    cli::note("全部霍尔码非法（0x0 / 0x7）。常见原因：");
    cli::note("  ① 电机霍尔 5 芯线没插到底 / 插反；");
    cli::note("  ② 板子只上电没接电机；");
    cli::note("  ③ 该板是空板。");
  } else if (online < total) {
    cli::note("部分通道霍尔码非法 —— 检查那几路的霍尔排线。");
  }
  if (trio && trio->any_saturated()) {
    cli::note("★ 有通道位置读数已饱和（贴 ±327.67°）。绝对值不可信，");
    cli::note("  需要先做功能 4（标零）才能继续做位置控制。");
  }
  pausePrompt(once);
}

// ============================== 功能 4：标零 ==============================
void actSetZero(hands::ClawController& ctrl, const Options& /*opt*/, bool live, bool once) {
  cli::section("功能 4：电机标零位");

  cli::note("★ 固件语义（claw_control.c:843）：");
  cli::note("  ① 不转电机；② **一次清三路**，不能只标一路；");
  cli::note("  ③ 把当前物理位置定义为 0°；④ **只写 RAM**，掉电失效。");

  if (!live) {
    std::printf("\n");
    cli::note("演练模式/未加 --confirm：不发 SET_ZERO 帧。");
    cli::note("真实执行顺序：STOP → 等 0.5s → SET_ZERO → 读位置帧验证三路 ≈ 0°");
    pausePrompt(once);
    return;
  }

  auto trio = ctrl.readTrio(1.0);
  if (!trio) {
    cli::note("✗ 1s 内没收到位置帧，无法显示当前读数，也不该盲目标零。");
    pausePrompt(once);
    return;
  }
  cli::note("标零**前**的三路读数（这些位置马上会被定义成 0°）：");
  printTrio(*trio);
  cli::rule();
  cli::note("请先人工确认三路都在期望的开合位置上 —— 标错了读数就全乱了。");

  std::string err;
  if (ctrl.setZero(true, &err)) {
    cli::note("✅ 标零成功，行程区间已变为 0..120°。");
    cli::note("★ 记住：只写 RAM。下次给板子断电重启后必须**重新标零**，");
    cli::note("  否则下限仍是 -30°，check_target 会按未标零处理。");
  } else {
    std::printf("  ✗ 标零失败：%s\n", err.c_str());
    if (err.find("取消") != std::string::npos) {
      cli::note("（你自己取消的，没有任何副作用）");
    } else if (err.find("饱和") != std::string::npos) {
      cli::note("固件没接受标零：位置帧仍贴在 ±327.67°。");
    } else if (err.find("位置帧") != std::string::npos) {
      cli::note("命令可能发出去了，但回读验证失败 —— 先跑功能 3 确认在线。");
    } else {
      cli::note("回执 result 非 Ok 说明固件拒绝，检查是否在 MOVING / grip 状态。");
    }
  }
  pausePrompt(once);
}

// ============================== 功能 5：位置控制 ==============================
void actPosition(hands::ClawController& ctrl, const Options& opt, bool live, bool once) {
  cli::section("功能 5：位置控制（一次下发终点 + 反解固件轨迹速率）");

  cli::note("固件位置模式内部是**一阶线性斜坡**，没有五次多项式入口；");
  cli::note("本工具用反解 speed_drpm 把斜坡总时长压到你给的 T。");
  cli::rule();

  // ---- ① 目标位置 ----
  double target_deg = 0.0;
  if (!readDouble("目标位置（绝对角度 deg，已标零 0..120，未标零 -30..120）: ", &target_deg)) {
    std::printf("  已取消\n");
    pausePrompt(once);
    return;
  }

  // ---- ② 总时长 ----
  double t_request_s = 0.0;
  if (!readDouble("总时长 T（秒，例如 1.5）: ", &t_request_s)) {
    std::printf("  已取消\n");
    pausePrompt(once);
    return;
  }

  // ---- ③ 作用范围 ----
  uint8_t mask = opt.default_mask;
  std::printf("  作用范围 [7=三路 / 1=M1 / 2=M2 / 3=M3，回车用默认 %s]: ",
              pc::mask_text(opt.default_mask).c_str());
  std::fflush(stdout);
  {
    std::string line;
    if (!readLine(&line)) return;
    if (!line.empty()) {
      const uint8_t parsed = parseMaskInput(line);
      if (parsed == 0) {
        std::printf("  ✗ 无法解析作用范围 '%s'（例：7 / 1 / 2 / 3）\n", line.c_str());
        pausePrompt(once);
        return;
      }
      mask = parsed;
    }
  }
  if (!pc::firmware_supported_mask(mask)) {
    cli::note("⚠ %s 固件没有单帧支持，会拆成多条顺序执行（总时长会按条数成倍）。",
              pc::mask_text(mask).c_str());
  }

  // ---- ④ 读起点 ----
  double ref = 0.0;
  bool   any_saturated = false;
  if (live) {
    auto trio = ctrl.readTrio(1.0);
    if (!trio) {
      cli::note("✗ 1s 内没收到位置帧，无法确定起点，拒绝下发。");
      pausePrompt(once);
      return;
    }
    cli::note("当前三路读数：");
    printTrio(*trio);
    ref = pc::frame_reference_deg(trio->deg, mask);
    for (int m = 1; m <= 3; ++m) {
      if ((mask & (1u << (m - 1))) != 0 && trio->saturated[m - 1]) any_saturated = true;
    }
    cli::note("参考坐标（选中各路平均值）= %.2f°", ref);
  } else {
    cli::note("演练模式：读不到当前位置，下面按参考坐标 0.00° 演示计算。");
  }

  const double delta_deg = target_deg - ref;
  const double checked_ref = live ? ref : 0.0;

  // ---- ⑤ 行程校验 ----
  const auto check = pc::check_target(checked_ref, delta_deg, opt.common.zeroed, any_saturated);
  if (!check.ok()) {
    cli::rule();
    cli::note("✗ 目标不可发送：%s", check.verdict_text());
    cli::note("  当前 %.2f°，目标 %.2f°，增量 %+.2f°", checked_ref, target_deg, delta_deg);
    cli::note("  本次允许区间 %.1f..%.1f°（%s）", check.allowed_lo, check.allowed_hi,
              opt.common.zeroed ? "已标零" : "未标零");
    cli::note("  从当前坐标出发允许的增量范围 %+.2f .. %+.2f°", check.min_delta,
              check.max_delta);
    if (check.verdict == pc::TargetVerdict::TooSmall) {
      cli::note("  最小可动步长 %.3f°（5 个霍尔计数）。", pc::kMinDeltaDeg);
    }
    if (check.verdict == pc::TargetVerdict::Saturated) {
      cli::note("  先做功能 4（标零），否则真实位置不可知。");
    }
    pausePrompt(once);
    return;
  }

  // ---- ⑥ 速度反解 ----
  const int min_drpm = static_cast<int>(std::lround(ctrl.config().min_speed_rpm() * 10.0));
  const int max_drpm = static_cast<int>(std::lround(ctrl.config().max_speed_rpm() * 10.0));
  const SpeedPlan plan = planSpeed(delta_deg, t_request_s, min_drpm, max_drpm);
  const double     mag_deg = std::fabs(delta_deg);
  const double     t_lo_s  = mag_deg * 10000.0 / (6.0 * static_cast<double>(max_drpm)) / 1000.0;
  const double     t_hi_s  = mag_deg * 10000.0 / (6.0 * static_cast<double>(min_drpm)) / 1000.0;
  if (!plan.ok) {
    cli::note("✗ %s", plan.reject_note);
    pausePrompt(once);
    return;
  }
  // ---- ⑦ 打印执行计划 ----
  cli::rule();
  std::printf("  执行计划\n");
  std::printf("    起点坐标      : %.2f°\n", checked_ref);
  std::printf("    目标坐标      : %.2f°\n", target_deg);
  std::printf("    增量 Δ        : %+.2f°\n", delta_deg);
  std::printf("    作用范围      : %s (mask=0x%02X)\n", pc::mask_text(mask).c_str(), mask);
  std::printf("    要求总时长 T  : %.3f s\n", plan.t_request_s);
  std::printf("    反解 drpm_raw : %.2f\n", plan.drpm_raw);
  std::printf("    实际 speed    : %d drpm = %.1f rpm\n", plan.drpm, plan.speed_rpm);
  std::printf("    固件轨迹时长  : %.3f s\n", plan.t_actual_s);
  std::printf("    该位移可达窗口: [%.3f, %.3f] s（受 %d..%d drpm 限制）\n", t_lo_s, t_hi_s,
              min_drpm, max_drpm);
  if (plan.clamped || std::fabs(plan.t_actual_s - plan.t_request_s) > 0.001) {
    std::printf("    ⚠ %s\n", plan.clamped ? plan.clamp_note : "取整导致微小偏差");
    std::printf("      → 你要求 %.3fs，实际 %.3fs（固件只认 %d..%d drpm 整数）\n",
                plan.t_request_s, plan.t_actual_s, min_drpm, max_drpm);
  }
  std::printf("    增量下限校验  : %.3f° ≥ %.3f° ✓\n", std::fabs(delta_deg), pc::kMinDeltaDeg);
  const auto legs = pc::split_move_masks(mask);
  if (legs.size() > 1) {
    std::printf("    ⚠ 需拆成 %zu 条顺序执行，墙钟总时长 ≈ %.3f s\n", legs.size(),
                plan.t_actual_s * static_cast<double>(legs.size()));
  }
  cli::rule();

  if (!live) {
    cli::note("演练模式：以下是将要发送的帧（不打开总线）");
    printMoveFrames(mask, delta_deg, plan.speed_rpm);
    pausePrompt(once);
    return;
  }

  if (!confirmNow("下发这条位置命令")) {
    std::printf("  已取消\n");
    pausePrompt(once);
    return;
  }

  // ---- ⑧ 下发 ----
  std::string err;
  cli::throwIfInterrupted();
  const auto outcome = ctrl.moveAbsolute(target_deg, mask, plan.speed_rpm, true, &err);

  cli::rule();
  std::printf("  结果：%s\n", outcome.kind_name());
  std::printf("    实际用时    : %.2f s\n", outcome.elapsed_s);
  std::printf("    霍尔边沿    : %d\n", outcome.hall_edges);
  for (int i = 0; i < 3; ++i) {
    if ((outcome.motor_mask & (1u << i)) == 0) continue;
    std::printf("    M%d  %.2f° → %.2f°  （Δ %+.2f°）\n", i + 1, outcome.start_deg[i],
                outcome.end_deg[i], outcome.end_deg[i] - outcome.start_deg[i]);
  }
  if (!outcome.detail.empty()) std::printf("    说明        : %s\n", outcome.detail.c_str());
  if (!err.empty() && outcome.kind != hands::MoveOutcome::Kind::Reached) {
    std::printf("    错误        : %s\n", err.c_str());
  }

  switch (outcome.kind) {
    case hands::MoveOutcome::Kind::Reached:
      cli::note("✅ 到位。");
      break;
    case hands::MoveOutcome::Kind::Stalled:
      cli::rule();
      cli::note("堵转已断电（M%d）。最常见原因是 PID 组不对：", outcome.stalled_motor);
      cli::note("  第 1 组的 max_pwm 只有 100‰，带载根本转不动。");
      cli::note("  用功能 2 查真实组号；用 test_params 看/调 max_pwm。");
      cli::note("  也可能是机械卡死 / 负载过大 / 速度给太快。");
      break;
    case hands::MoveOutcome::Kind::Timeout:
      cli::rule();
      cli::note("超时已停机。预算时间 = |Δ|/(rpm*6) + 10s，上限 14s。");
      cli::note("  检查实际转角是否远小于预期（打滑 / 力矩不够）。");
      break;
    case hands::MoveOutcome::Kind::Refused:
      cli::rule();
      cli::note("固件拒绝。BUSY = 还在 MOVING 或 300ms 换向静默没满；");
      cli::note("  RANGE = 越界；INVALID = 该路未标定；FAULT = 有故障位没清。");
      cli::note("  先跑功能 1 清故障，再等 0.5s 重试。");
      break;
    case hands::MoveOutcome::Kind::Skipped:
      cli::note("没有下发（参数校验未通过）。");
      break;
    case hands::MoveOutcome::Kind::Aborted:
      cli::note("动作被新指令中断（已停机并度过换向静默期）。");
      break;
  }

  // 收尾：等静默期，保证下一条命令不会被 BUSY 拒。
  cli::note("等 %.2fs 换向静默期 ...", ctrl.config().direction_settle_s);
  ctrl.settle(-1.0);
  pausePrompt(once);
}

// ============================== 菜单 ==============================
void printMenu(bool live) {
  cli::section("手爪交互菜单");
  std::printf("  1   清除故障码\n");
  std::printf("  2   检测驱动组号 + 电机 CAN ID\n");
  std::printf("  3   检查电机是否在线\n");
  std::printf("  4   电机标零位\n");
  std::printf("  5   位置控制（输入目标位置 + 总时长）\n");
  std::printf("  0   退出\n");
  cli::rule();
  if (!live) {
    std::printf("  ⚠ 演练模式：未加 --confirm，不会打开总线、不会发送任何帧。\n");
    cli::rule();
  }
  std::printf("  请选择 [0-5]: ");
  std::fflush(stdout);
}

int dispatch(int choice, hands::ClawController& ctrl, const Options& opt, bool live, bool once) {
  switch (choice) {
    case 1: actClearFault(ctrl, opt, live, once);   return 0;
    case 2: actShowIds(ctrl, opt, live, once);      return 0;
    case 3: actProbeOnline(ctrl, opt, live, once);  return 0;
    case 4: actSetZero(ctrl, opt, live, once);      return 0;
    case 5: actPosition(ctrl, opt, live, once);     return 0;
    default: break;
  }
  std::printf("  ✗ 没有这个选项：%d\n", choice);
  return 1;
}

int menuLoop(hands::ClawController& ctrl, const Options& opt, bool live) {
  if (opt.once != 0) {
    return dispatch(opt.once, ctrl, opt, live, true);
  }
  while (true) {
    cli::throwIfInterrupted();
    printMenu(live);

    std::string line;
    if (!readLine(&line)) {
      std::printf("\n（输入结束，退出）\n");
      return 0;
    }
    if (line.empty()) continue;

    long choice = 0;
    try {
      choice = cli::parseLong(line.c_str(), "选项");
    } catch (const std::exception& e) {
      std::printf("  ✗ %s\n", e.what());
      continue;
    }
    if (choice == 0) {
      std::printf("  退出。\n");
      return 0;
    }
    try {
      dispatch(static_cast<int>(choice), ctrl, opt, live, false);
    } catch (const std::exception& e) {
      // 单个动作抛异常不该把整个菜单带走（中断除外）。
      if (hands::g_interrupt) throw;
      std::printf("\n  ✗ 动作失败：%s\n", e.what());
      pausePrompt(false);
    }
  }
}

// ============================== 用法 ==============================
void printHelp() {
  std::printf(
      "claw_menu —— 手爪交互式菜单工具\n"
      "\n"
      "用法：\n"
      "  ./build/claw_menu [选项]\n"
      "\n"
      "选项（与 tests/ 下其它脚本一致）：\n"
      "  --channel NAME    CAN 通道，默认 can0\n"
      "  --base ID         固件基址 11..120，默认 11\n"
      "  --group N         profile group 1..4，默认 1\n"
      "                    ★ 只影响上位机挑哪套 PID 预设做校验，\n"
      "                      真正生效的是固件固化的组号（功能 2 可查）。\n"
      "  --speed RPM       位置模式默认名义速度（功能 5 会自己反解覆盖）\n"
      "  --zeroed          声明固件已标零（行程下限从 -30° 变 0°）\n"
      "  --motors COMB     功能 5 的默认作用范围，如 7 / 1 / 12\n"
      "  --log PATH        写 CSV 日志（16 列，与 claw_logger 一致）\n"
      "  --once N          不交互，直接执行第 N 项后退出（便于脚本化/自测）\n"
      "  --confirm         ★ 真的打开总线并发帧。不加则全程演练\n"
      "  --dry-run         连总线都不打开，只打印计划\n"
      "  -h, --help        打印本帮助\n"
      "\n"
      "菜单：\n"
      "  1  清除故障码        —— 打印当前故障位后发 CLEAR_FAULT（最多重试 3 次）\n"
      "  2  驱动组号 + CAN ID —— 读 PARAM_GET id=13 ch=0，并列出 base..base+5\n"
      "  3  检查电机在线      —— 位置帧 + 诊断帧霍尔码，逐路给结论\n"
      "  4  电机标零          —— 一次清三路，只写 RAM，掉电失效\n"
      "  5  位置控制          —— 输入目标角度 + 总时长，反解 speed_drpm 后下发\n"
      "\n"
      "为什么功能 5 不做五次多项式逐点下发：\n"
      "  固件位置模式内部是一阶线性斜坡（claw_control.c:1176），且 MOVING 时\n"
      "  直接回 BUSY、霍尔 ISR 每个边沿刷新 300ms 换向静默 —— 逐点下发物理上\n"
      "  走不通。改为一次下发终点 + 反解 speed_drpm 精确控时。\n"
      "\n"
      "示例：\n"
      "  ./build/claw_menu --help                       # 看这份帮助\n"
      "  ./build/claw_menu                              # 演练模式，什么都不发\n"
      "  ./build/claw_menu --confirm --group 2          # 真机交互\n"
      "  ./build/claw_menu --confirm --once 3           # 只做一次在线检查\n");
}

// ============================== 参数解析 ==============================
Options parseArgs(int argc, char** argv) {
  Options opt;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (cli::handleCommon(arg, argc, argv, &i, &opt.common)) continue;
    if (arg == "--log") {
      if (i + 1 >= argc) throw std::invalid_argument("--log 需要一个路径");
      opt.log_path = argv[++i];
      continue;
    }
    if (arg == "--motors") {
      if (i + 1 >= argc) throw std::invalid_argument("--motors 需要一个组合，如 7 / 1 / 12");
      const uint8_t mask = parseMaskInput(argv[++i]);
      if (mask == 0) throw std::invalid_argument("--motors 无法解析，例：7 / 1 / 2 / 3 / 12");
      opt.default_mask = mask;
      continue;
    }
    if (arg == "--once") {
      if (i + 1 >= argc) throw std::invalid_argument("--once 需要一个 1..5 的编号");
      const long v = cli::parseLong(argv[++i], "--once");
      if (v < 1 || v > 5) throw std::invalid_argument("--once 必须是 1..5");
      opt.once = static_cast<int>(v);
      continue;
    }
    throw std::invalid_argument("未知参数 '" + arg + "'，用 --help 查看用法");
  }
  return opt;
}

void printBanner(const Options& opt) {
  cli::section("HANDS 手爪菜单工具");
  cli::printCommon(opt.common);
  std::printf("  日志文件      : %s\n", opt.log_path.empty() ? "（不写）" : opt.log_path.c_str());
  std::printf("  默认作用范围  : %s (mask=0x%02X)\n", pc::mask_text(opt.default_mask).c_str(),
              opt.default_mask);
  std::printf("  执行模式      : %s\n",
              (opt.common.confirm && !opt.common.dry_run) ? "★ 真机（会发帧）"
                                                          : "演练（不发任何帧）");
  if (opt.once != 0) std::printf("  单次执行      : 第 %d 项\n", opt.once);
  cli::printSafetyFooter();
}

// ============================== 主流程 ==============================
int run(const Options& opt) {
  hands::ClawConfig cfg = hands::ClawConfig::forGroup(opt.common.group);
  cfg.can_channel       = opt.common.channel;
  cfg.base_id           = static_cast<uint16_t>(opt.common.base_id);
  cfg.profile_group     = opt.common.group;

  hands::ClawController ctrl(cfg);
  ctrl.setZeroed(opt.common.zeroed);

  const bool live = opt.common.confirm && !opt.common.dry_run;

  hands::ClawLogger logger(opt.log_path, static_cast<uint16_t>(opt.common.base_id));

  if (live) {
    std::string error;
    if (!ctrl.open(&error)) {
      std::fprintf(stderr, "✗ 打不开 %s：%s\n", cfg.can_channel.c_str(), error.c_str());
      std::fprintf(stderr, "  提示：can0 需要先 up（由你自己执行，本工具不动网络配置）。\n");
      return 1;
    }
    if (logger.isOpen()) {
      ctrl.setLogger(&logger);
      std::printf("日志 → %s\n", logger.filename().c_str());
    } else if (!opt.log_path.empty()) {
      std::fprintf(stderr, "⚠ 打不开日志 %s，继续无日志\n", opt.log_path.c_str());
    }
  }

  int rc = 0;
  try {
    rc = menuLoop(ctrl, opt, live);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "\n✗ %s\n", e.what());
    rc = 2;
  }

  if (live) {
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
  }
  return rc;
}

}  // namespace

int main(int argc, char** argv) {
  hands::install_interrupt_handler();
  try {
    const Options opt = parseArgs(argc, argv);
    if (opt.common.help) {
      printHelp();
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
