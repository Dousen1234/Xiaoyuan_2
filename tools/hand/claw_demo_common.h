// =============================================================================
//  claw_demo_common.h  ——  手爪交互程序共用助手（header-only）
//
//  从 tools/hand/claw_demo.cpp 抽出来的可复用部分，供 claw_demo 与
//  claw_timing 共用，保证两边的「开机自检 / 故障门 / 状态打印」行为完全一致。
//
//  ┌──────────────────────────────────────────────────────────────────────────┐
//  │  提供                                                                     │
//  ├──────────────────────────────────────────────────────────────────────────┤
//  │  · 带心跳的行输入：waitLine / confirmNow / readLine / LineState            │
//  │  · 反馈与状态打印：refreshStatus / printStatus / printTrioNow              │
//  │  · 参数打印：printReadableParams（含 ParamMeta 元数据表）                  │
//  │  · 故障排查提示：printCommChecklist / printClearFaultHints                 │
//  │  · 开机自检：runSelfCheck（通讯 → 清故障 → 读参数 → 确认 → 张开 → 标零）   │
//  │  · 动作前故障门：ensureReadyForMotion                                     │
//  └──────────────────────────────────────────────────────────────────────────┘
//
//  ★ 全部 inline：多份 TU 引用不会重复定义。
//  ★ 不包含 actOpen / actGrip / 菜单：那些是 claw_demo 自己的交互策略。
// =============================================================================
#pragma once

#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <poll.h>
#include <string>

#include "../../tests/hand/test_common.h"

namespace cli   = hands::cli;
namespace pc    = posctrl;
namespace proto = hands2can;

namespace hands {
namespace clawdemo {

// ============================== 输入小工具 ==============================
inline void refreshStatus(hands::ClawController& ctrl, double seconds);   // 见下文「反馈打印」

/// 读一整行（去掉行尾换行和首尾空白）。返回 false 表示 stdin 已关闭。
inline bool readLine(std::string* out) {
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

enum class LineState { Ok, Eof, Interrupted };

/// 读一行用户输入，**等待期间持续喂心跳**。
/// ★ 为什么不能直接阻塞在 fgets 上：固件在 MOVING 或 grip_active 时，只要 500ms
///   收不到任何命令就 latch_fault(COMM_TIMEOUT) 并 stop_all() —— 夹紧之后停在菜单
///   超过 500ms，夹爪会自己松开。所以等待输入期间必须继续发心跳。
/// ★ stdin 处于规范（行缓冲）模式时，poll() 只有在一整行可用时才报可读，
///   因此这里是「poll 50ms 超时就喂一次心跳」，既不会截断输入也不会忙等。
inline LineState waitLine(hands::ClawController& ctrl, const std::string& prompt, std::string* out) {
  std::printf("%s", prompt.c_str());
  std::fflush(stdout);
  while (!hands::interrupted()) {
    struct pollfd pfd {};
    pfd.fd     = STDIN_FILENO;
    pfd.events = POLLIN;
    const int rc = ::poll(&pfd, 1, 50);
    if (rc < 0) {
      if (errno == EINTR) continue;   // Ctrl+C：循环条件会看到 interrupted()
      return LineState::Eof;
    }
    if (rc == 0) {
      refreshStatus(ctrl, 0.05);       // 只喂心跳 + 收反馈，不发动作命令
      continue;
    }
    return readLine(out) ? LineState::Ok : LineState::Eof;
  }
  return LineState::Interrupted;
}

/// 危险动作前的就地确认。只有输入 y / Y / yes / YES 才返回 true。
inline bool confirmNow(hands::ClawController& ctrl, const char* what) {
  std::string line;
  if (waitLine(ctrl, hands2can::sfmt("  ⚠ 即将%s。输入 y 回车执行，其它任何输入都取消: ", what),
               &line) != LineState::Ok) {
    std::printf("\n");
    return false;
  }
  return line == "y" || line == "Y" || line == "yes" || line == "YES";
}

inline std::string toLower(const std::string& text) {
  std::string out;
  out.reserve(text.size());
  for (char ch : text) out += static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  return out;
}

// ============================== 反馈 / 状态打印 ==============================
/// 采一小段反馈（只喂心跳、只读）。有故障时 monitor() 会立刻返回 false，
/// 这里故意丢弃返回值 —— 目的只是把 last_status_ 刷到最新。
inline void refreshStatus(hands::ClawController& ctrl, double seconds) {
  try {
    std::string ignored;
    ctrl.monitor(seconds, ctrl.logger(), &ignored);
  } catch (const std::exception&) {
    // 中断 / 采样失败都不影响后面读 lastStatus()
  }
}

inline void printStatus(const hands::ClawController& ctrl) {
  const auto* st = ctrl.lastStatus();
  if (st == nullptr) {
    cli::note("状态       : （还没收到任何状态帧）");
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

/// 打印三路角度。
/// ★ 用 monitor() 采一小段再读 lastPosition()，不要直接 readTrio()：
///   readTrio() 的等待循环不发心跳，若当时固件处于 MOVING / grip_active，
///   1s 的等待会超过 500ms 命令看门狗，反而自己把固件推进 COMM_TIMEOUT。
inline void printTrioNow(hands::ClawController& ctrl) {
  refreshStatus(ctrl, 0.1);
  const auto* pos = ctrl.lastPosition();
  if (pos == nullptr) {
    cli::note("三路角度   : （没收到位置帧）");
    return;
  }
  std::printf("  三路角度   :\n");
  for (int m = 1; m <= 3; ++m) {
    std::printf("    M%d  %10.2f°%s\n", m, pos->angles_deg[m - 1],
                pc::position_saturated(pos->angles_deg[m - 1]) ? "   ← ★ 读数已饱和，不可信"
                                                               : "");
  }
}

// ============================== 参数元数据 ==============================
/// 18 个参数的名称与建议区间（与 tests/test_params.cpp 保持一致）。
struct ParamMeta {
  uint8_t     id;
  const char* name;
  const char* unit;
  int         min_v;
  int         max_v;
};

inline const ParamMeta kParamMeta[] = {
    {1,  "kp（比例）",            "x10",   0, 500},
    {2,  "ki（积分）",            "x10",   0, 500},
    {3,  "kd（微分）",            "x10",   0, 500},
    {4,  "integral_limit",        "",      0, 700},
    {5,  "minimum PWM",           "‰",     0, 1000},
    {6,  "maximum PWM",           "‰",     1, 1000},
    {7,  "startup PWM",           "‰",     0, 1000},
    {8,  "startup_counts",        "counts",1, 100},
    {9,  "startup_ms",            "ms",    10, 800},
    {10, "global_seek PWM",       "‰",     0, 1000},
    {11, "seek_stall_ms",         "ms",    100, 2000},
    {12, "seek_timeout_ms",       "ms",    2500, 15000},
    {13, "profile_group（只读）", "",      1, 12},
    {14, "grip PWM",              "‰",     0, 1000},
    {15, "grip_stall_ms",         "ms",    100, 2000},
    {16, "grip_timeout_ms",       "ms",    2500, 15000},
    {17, "seek PWM",              "‰",     0, 1000},
    {18, "hold PWM",              "‰",     0, 1000},
};

inline const ParamMeta* metaOf(uint8_t id) {
  for (const auto& m : kParamMeta) {
    if (m.id == id) return &m;
  }
  return nullptr;
}

/// 打一行「用途 / M1 / M2 / M3」的占空比（值 < 0 表示没读到）。
inline void printDutyRow(const char* label, int v1, int v2, int v3) {
  std::printf("  %-20s", label);
  const int vals[3] = {v1, v2, v3};
  for (int v : vals) {
    if (v < 0) std::printf(" %8s", "—");
    else std::printf(" %8d", v);
  }
  std::printf("\n");
}

/// 按固件的 channel/id 配对规则读参数，只发合法组合，并把每格结果如实打印。
inline void printReadableParams(hands::ClawController& ctrl) {
  cli::section("电机参数读取（只发固件支持的合法组合）");

  // 固件 parameter_read() 的 channel==0 分支只认这 6 个 id。
  const uint8_t kGlobalIds[] = {10, 11, 12, 13, 15, 16};
  // channel 1..3 分支只认这 12 个 id。
  const uint8_t kPerMotorIds[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 14, 17, 18};

  int  global_ok = 0, global_total = 0;
  int  per_ok = 0, per_total = 0;
  std::string global_failed;
  std::string per_failed;

  // 占空比单独汇总（用户最关心这一组）。
  int16_t seek_global  = -1;
  int16_t seek_pwm[3]  = {-1, -1, -1};
  int16_t grip_pwm[3]  = {-1, -1, -1};
  int16_t hold_pwm[3]  = {-1, -1, -1};

  // ---- 1. 全局参数：channel = 0 ----
  std::printf("\n[1] 全局参数：channel=0（三路共用同一个值）\n");
  std::printf("%-4s %-26s %-8s %10s\n", "ID", "参数", "单位", "值");
  cli::rule();
  for (uint8_t id : kGlobalIds) {
    ++global_total;
    int16_t     v   = 0;
    std::string err;
    const bool  ok  = ctrl.paramGet(id, 0, &v, &err);
    const ParamMeta* meta = metaOf(id);
    std::printf("%-4u %-26s %-8s", static_cast<unsigned>(id), meta ? meta->name : "?",
                meta ? meta->unit : "?");
    if (ok) {
      ++global_ok;
      const bool out = meta != nullptr && (v < meta->min_v || v > meta->max_v);
      std::printf(" %9d%s\n", static_cast<int>(v), out ? "!" : " ");
      if (id == 10) seek_global = v;
    } else {
      std::printf(" %10s\n", "—");
      if (!global_failed.empty()) global_failed += ", ";
      global_failed += std::to_string(static_cast<unsigned>(id));
    }
  }
  cli::rule();

  // ---- 2. 单路参数：channel = 1..3 ----
  std::printf("\n[2] 单路参数：channel=1..3（M1/M2/M3 三列）\n");
  std::printf("%-4s %-26s %-8s %10s %10s %10s\n", "ID", "参数", "单位", "M1", "M2", "M3");
  cli::rule();
  for (uint8_t id : kPerMotorIds) {
    const ParamMeta* meta = metaOf(id);
    std::printf("%-4u %-26s %-8s", static_cast<unsigned>(id), meta ? meta->name : "?",
                meta ? meta->unit : "?");
    for (int ch = 1; ch <= 3; ++ch) {
      ++per_total;
      int16_t     v   = 0;
      std::string err;
      if (ctrl.paramGet(id, ch, &v, &err)) {
        ++per_ok;
        const bool out = meta != nullptr && (v < meta->min_v || v > meta->max_v);
        std::printf(" %9d%s", static_cast<int>(v), out ? "!" : " ");
        if (id == 17) seek_pwm[ch - 1] = v;
        else if (id == 14) grip_pwm[ch - 1] = v;
        else if (id == 18) hold_pwm[ch - 1] = v;
      } else {
        std::printf(" %10s", "—");
        if (!per_failed.empty()) per_failed += ", ";
        per_failed += "id=" + std::to_string(static_cast<unsigned>(id)) + " ch=" +
                      std::to_string(ch);
      }
    }
    std::printf("\n");
  }
  cli::rule();
  std::printf("  「!」= 超出建议区间（固件可能仍接受，但行为不一定符合预期）\n\n");

  // ---- 3. 占空比汇总 ----
  std::printf("[3] 占空比一览（‰，1000‰ = 满占空）\n");
  std::printf("  %-20s %8s %8s %8s\n", "purpose", "M1", "M2", "M3");
  cli::rule();
  printDutyRow("seek_global(id=10)", seek_global, seek_global, seek_global);
  printDutyRow("seek_pwm(id=17)", seek_pwm[0], seek_pwm[1], seek_pwm[2]);
  printDutyRow("grip_pwm(id=14)", grip_pwm[0], grip_pwm[1], grip_pwm[2]);
  printDutyRow("hold_pwm(id=18)", hold_pwm[0], hold_pwm[1], hold_pwm[2]);
  cli::rule();
  cli::note("seek_pwm  : SEEK_OPEN 每路的驱动占空比");
  cli::note("grip_pwm  : GRIP 每路的驱动占空比（未触发 startup 时）");
  cli::note("hold_pwm  : 夹到位后保压用的占空比");
  cli::note("★ 这些都是固件 RAM 里的值，掉电恢复默认；改它们不需要重新烧录。");

  // ---- 4. 可读性汇总 ----
  std::printf("\n  可读性：全局 %d/%d 项，单路 %d/%d 格（合计 %d/%d 格）\n", global_ok,
              global_total, per_ok, per_total, global_ok + per_ok,
              global_total + per_total);
  if (!global_failed.empty())
    cli::note("全局读失败 id：%s", global_failed.c_str());
  if (!per_failed.empty())
    cli::note("单路读失败：%s", per_failed.c_str());
  cli::note("说明：18 个 id × 3 通道 = 54 格，但固件 parameter_read() 有配对规则 ——");
  cli::note("      ch=0 只认 id 10/11/12/13/15/16；ch=1..3 只认 id 1..9/14/17/18。");
  cli::note("      错配组合固件回 result=INVALID，所以上表只发合法组合。");
}

// ============================== 故障排查提示 ==============================
inline void printCommChecklist(const hands::ClawConfig& cfg) {
  cli::note("排查清单：");
  cli::note("  1) 驱动板是否上电、板载 LED 是否在闪");
  cli::note("  2) %s 是否已 up（由你自己执行：ip -details link show %s）",
            cfg.can_channel.c_str(), cfg.can_channel.c_str());
  cli::note("  3) 120Ω 终端电阻只应装在总线两端，不能每块板都装");
  cli::note("  4) 基地址是否正确（当前 %u，可用 claw_menu --once 2 查）",
            static_cast<unsigned>(cfg.base_id));
}

inline void printClearFaultHints() {
  cli::note("排查清单：");
  cli::note("  1) CAN 是否真的通（本程序前面已收到状态帧，说明基本通）");
  cli::note("  2) 只接了部分电机时，悬空通道霍尔读成 0x07 会让固件回 result=FAULT");
  cli::note("  3) 检查电机线 / 霍尔线是否插紧，尤其刚拆装过的通道");
  cli::note("  4) 清不掉故障时不要强行发动作命令");
}

// ============================== 开机自检 ==============================
/// 标准开机流程。返回 true 表示自检后半段（张开 + 标零）也走完了。
inline bool runSelfCheck(hands::ClawController& ctrl) {
  const hands::ClawConfig& cfg = ctrl.config();

  // ---------------- ① 通讯检查 ----------------
  cli::section("开机自检 ①：通讯检查");
  refreshStatus(ctrl, 0.6);
  const auto* st = ctrl.lastStatus();
  if (st == nullptr) {
    std::printf("  ✗ 0.6s 内没有收到任何状态帧 → 通讯不通\n");
    printCommChecklist(cfg);
    return false;
  }
  std::printf("  ✓ 已收到状态帧，通讯正常\n");
  printStatus(ctrl);

  // ---------------- ② 清除故障码 ----------------
  cli::section("开机自检 ②：清除故障码");
  bool        cleared   = false;
  std::string clear_err;
  for (int attempt = 1; attempt <= 3; ++attempt) {
    if (hands::interrupted()) {
      std::printf("  用户中断，自检中止。\n");
      return false;
    }
    std::printf("  第 %d/3 次发送 CLEAR_FAULT ... ", attempt);
    std::fflush(stdout);
    std::string err;
    if (ctrl.clearFault(&err)) {
      std::printf("OK\n");
      cleared = true;
      break;
    }
    std::printf("失败：%s\n", err.c_str());
    clear_err = err;
    refreshStatus(ctrl, 0.4);
  }
  if (cleared) {
    refreshStatus(ctrl, 0.4);
    printStatus(ctrl);
  } else {
    std::printf("  ✗ 清故障 3 次全部失败：%s\n", clear_err.c_str());
    printClearFaultHints();
  }

  // ---------------- ③ 读取电机参数 ----------------
  cli::section("开机自检 ③：读取电机参数");
  printReadableParams(ctrl);

  if (!cleared) {
    std::printf("\n  ✗ 清故障未通过 → 自检中止，不做任何动作。\n");
    std::printf("    修好后再输入 s 重跑开机自检。\n");
    return false;
  }

  // ---------------- ④ 等待键盘确认 ----------------
  cli::section("开机自检 ④：等待键盘确认");
  cli::note("接下来会让三指张开（SEEK_OPEN）并标零（SET_ZERO）。");
  cli::note("★ 请先确认：手爪行程内无人手、无障碍物、无夹持物。");
  cli::note("★ 三指张开后会以「机械限位」为参考点标零，此位置即 0°。");
  if (!confirmNow(ctrl, "让三指张开到机械限位")) {
    std::printf("  已取消 → 自检前半段（通讯/清故障/读参数）完成，未做任何动作。\n");
    return false;
  }

  // ---------------- ⑤ 张开（SEEK_OPEN） ----------------
  cli::section("开机自检 ⑤：张开三指（SEEK_OPEN，三路同帧同步）");
  {
    std::string ignored;
    ctrl.stop(&ignored);                                  // 清 grip_active
    ctrl.settle(cfg.direction_settle_s);                  // 过 300ms 换向静默窗

    const double wait_s = cfg.seek_timeout_ms / 1000.0 + 1.0;
    const double t0     = hands::now_seconds();
    std::string  err;
    const bool   ok = ctrl.seekOpen(pc::kAllMotorMask, true, &err, wait_s);
    const double dt = hands::now_seconds() - t0;

    refreshStatus(ctrl, 0.6);
    if (ok) {
      std::printf("  ✓ 三指已张开到机械限位（耗时 %.2fs）\n", dt);
    } else {
      std::printf("  ✗ 张开未确认到端点（耗时 %.2fs）：%s\n", dt, err.c_str());
      std::printf("    手指可能已经张开，继续标零前请先目视确认三指确实都在张开端。\n");
      if (!confirmNow(ctrl, "在这个位置继续标零")) {
        std::printf("  已取消标零 → 自检未完成。\n");
        return false;
      }
    }
    printTrioNow(ctrl);
    printStatus(ctrl);
  }

  // ---------------- ⑥ 标零（SET_ZERO） ----------------
  cli::section("开机自检 ⑥：标零（SET_ZERO，把当前位置定义为 0°）");
  {
    std::string err;
    // ★ require_confirm 传 false：本程序已在上一步收过用户确认，
    //   且 setZero(true) 会自己在内部 fgets 等 "SET_ZERO"，会把输入流吃乱。
    const bool ok = ctrl.setZero(false, &err);
    if (ok) {
      std::printf("  ✓ 标零完成：坐标区间现在为 0..120°\n");
    } else {
      std::printf("  ✗ 标零失败：%s\n", err.c_str());
      cli::note("标零失败时手爪不能做位置控制，但张开/夹紧仍可用。");
    }
    printTrioNow(ctrl);
    refreshStatus(ctrl, 0.4);
    printStatus(ctrl);
  }

  // ---------------- ⑦ 自检完成 ----------------
  cli::section("开机自检 ⑦：完成");
  cli::note("标准开机自检流程已走完。");
  cli::note("  当前状态：三指张开、零点已在张开端、区间 0..120°。");
  cli::note("  注意：零点只写 RAM，断电后必须重新标零。");
  {
    std::string ignored;
    waitLine(ctrl, "\n  回车返回主菜单 ... ", &ignored);
  }
  return true;
}

// ============================== 动作前状态门 ==============================
/// 动作前自查固件状态，若停在 FAULT 就先自动清故障。
///
/// ★ 为什么需要这一步：固件在 FAULT 态时 start_seek_open() / start_grip()
///   会在状态判断处直接返回 result=Fault（claw_control.c:454），三路 PWM
///   一次都不通 —— 表现就是「按了 o，手指一动不动，几乎立刻返回」。
/// ★ 为什么会进 FAULT：GRIP 之后 grip_active 常驻 true，保压期间手指在扇区
///   边界轻微抖动就会累积 3 个 reverse 边沿 → latch_fault(1<<motor)；或者
///   保压期间心跳断流 >500ms → latch_fault(COMM_TIMEOUT)。
/// ★ 所以每次动作前都要先把它救回来，而不是让动作直接被拒。
inline bool ensureReadyForMotion(hands::ClawController& ctrl, const char* what) {
  // 0.2s > 固件 100ms 的状态帧周期，保证读到的是最新状态而不是旧缓存。
  refreshStatus(ctrl, 0.2);
  const auto* st = ctrl.lastStatus();
  if (st == nullptr) return true;   // 没收到状态帧，交给后面的动作自己去报错
  if (st->state != proto::State::Fault && st->fault_mask == 0) return true;

  cli::note("检测到固件故障：状态=%s 故障位=0x%02X %s", proto::state_name(st->state),
            static_cast<unsigned>(st->fault_mask), proto::fault_text(st->fault_mask).c_str());
  cli::note("→ 固件在 FAULT 态会直接拒绝动作命令，先自动清故障再%s", what);

  std::string err;
  if (!ctrl.clearFault(&err)) {
    std::fprintf(stderr, "  ✗ 自动清故障失败：%s\n", err.c_str());
    std::fflush(stdout);
    printClearFaultHints();
    return false;   // 清不掉就别硬发动作命令
  }
  ctrl.settle(ctrl.config().direction_settle_s);
  refreshStatus(ctrl, 0.2);

  const auto* after = ctrl.lastStatus();
  if (after != nullptr && (after->state == proto::State::Fault || after->fault_mask != 0)) {
    std::fprintf(stderr, "  ✗ 清故障后故障位仍为 0x%02X %s\n",
                 static_cast<unsigned>(after->fault_mask),
                 proto::fault_text(after->fault_mask).c_str());
    std::fflush(stdout);
    cli::note("这类故障（霍尔通道悬空 / 接线不对）软件清不掉，需要查线，然后按 s 重跑自检。");
    return false;
  }
  cli::note("✓ 故障已清除，继续%s", what);
  return true;
}

}  // namespace clawdemo
}  // namespace hands
