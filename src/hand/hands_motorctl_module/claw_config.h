// =============================================================================
//  claw_config.h  ——  手爪驱动的全部可调参数（唯一集中管理点）
//
//  设计目标：把固件里散落在 claw_config.h / claw_profiles.h 的 30+ 个常量
//  全部显式搬到上位机侧的**一个结构体**里，配 4 个预设工厂。
//  上层任何代码都不许再出现魔法数字，一律读 ClawConfig。
//
//  ┌────────────────────────────────────────────────────────────────────────┐
//  │  ★ 两组参数必须分清归属                                                │
//  ├────────────────────────────────────────────────────────────────────────┤
//  │  「固件镜像参数」：真正生效在 MCU 里，上位机只是抄一份用来做限幅校验。    │
//  │     改这里的值**不会改变固件行为**，只改变上位机允许发出什么命令。       │
//  │     真正要改固件行为，必须用 PARAM_SET（见 ClawController::paramSet）   │
//  │     或重新烧录固件。                                                  │
//  │  「上位机参数」：真正由本程序决定，例如堵转窗口、心跳周期。             │
//  └────────────────────────────────────────────────────────────────────────┘
// =============================================================================
#pragma once

#include <array>
#include <cstdint>
#include <string>

namespace hands {

/// 一路电机的 PID 配置，镜像固件 ClawPidConfig。
/// 固件里共 12 组（fingers × group），上位机只关心当前 group 的前 3 路。
struct ClawPidConfig {
  double kp             = 12.0;
  double ki             = 0.0;
  double kd             = 0.0;
  double integral_limit = 150.0;
  int    min_pwm        = 100;   ///< ‰
  int    max_pwm        = 100;   ///< ‰
  int    startup_pwm    = 100;   ///< ‰
  int    startup_counts = 2;
  int    startup_ms     = 400;
};

struct ClawConfig {
  // ========================== 1. 通讯 ==========================
  std::string can_channel = "can0";     ///< can0..can3 对应四只手爪
  int         can_bitrate = 1000000;    ///< 固件固定 1 Mbit/s
  uint16_t    base_id     = 11;         ///< 固件默认 11，可 11..120
  int         profile_group = 1;        ///< 固件 CLAW_PROFILE_GROUP，1..12

  // ========================== 2. 机械换算 ==========================
  //  ★ 这几个是固件常量，上位机抄一份用于把「角秒」换算成「霍尔计数」，
  //    以及反推「走这么多度至少需要多少霍尔边沿」来做堵转判定。
  double gear_ratio_total = 628.5;      ///< CLAW_TOTAL_GEAR_RATIO_X1000 = 628500
  int    pole_pairs       = 1;          ///< CLAW_MOTOR_POLE_PAIRS
  int    pwm_period_ticks = 3600;       ///< CLAW_PWM_PERIOD_TICKS（20kHz @72MHz）
  /// 每路的霍尔计数方向符号。装配方向相反时置 -1。
  std::array<int, 3> hall_count_sign = {1, 1, 1};
  /// 每路的 DIR 电平定义。0 = 正转时 DIR 输出低。
  std::array<int, 3> direction_high  = {0, 0, 0};

  /// 一个霍尔计数对应多少度：360 / (6 × 628.5) ≈ 0.095466°。
  /// 6 = 每电周期 6 个换相状态；628.5 = 减速比。
  double degPerHallCount() const { return 360.0 / (6.0 * gear_ratio_total); }

  // ========================== 3. 行程限幅（固件镜像） ==========================
  double min_target_deg          = 0.0;     ///< CLAW_MIN_TARGET_MDEG = 0
  double max_target_deg          = 120.0;   ///< CLAW_MAX_TARGET_MDEG = 120000
  double prezero_min_target_deg  = -30.0;   ///< CLAW_PREZERO_MIN_TARGET_MDEG = -30000
  int    position_deadband_counts = 1;      ///< CLAW_POSITION_DEADBAND_COUNTS

  /// 位置帧的 int16 上限：clamp_i16(CountsToAngleMilliDeg(...)/10)。
  /// 累计超过这个角度后位置帧永久贴边，见 position_ctrl_logic.h 的饱和判定。
  double position_saturation_deg = 327.67;
  /// 到这个角度就开始告警（留 7.67° 余量）。
  double saturation_warn_deg     = 320.0;

  // ========================== 4. 占空比（固件镜像） ==========================
  int pwm_safe_max_permille = 1000;   ///< CLAW_PWM_SAFE_MAX_PERMILLE
  int jog_duty_permille     = 200;    ///< CLAW_JOG_DUTY_PERMILLE
  int run_in_duty_permille  = 1000;   ///< CLAW_RUN_IN_DUTY_PERMILLE
  int seek_duty_permille    = 900;    ///< CLAW_SEEK_DUTY_PERMILLE

  // ========================== 5. 时间（固件镜像） ==========================
  int control_period_ms       = 10;     ///< CLAW_CONTROL_PERIOD_MS
  int command_watchdog_ms     = 500;    ///< CLAW_COMMAND_WATCHDOG_MS
  int stall_timeout_ms        = 800;    ///< CLAW_STALL_TIMEOUT_MS（固件侧）
  int move_timeout_ms         = 15000;  ///< CLAW_MOVE_TIMEOUT_MS
  int seek_no_progress_ms     = 500;    ///< CLAW_SEEK_NO_PROGRESS_MS
  int seek_timeout_ms         = 5000;   ///< CLAW_SEEK_TIMEOUT_MS
  int direction_settle_ms     = 20;     ///< CLAW_DIRECTION_SETTLE_MS
  int direction_quiet_ms      = 300;    ///< CLAW_DIRECTION_QUIET_MS
  int jog_duration_ms         = 200;    ///< CLAW_JOG_DURATION_MS
  int jog_max_counts          = 10;     ///< CLAW_JOG_MAX_COUNTS
  int jog_m6_dir0_max_counts  = 30;     ///< CLAW_JOG_M6_DIR0_MAX_COUNTS
  int sync_fault_counts       = 150;    ///< CLAW_SYNC_FAULT_COUNTS
  int sync_fault_time_ms      = 2000;   ///< CLAW_SYNC_FAULT_TIME_MS
  int feedback_period_ms      = 20;     ///< 位置/诊断帧周期
  int status_period_ms        = 100;    ///< 状态帧周期
  int hold_cld_reset_period_ms = 1000;  ///< HOLD 期间 CLD 重置间隔
  int hold_cld_reset_pulse_ms  = 20;    ///< CLD 重置脉冲宽度

  // ---- 寻端 / 夹持 / 保持的每路占空比（固件镜像，ClawControl_Init 里写死）----
  // 与 driver/firmware/App/Src/claw_control.c 的 ClawControl_Init() 保持同步
  int grip_no_progress_ms = 500;   ///< grip 的堵转判定窗口
  int grip_timeout_ms     = 5000;  ///< grip 总期限
  std::array<int, 3> seek_duty = {1000, 1000, 1000};  ///< 寻端占空比（‰），三路一致
  std::array<int, 3> grip_duty = {950, 950, 950};     ///< 夹持占空比（‰），三路一致
  std::array<int, 3> hold_duty = {950, 950, 950};     ///< 夹持到位后的保压占空比（‰）

  // ========================== 6. 速度（固件镜像） ==========================
  double default_speed_drpm = 40.0;   ///< CLAW_DEFAULT_SPEED_DRPM = 40 → 4.0 rpm
  double min_speed_drpm     = 40.0;   ///< CLAW_MIN_SPEED_DRPM = 40 → 4.0 rpm
  double max_speed_drpm     = 170.0;  ///< CLAW_MAX_SPEED_DRPM = 170 → 17.0 rpm
  /// 合法的 rpm 区间（固件收 deci-rpm，所以是 4.0..17.0）。
  double min_speed_rpm() const { return min_speed_drpm / 10.0; }
  double max_speed_rpm() const { return max_speed_drpm / 10.0; }

  // ========================== 7. PID（每路一份） ==========================
  /// 固件 claw_profiles.h 的 claw_module_profiles[12]，按 (group-1)*3+motor 取。
  /// 只有 group 2 那三行（module 4/5/6）是 full PWM range，其余 group 是 100‰ 恒定。
  std::array<ClawPidConfig, 12> modules = {{
      {12, 0, 0, 150, 100, 100, 100, 2, 400},   ///<  1：group 1 M1
      {12, 0, 0, 150, 100, 100, 100, 2, 400},   ///<  2：group 1 M2
      {12, 0, 0, 150, 100, 100, 100, 2, 400},   ///<  3：group 1 M3
      {12, 0, 0, 150, 100, 1000, 600, 2, 200},  ///<  4：group 2 M1，full PWM，60% startup
      {12, 20, 0, 150, 100, 1000, 600, 2, 200}, ///<  5：group 2 M2，PI 试验（未硬件验证）
      {12, 0, 0, 150, 100, 1000, 600, 2, 200},  ///<  6：group 2 M3，full PWM，60% startup
      {12, 0, 0, 150, 100, 100, 100, 2, 400},   ///<  7：group 3 M1
      {12, 0, 0, 150, 100, 100, 100, 2, 400},   ///<  8：group 3 M2
      {12, 0, 0, 150, 100, 100, 100, 2, 400},   ///<  9：group 3 M3
      {12, 0, 0, 150, 100, 100, 100, 2, 400},   ///< 10：group 4 M1
      {12, 0, 0, 150, 100, 100, 100, 2, 400},   ///< 11：group 4 M2
      {12, 0, 0, 150, 100, 100, 100, 2, 400},   ///< 12：group 4 M3
  }};

  // ========================== 8. 上位机侧参数 ==========================
  double heartbeat_s        = 0.2;   ///< 心跳周期，必须 < 0.5s 否则触发固件看门狗
  double direction_settle_s = 0.15;  ///< 停机后等换向静默期（固件 2026-12-08 起 QUIET=100ms）
  /// ★ 上位机侧核心安全窗口：比固件 800ms 更早，抢在固件 latch fault 之前断电。
  double stall_window_s     = 0.5;
  /// 单次位移的超时上限（固件 15s，上位机留 1s 余量）。
  double move_timeout_cap_s = 14.0;
  /// 状态帧/位置帧的等待超时。
  double feedback_timeout_s = 1.0;
  /// 命令被固件接受的最长等待时间。
  double command_ack_timeout_s = 1.5;

  // ========================== 9. 日志 ==========================
  std::string log_dir = "data_logger/logs/claw";   ///< CSV 输出目录

  // ========================== 辅助 ==========================
  /// 当前 group 下某一路的 PID 配置（1-based 电机号）。
  /// 镜像固件 runtime_profiles[motor] = claw_module_profiles[(group-1)*3 + motor]。
  const ClawPidConfig& activePid(int motor) const {
    const int group = (profile_group >= 1 && profile_group <= 4) ? profile_group : 1;
    const int m     = (motor >= 1 && motor <= 3) ? motor : 1;
    return modules[static_cast<size_t>((group - 1) * 3 + (m - 1))];
  }
  /// 兼容重载：不给电机号时取 M1。
  const ClawPidConfig& activePid() const { return activePid(1); }

  /// 固件的最小可动增量：5 个霍尔计数 ≈ 0.477°。
  double min_delta_deg() const { return degPerHallCount() * 5.0; }

  // ========================== 预设工厂 ==========================
  //  对应固件 claw_profiles.h 的 4 组已验证配置。
  //  ★ group 1 的 min_pwm == max_pwm == 100 → PID 输出被钉死在 100‰，
  //    带机械负载时很可能转不动，然后 500ms 就被上位机断电。
  static ClawConfig group1();
  static ClawConfig group2();
  static ClawConfig group3();
  static ClawConfig group4();

  /// 按 group 编号取预设；超出 1..4 返回 group1 的副本。
  static ClawConfig forGroup(int group);
};

}  // namespace hands