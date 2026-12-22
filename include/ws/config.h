// =============================================================================
//  config.h —— 参数装载（只在启动/非实时阶段执行，产物为定长 POD）
//
//  来源：params/legs_joint_params.json（从 Walking_System 原样拷贝，
//  A/B 腿 ff 系数不同，逐腿装载，不混用）。
// =============================================================================
#pragma once

#include <string>

#include "ws/types.h"
#include "ws/kinematics.h"

namespace ws {

struct JointConfig {
    std::string name;             ///< "Y1"/"P1"/"P2"/"Y2"
    bool is_p = false;            ///< P=锥齿轮 R2 + MPT 外编；Y=直驱 R1
    std::string motor_model;      ///< "3040"/"5060"
    uint32_t motor_id = 0;
    double R = 1.0;               ///< motor_output_per_joint
    double sign = 1.0;            ///< joint_to_motor_sign
    double kp = 0.0, kd = 0.0;    ///< 关节端口径
    double ki = 0.0;              ///< 积分（方案 5.4：小增益慢积分，默认见 loader）
    double ff_A = 0, ff_B = 0, ff_C = 0, ff_Fc = 0, ff_b = 0;
    double ff_deadband = 0.005;   ///< rad/s
    double ff_realign_rad = 0.5 * kDeg;
    double ff_extra = 0.0;        ///< feedforward_joint_nm
    double safety_scale = 1.0;
    double tau_clamp_motor = 0.0; ///< max_command_motor_torque_nm（发送钳位）
    double max_fb_current_a = 0.0;
    double max_fb_torque_motor = 0.0;
    double max_fb_speed_motor = 0.0;
    double q_min = 0.0, q_max = 0.0;         ///< rad
    double max_tracking_error = 10.0 * kDeg; ///< 故障停机门（最后一级）
    double motor_fb_timeout_s = 0.15;
    // P 关节编码器
    double enc_direction = 1.0;
    std::string enc_device;
    int enc_baud = 2500000;
    int enc_address = 0;
    double enc_hz = 200.0;
    int enc_timeout_ms = 6;
    int enc_max_errors = 10;
    double enc_step_margin = 2.0;
    double enc_fb_timeout_s = 0.05;
    double zero_tolerance = 2.0 * kDeg;
    double vel_filter_hz = 10.0;
    // 派生量（loader 计算）
    double e_gate = 0.0;          ///< (0.8·R·T_clamp − R·τ_grav)/kp，rad
};

struct LegConfig {
    std::string name;             ///< "A"/"B"
    std::string can_interface;    ///< "can0"/"can1"
    JointConfig joints[kJointsPerLeg];
};

// ── 速度设计点（方案 6.1；默认 V1）────────────────────────────────────────
struct SpeedProfile {
    int level = 1;
    double v_mm_s = 80.0;
    double S_mm = 160.0;
    double T_hand_s = 1.4;
    // 派生
    double T_fix = 0, T_fly = 0, T_c = 0, D = 0;
    void derive() {
        T_fix = 2.0 * S_mm / v_mm_s;
        T_fly = T_fix - T_hand_s;
        T_c = T_fix + T_fly;
        D = T_fix / T_c;
    }
};

SpeedProfile makeProfile(int level);   ///< 1/2/3；非法值抛异常

/// 尺蠖（URDF 直线）设计点：v=80 S=175 Thand=1.0 → Tfix=4.375 Tfly=3.375
/// Tc=7.75s，每周期前进 4S=700mm（两腿各贡献 2S）。参数已与用户锁定。
SpeedProfile inchwormProfile();

struct GaitConfig {
    SpeedProfile profile;
    double y_rail = -160.0;       ///< mm
    double z_rail = 520.0;
    double lift = 40.0;           ///< +z 抬升（v3.0 勘误后）
    // ── URDF 尺蠖路径（--dyn-model urdf；默认 false 旧路径逐位不变）──
    bool inchworm = false;        ///< 直线尺蠖：沿 −y 轨道，x≡0，Y1≡0；
                                  ///< lift 朝机体（−z）；种子/相位用 −y 投影
    bool grip_hold = false;       ///< 手爪替身：不发爪指令（恒 Hold），飞行相
                                  ///< 两端各 Thand/2 冻结相位（全关节保持），
                                  ///< 后端在冻结拍切换锚点模拟夹/松
    double control_hz = 200.0;
    double governor_frac = 0.8;   ///< |e| > e_gate×0.8 截断参考
    int governor_hold_cycles = 40;///< 连续截断 N 拍 → hold_request（0.2 s）
    double hold_release_s = 0.3;  ///< hold 消失后再保持冻结此时长才解冻
    double ref_max_step = 2.0 * kDeg;  ///< q_ref 每拍增量限幅（软起动外）
    double startup_blend_s = 1.0;      ///< 任务切换五次多项式软起动时长
    // V3 三前提（手爪≤0.4s + 卸载≥80% + 前馈精度）——未确认前禁止选 V3
    bool v3_prerequisites_met = false;
    // ── 手爪三层时序（阶段 1a）──
    // false=旧时序（守卫看相位）；true=守卫看物理确认 verified，
    // 乐观相位只用于指令层提前发 Hold（省每动作 0.1~0.3s）。
    bool grip_optimistic = false;
    double grip_T_close_s = 0.30;   ///< 预测闭合时长（1b 标定：μ+2σ）
    double grip_T_open_s = 0.30;    ///< 预测张开时长
    double grip_ema_alpha = 0.05;   ///< 在线自标定 EMA 系数
    double grip_drift_alarm = 0.30; ///< 实测偏离预测 >30% 报警（仅提示）
    double grip_stale_s = 2.0;      ///< 动作后无物理确认超时 → Fault
};

struct SimConfig {
    // 被控对象（单关节等效）：J·q̈ = τ − b·q̇ − Fc·sign(q̇) − τ_g(q)
    double J_joint[kNumJoints];       ///< 折算到关节端 kg·m²
    double viscous[kNumJoints];       ///< N·m·s/rad
    double coulomb[kNumJoints];       ///< N·m
    double grav_A[kNumJoints];        ///< τ_g = A·cos q + B·sin q + C
    double grav_B[kNumJoints];
    double grav_C[kNumJoints];
    double backlash_rad = 0.3 * kDeg; ///< P 关节齿隙死区（半宽）
    double fb_delay_s = 0.008;        ///< 反馈链路延迟（USB+排队+滤波）
    double enc_sample_hz = 200.0;     ///< MPT 采样
    // 手爪时序模型（方案 4.2）——被控对象真值（乐观预测在 GaitConfig）
    double grip_settle_s = 0.35;      ///< 换向静默
    double grip_close_s = 0.30;
    double grip_open_s = 0.30;
    // 故障注入（阶段 1a 验收）：实际动作时长乘子 / 霍尔确认额外延迟
    double grip_time_scale = 1.0;
    double grip_verify_delay_s = 0.0;
};

SimConfig defaultSim();

struct AppConfig {
    LegConfig legs[kNumLegs];
    LegGeometry geom;
    GaitConfig gait;
    SimConfig sim = defaultSim();   // 惯量等默认值必须生效（POD 数组无零值语义）
    // ── URDF 动力学（--dyn-model urdf）：Pinocchio g(q) 前馈替换经验
    // ff_A/B/C；摩擦项 ff_Fc/ff_b/ff_extra 保留；Y2 目标=−Y1。
    // 联动 applyUrdfMode()：geom=urdfGeometry()、inchworm+grip_hold、
    // 锁定设计点 z=580/y=0/lift=5/S=175/v=80/Thand=1。软限位沿用软件值
    // （用户确认软件限位比 URDF 机械限位更紧，均在其内）。
    bool dyn_urdf = false;
    std::string urdf_path;            ///< dyn_urdf 时的 URDF 路径
    bool use_real = false;
    bool use_mujoco = false;          ///< MuJoCo 后端（--backend mujoco）
    std::string mj_model = "models/walker_simple.xml";
    double duration_s = 0.0;          ///< 0 = 无限（Ctrl-C 停）
    int cycles = 0;                   ///< >0 = 跑 N 个步态周期后收尾
    std::string log_csv = "logs/run.csv";
    bool rt_priority = false;         ///< SCHED_FIFO + mlockall（需权限）
    std::string claw_can[kNumLegs] = {"can0", "can1"};
    uint32_t claw_base_id[kNumLegs] = {11, 11};
};

/// 装载 A/B 腿参数（joints 顺序 = Y1,P1,P2,Y2）。失败抛 std::runtime_error。
void loadJointParams(const std::string& path, AppConfig& cfg);

/// URDF 模式联动装配（loadJointParams 之后、模块 configure 之前调用）：
/// 新几何、尺蠖直线步态+保持窗、锁定设计点（z=580/S=175/lift=5/Thand=1s）、
/// e_gate 用 URDF 重力包络重算（电机端 P1=0.30/P2=0.36，远小于旧经验 3.66/1.0）。
/// dyn_urdf=false 时零改动。
void applyUrdfMode(AppConfig& cfg);

} // namespace ws