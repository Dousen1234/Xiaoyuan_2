#include "ws/config.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "../drivers/json_lite.h"

namespace ws {

namespace {

double num(const JsonValue& obj, const char* key, double fallback) {
    const JsonValue* v = obj.find(key);
    if (!v || !v->isNumber()) return fallback;
    return v->number_value;
}

std::string str(const JsonValue& obj, const char* key, const std::string& fb) {
    const JsonValue* v = obj.find(key);
    if (!v || !v->isString()) return fb;
    return v->string_value;
}

const JsonValue& require(const JsonValue& obj, const char* key,
                         const std::string& ctx) {
    const JsonValue* v = obj.find(key);
    if (!v) throw std::runtime_error(ctx + " 缺少字段 " + key);
    return *v;
}

/// e_gate 静态口径（方案表 5-1）：τ_grav 为电机端重力矩。
/// P1/P2 取报告值 3.66 / 1.0 N·m（关节端 ff 幅值 / R 的圆整，Y 无重力）。
/// 与报告 e_gate 表严格对齐：Y1 2.52° / P1 4.55° / P2 9.36° / Y2 3.78°。
double estimateGravityTorqueMotor(int joint_index_in_leg, bool is_p) {
    if (!is_p) return 0.0;
    return joint_index_in_leg == 1 ? 3.66 : 1.0;
}

} // namespace

SpeedProfile inchwormProfile() {
    SpeedProfile p;
    p.level = 1;                  // 沿用 V1 档名（任务/日志口径）
    p.v_mm_s = 80.0;
    p.S_mm = 175.0;
    p.T_hand_s = 1.0;             // 手爪替身：全关节保持窗（用户锁定）
    p.derive();                   // Tfix=4.375 Tfly=3.375 Tc=7.75 D=0.5645
    return p;
}

SpeedProfile makeProfile(int level) {
    SpeedProfile p;
    p.level = level;
    switch (level) {
    case 1: p.v_mm_s = 80.0;  p.S_mm = 160.0; p.T_hand_s = 1.4; break;
    case 2: p.v_mm_s = 150.0; p.S_mm = 200.0; p.T_hand_s = 1.4; break;
    case 3: p.v_mm_s = 250.0; p.S_mm = 210.0; p.T_hand_s = 0.4; break;
    default: throw std::runtime_error("速度档必须为 1/2/3");
    }
    p.derive();
    if (p.T_fly <= 0.0 || p.D <= 0.5)
        throw std::runtime_error("速度档派生时序非法（Tfly<=0 或 D<=0.5）");
    return p;
}

SimConfig defaultSim() {
    SimConfig s;
    // 单关节等效惯量/摩擦：以 ff_b（粘性）与 ff_Fc（库仑）的实测值为对象
    // 真值的近似（仿真自洽即可，真实对象由 Real 后端承载）。
    // 重力对象模型直接用 ff_A/B/C —— 前馈可精确抵消大头，残差由 PID+I 收敛，
    // 另加 5% 模型失配模拟辨识误差。
    for (int leg = 0; leg < kNumLegs; ++leg) {
        for (int k = 0; k < kJointsPerLeg; ++k) {
            const int i = leg * kJointsPerLeg + k;
            // P/Y 同为整腿折算惯量，不区分
            // 等效惯量：整条腿绕关节轴的折算惯量 ~m·L² 量级。
            // Y1 绕竖轴带动整腿（连杆质心半径 ~0.25-0.4m）、P 绕俯仰轴同理，
            // 取 0.15 kg·m²。注意不可取过小（如 0.01）：kd/J 决定速度环
            // 交叉频率，J 过小 + 10Hz 速度滤波 + 8ms 反馈延迟会使相位裕度
            // 为负，闭环出现速度极限环（v3.0 报告预警的 Y 带宽延迟问题）。
            // J=0.15、kd=3 时交叉 ~3.2Hz，裕度 ~60°，稳定。
            s.J_joint[i] = 0.15;   // kg·m²（关节端）
            s.viscous[i] = 0.0;
            s.coulomb[i] = 0.0;
            s.grav_A[i] = s.grav_B[i] = s.grav_C[i] = 0.0;
        }
    }
    return s;
}

void loadJointParams(const std::string& path, AppConfig& cfg) {
    const JsonValue root = loadJsonFile(path);
    const JsonValue& legs = require(root, "legs", path);
    if (!legs.isArray()) throw std::runtime_error(path + ": legs 应为数组");

    int loaded = 0;
    for (const JsonValue& leg : legs.array_value) {
        const std::string name = str(leg, "name", "");
        int li = -1;
        if (name == "A") li = 0;
        else if (name == "B") li = 1;
        else continue;   // C/D 为臂关节，不装载
        LegConfig& lc = cfg.legs[li];
        lc.name = name;
        lc.can_interface = str(leg, "can_interface", li == 0 ? "can0" : "can1");
        const std::string leg_ctx = path + " leg " + name;
        const JsonValue& joints = require(leg, "joints", leg_ctx);
        if (!joints.isArray() || joints.array_value.size() != kJointsPerLeg)
            throw std::runtime_error(path + ": 腿 " + name + " joints 应为 4 元数组");
        static const char* kNames[kJointsPerLeg] = {"Y1", "P1", "P2", "Y2"};
        for (int k = 0; k < kJointsPerLeg; ++k) {
            const JsonValue& j = joints.array_value[k];
            JointConfig& jc = lc.joints[k];
            jc.name = kNames[k];
            const std::string jtype = str(j, "joint_type", "");
            jc.is_p = (jtype == "P");
            if ((k == 1 || k == 2) != jc.is_p)
                throw std::runtime_error(path + ": 腿 " + name +
                                         " 第 " + std::to_string(k) +
                                         " 关节类型与 Y1/P1/P2/Y2 顺序不符");
            jc.motor_model = str(j, "motor_model", jc.is_p ? "5060" : "3040");
            jc.motor_id = static_cast<uint32_t>(num(j, "motor_id", k + 1));
            jc.R = num(j, "motor_output_per_joint", jc.is_p ? 2.0 : 1.0);
            jc.sign = num(j, "joint_to_motor_sign", 1.0);
            jc.kp = num(j, "kp_joint", 0.0);
            jc.kd = num(j, "kd_joint", 0.0);
            // ki：方案 5.4 小增益慢积分（时间常数秒级）。kp/τ_i≈1s → ki≈kp/1?
            // 取 ki = kp × 0.5（积分时间常数 2 s），从小值起调。
            jc.ki = num(j, "ki_joint", jc.kp * 0.5);
            jc.ff_A = num(j, "ff_A", 0.0);
            jc.ff_B = num(j, "ff_B", 0.0);
            jc.ff_C = num(j, "ff_C", 0.0);
            jc.ff_Fc = num(j, "ff_Fc", 0.0);
            jc.ff_b = num(j, "ff_b", 0.0);
            jc.ff_deadband = num(j, "ff_velocity_deadband", 0.005);
            jc.ff_realign_rad = num(j, "ff_latch_realign_deg", 0.5) * kDeg;
            jc.ff_extra = num(j, "feedforward_joint_nm", 0.0);
            jc.safety_scale = num(j, "safety_scale", 1.0);
            jc.tau_clamp_motor = num(j, "max_command_motor_torque_nm", 0.0);
            jc.max_fb_current_a = num(j, "max_feedback_current_a", 0.0);
            jc.max_fb_torque_motor = num(j, "max_feedback_motor_torque_nm", 0.0);
            jc.max_fb_speed_motor = num(j, "max_feedback_motor_speed_rad_s", 9.0);
            // 缺省值取全关节最紧软限位（P1 ±110°，2026-12-06 用户统一口径），
            // 字段缺失时宁可保守拒绝也不放宽；正常路径 params 每关节都有显式值。
            jc.q_min = num(j, "joint_position_min_deg", -110.0) * kDeg;
            jc.q_max = num(j, "joint_position_max_deg", 110.0) * kDeg;
            jc.max_tracking_error = num(j, "max_tracking_error_deg", 10.0) * kDeg;
            jc.motor_fb_timeout_s = num(j, "motor_feedback_timeout_s", 0.15);
            jc.enc_direction = num(j, "encoder_direction", 1.0);
            jc.enc_device = str(j, "encoder_device", "/dev/ttyUSB0");
            jc.enc_baud = static_cast<int>(num(j, "encoder_baud", 2500000));
            jc.enc_address = static_cast<int>(num(j, "encoder_address", 0));
            jc.enc_hz = num(j, "encoder_hz", 200.0);
            jc.enc_timeout_ms = static_cast<int>(num(j, "encoder_receive_timeout_ms", 6));
            jc.enc_max_errors = static_cast<int>(num(j, "max_consecutive_encoder_errors", 10));
            jc.enc_step_margin = num(j, "encoder_max_step_margin", 2.0);
            jc.enc_fb_timeout_s = num(j, "feedback_timeout_s", 0.05);
            jc.zero_tolerance = num(j, "zero_tolerance_deg", 2.0) * kDeg;
            jc.vel_filter_hz = num(j, "velocity_filter_cutoff_hz", 10.0);
            const double tau_g = estimateGravityTorqueMotor(k, jc.is_p);
            jc.e_gate = (0.8 * jc.R * jc.tau_clamp_motor - jc.R * tau_g) / jc.kp;
            if (jc.e_gate <= 0.0)
                throw std::runtime_error(path + ": 关节 " + name + jc.name +
                                         " e_gate<=0，力矩预算不足");
        }
        ++loaded;
    }
    if (loaded != kNumLegs)
        throw std::runtime_error(path + ": 未找到 A/B 两腿参数");

    // 仿真对象参数从实测 ff 系数派生（含 5% 重力模型失配）。
    // 库仑项按 ff_velocity_deadband 线性化：实测 ff_Fc 是在 ~0.3rad/s 级
    // 速度下辨识的 Stribeck 值，直接当零速库仑用会在低速区产生远超真实
    // 静摩擦的阻尼（Y 关节 0.3Nm 都推不动）。对象模型取
    // Fc_eff = ff_Fc·min(1, v_eps/deadband)，v_eps=0.01rad/s 为仿真线性区。
    for (int leg = 0; leg < kNumLegs; ++leg) {
        for (int k = 0; k < kJointsPerLeg; ++k) {
            const int i = leg * kJointsPerLeg + k;
            const JointConfig& jc = cfg.legs[leg].joints[k];
            cfg.sim.viscous[i] = jc.ff_b;
            const double db = std::max(jc.ff_deadband, 1e-3);
            cfg.sim.coulomb[i] = jc.ff_Fc * std::min(1.0, 0.01 / db);
            cfg.sim.grav_A[i] = jc.ff_A * 1.05;
            cfg.sim.grav_B[i] = jc.ff_B * 1.05;
            cfg.sim.grav_C[i] = jc.ff_C * 1.05;
        }
    }
}

void applyUrdfMode(AppConfig& cfg) {
    if (!cfg.dyn_urdf) return;
    cfg.geom = urdfGeometry();
    // 锁定设计点（用户确认）：z=580 y=0 lift=5（朝机体 −z）v=80 S=175 Thand=1
    cfg.gait.inchworm = true;
    cfg.gait.grip_hold = true;
    cfg.gait.profile = inchwormProfile();
    cfg.gait.y_rail = 0.0;
    cfg.gait.z_rail = 580.0;
    cfg.gait.lift = 5.0;
    // e_gate 重算：URDF 多体重力在工作域包络（P1∈[-40,10]° P2∈[10,40]°）
    // 关节端 max|g| P1=0.585 / P2=0.359 N·m → 电机端 0.30 / 0.36。
    // 旧经验 τ_grav=3.66/1.0 是旧几何长臂大负载口径，URDF 模型下严重
    // 高估（会把 e_gate 压小触发不必要治理）。
    static const double kGravMotorUrdf[kJointsPerLeg] = {0.0, 0.30, 0.36, 0.0};
    // 齿隙混合模型的负载侧惯量口径：URDF 真连杆惯量已在 MJCF 多体里，
    // sc.J_joint 只承担"撞齿单质量预测"的等效标量。旧 0.15 kg·m² 是
    // 长腿大负载口径，URDF 腿（整腿 1.28kg）严重高估 → 撞齿动量合并
    // 会吞掉过多速度。按 URDF 下游连杆绕轴粗估：P1≈0.026 / P2≈0.008。
    // 电机侧 Jm=0.25·J（沿用现有比例），待辨识后替换。
    static const double kJLoadUrdf[kJointsPerLeg] = {0.01, 0.026, 0.008, 0.005};
    for (int leg = 0; leg < kNumLegs; ++leg) {
        for (int k = 0; k < kJointsPerLeg; ++k) {
            const int i = leg * kJointsPerLeg + k;
            JointConfig& jc = cfg.legs[leg].joints[k];
            jc.e_gate = (0.8 * jc.R * jc.tau_clamp_motor -
                         jc.R * kGravMotorUrdf[k]) / jc.kp;
            if (jc.e_gate <= 0.0)
                throw std::runtime_error("URDF 模式 e_gate<=0");
            cfg.sim.J_joint[i] = kJLoadUrdf[k];
        }
    }
    // 经验重力仿真模型（defaultSim/派生）不适用于 URDF 模式——MuJoCo
    // 后端走真多体（gen_mjcf_urdf），Sim 后端此模式下禁用重力注入，
    // 由调用方保证只用 mujoco 后端（main 校验）。
}

} // namespace ws