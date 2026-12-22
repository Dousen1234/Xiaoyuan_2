#include "ws/dyn_solver.h"

#include <cmath>
#include <stdexcept>

#include "ws/rigid_model.h"

namespace ws {

void DynSolver::configure(const AppConfig& cfg) {
    geom_ = cfg.geom;
    gait_ = cfg.gait;
    dyn_urdf_ = cfg.dyn_urdf;
    if (dyn_urdf_ && (!rigid_ || !rigid_->valid()))
        throw std::runtime_error(
            "dyn_urdf 需先 setRigidModel 且 URDF 装载成功");
    for (int leg = 0; leg < kNumLegs; ++leg)
        for (int k = 0; k < kJointsPerLeg; ++k)
            jc_[leg * kJointsPerLeg + k] = &cfg.legs[leg].joints[k];
    initialized_ = false;
}

// 摩擦+重力前馈（沿用现有 feedforwardTorque 逻辑，含 latch_sign 死区保持）。
// 重力项：旧路径 = ff_A·cos+ff_B·sin+ff_C（经验，逐腿独立）；
// urdf 路径 = Pinocchio g(q_ref)[i]（多体耦合精确值，调用方传入）。
// 摩擦项 ff_Fc/ff_b/ff_extra 两路径均保留（实测值）。惯量项待辨识，先 0。
double DynSolver::feedforward(int i, double /*q_ref*/, double v_ref, double e,
                              double gravity_term) {
    const JointConfig& j = *jc_[i];
    double& ls = latch_sign_[i];
    if (v_ref >= j.ff_deadband) {
        ls = 1.0;
    } else if (v_ref <= -j.ff_deadband) {
        ls = -1.0;
    } else if (std::abs(e) > j.ff_realign_rad) {
        ls = (e > 0.0) ? 1.0 : -1.0;
    }
    return gravity_term + j.ff_Fc * ls + j.ff_b * v_ref + j.ff_extra;
}

DynOut DynSolver::step(const GaitOut& g, const State& s, double dt) {
    DynOut out;
    ik_ok_ = true;

    // ── ⑤ 解析 IK + 雅可比速度映射（足端 mm → 关节 rad）──
    double q_ik[kNumJoints], v_ik[kNumJoints];
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const int b = leg * kJointsPerLeg;
        double q3[3];
        if (!legInverse(geom_, g.foot_target[leg], q3)) {
            ik_ok_ = false;
            // 不可达：保持上一拍参考（治理器随后介入）
            for (int k = 0; k < 3; ++k) {
                q_ik[b + k] = q_ref_[b + k];
                v_ik[b + k] = 0.0;
            }
        } else {
            double J[9], dq[3];
            legJacobian(geom_, q3, J);
            if (!legJointVel(J, g.foot_vel[leg], dq)) {
                for (int k = 0; k < 3; ++k) dq[k] = 0.0;
            }
            for (int k = 0; k < 3; ++k) {
                q_ik[b + k] = q3[k];
                v_ik[b + k] = dq[k];
            }
        }
        if (dyn_urdf_) {
            // URDF 尺蠖：Y1≡0（planar IK 保证），腕部 Y2=−Y1 保持手爪朝向
            q_ik[b + 3] = -q_ik[b + 0];
            v_ik[b + 3] = -v_ik[b + 0];
        } else {
            q_ik[b + 3] = 0.0;   // Y2 ≡ 0（q4）
            v_ik[b + 3] = 0.0;
        }
    }

    // 首个全反馈有效拍：参考直接置为当前反馈（无扰起动）。
    // 反馈未就绪时不初始化、不输出力矩（MitCtl 反馈门也会拦，双保险）。
    if (!initialized_) {
        bool all_valid = true;
        for (int i = 0; i < kNumJoints; ++i)
            if (!s.fb_valid[i]) all_valid = false;
        if (!all_valid) {
            out.hold_request = false;   // 起动等待不算故障保持
            return out;                 // tau_cmd 全 0
        }
        for (int i = 0; i < kNumJoints; ++i) {
            q_ref_[i] = s.q[i];
            v_ref_[i] = 0.0;
            integ_[i] = 0.0;
            latch_sign_[i] = 0.0;
            prev_motor_q_[i] = s.motor_q[i];
            prev_joint_q_[i] = s.q[i];
        }
        initialized_ = true;
    }

    // URDF 重力前馈 g(q_ref)：用上一拍定稿参考（滞后 1 拍 = 5ms；工作域
    // 峰速 ~0.52rad/s → Δq≈0.0026rad → Δg<0.002N·m，远小于摩擦项，可忽略）。
    // 每拍一次多体求解，避免把逐关节循环拆成两遍。
    if (dyn_urdf_) rigid_->gravity(q_ref_, grav_ref_);

    bool any_hold = false;
    for (int i = 0; i < kNumJoints; ++i) {
        const JointConfig& j = *jc_[i];
        const bool valid = s.fb_valid[i];

        // ── 参考增量限幅（每拍 |Δq_ref| ≤ ref_max_step）──
        double dq = q_ik[i] - q_ref_[i];
        if (dq > gait_.ref_max_step) dq = gait_.ref_max_step;
        if (dq < -gait_.ref_max_step) dq = -gait_.ref_max_step;
        q_ref_[i] += dq;
        // v_ref 与实际参考推进一致：限幅生效时用差分速度，
        // 否则 kd·(v_ik−v_fb) 会按被限幅掉的速度差输出巨大力矩（长期饱和）。
        const double step = 1.0 / gait_.control_hz;
        double vref = (std::abs(dq) < gait_.ref_max_step - 1e-12)
                          ? v_ik[i] : dq / step;

        const double qfb = valid ? s.q[i] : q_ref_[i];
        const double vfb = valid ? s.v[i] : vref;
        last_qfb_[i] = qfb;

        // ── 参考安全钳位：q_ref 不得越过硬限位 −3° 余量 ──
        // 注意：支撑相名义 P2 峰值 45.67°（x=0 处）距预检线 47° 仅 1.3°，
        // 余量不能大于此裕度，否则每次过中点都触发治理器 hold（V2 B13
        // 实证：6° 余量 → 冻结-解冻抖振 → 齿隙冲击 → 限位 fatal）。
        const double margin = 3.0 * kDeg;
        const double q_lo = j.q_min + margin, q_hi = j.q_max - margin;
        double clamp_amt = 0.0;
        if (q_ref_[i] < q_lo) { clamp_amt = q_lo - q_ref_[i]; q_ref_[i] = q_lo; }
        if (q_ref_[i] > q_hi) { clamp_amt = q_ref_[i] - q_hi; q_ref_[i] = q_hi; }

        // ── 误差治理器（方案 5.5）：|e| > 0.8·e_gate 时截断参考增量 ──
        // 摆动腿豁免 streak：飞行相回摆（s5 峰值速度 ~0.6m/s）力矩饱和是
        // 正常物理，不是故障。计入 streak 会每 seg 触发 0.3s 冻结 + 1s
        // blend（B19 实测 12 次冻结、每周期推进 0.31m<2S=0.4m、重夹锚点
        // 偏轨）。钳位本身保留（误差有界），硬限位/饱和由 MitCtl 兜底；
        // 落地时机由 gait_solver 重夹门控保证。支撑腿维持原故障语义。
        // 双支撑重叠期（先夹后松 Thand 窗）两锚点同时锁定，基座过约束，
        // 支撑腿参考按名义 v 推进与锚点约束对抗 → 误差钉在 e_lim 是正常
        // 物理（软锚点让步），不是故障。计 streak 会每半周期冻结 0.3s +
        // blend 1s（B19/B20 实测 12 次冻结全在重叠期边缘、周期推进
        // 0.31m<2S、畸变锚点重叠期拖退基座）。重叠期与摆动相同豁免。
        const bool overlap = g.support[0] && g.support[1];
        const bool swing = !g.support[i / kJointsPerLeg] || overlap;
        const double e_lim = gait_.governor_frac * j.e_gate;
        const double e_after = q_ref_[i] - qfb;
        if (valid && std::abs(e_after) > e_lim) {
            // 把参考拉回执行器可达域：q_ref = qfb ± e_lim（再钳限位安全域）
            double qn = qfb + ((e_after > 0.0) ? e_lim : -e_lim);
            if (qn < q_lo) qn = q_lo;
            if (qn > q_hi) qn = q_hi;
            q_ref_[i] = qn;
            // 治理器拉回不是真实参考运动：其差分速度≈实测速度，若当 v_ref
            // 用则 ev≈0 → kd 阻尼被抹掉 → PD 退化为恒力矩驱动（kp·e_lim），
            // 摆动腿加速超调、末段刹不住 → 足端落出轨外被锚定 → 支撑相
            // P2 需求越限（V2 B17 根因）。拉回拍改用名义 IK 速度保住阻尼。
            vref = v_ik[i];
            if (!swing) ++clip_streak_[i]; else clip_streak_[i] = 0;
        } else if (clamp_amt > 0.5 * kDeg) {
            // 只有实质性越限才计截断。冻结钉住的是实测位形，可能落在
            // 余量带内（如 q=44.09° vs 钳位线 47°），每拍 <0.5° 的微钳
            // 若也计 streak 会自我维持 hold → 永久冻结（V2 B13 实测）。
            if (!swing) ++clip_streak_[i]; else clip_streak_[i] = 0;
        } else {
            clip_streak_[i] = 0;
        }
        if (clip_streak_[i] > gait_.governor_hold_cycles) any_hold = true;

        // ── ⑥ PID + 前馈 ──
        const double e2 = q_ref_[i] - qfb;
        // ev 必须在治理器改写 vref 之后计算：治理器拉回拍若仍用限幅差分
        // 速度（≈ref_max_step/dt=7rad/s）当 v_ref，kd·ev 会输出 ~20N·m
        // 恒力矩（电机饱和）驱动摆动腿加速 → 巨幅超调 → 轨外锚定
        // （V2 B18 根因：ev 在治理器之前被 const 捕获，kd 修复未生效）。
        const double ev = vref - vfb;
        v_ref_[i] = vref;
        const double gterm = dyn_urdf_
            ? grav_ref_[i]
            : j.ff_A * std::cos(q_ref_[i]) + j.ff_B * std::sin(q_ref_[i]) +
              j.ff_C;
        const double ff = feedforward(i, q_ref_[i], vref, e2, gterm);
        double tau = j.kp * e2 + j.kd * ev + integ_[i] + ff;

        // 钳位预判（MitCtl 执行 sign·τ/R 钳位；此处按关节端等效钳位判饱和）
        const double tau_lim = j.R * j.tau_clamp_motor * j.safety_scale;
        const bool sat = std::abs(tau) > tau_lim;
        saturated_[i] = sat;

        // ── 积分三保护（方案 5.4）──
        // ① 抗饱和：钳位时冻结积分
        // ② 跨隙冻结：P 关节电机端动了、关节端没动（比值异常）时冻结
        bool backlash_cross = false;
        if (j.is_p && valid) {
            const double d_motor = std::abs(s.motor_q[i] - prev_motor_q_[i]);
            const double d_joint = std::abs(s.q[i] - prev_joint_q_[i]);
            // 电机端折算增量显著大于关节端增量（>3×且超过噪声底）→ 死区穿越
            const double d_motor_eq = d_motor / j.R;
            if (d_motor_eq > 3.0 * d_joint + 0.02 * kDeg)
                backlash_cross = true;
        }
        prev_motor_q_[i] = s.motor_q[i];
        prev_joint_q_[i] = s.q[i];
        // ③ 小增益慢积分：ki 默认 kp×0.5（积分时间常数 ~2 s）
        if (valid && !sat && !backlash_cross) {
            integ_[i] += j.ki * e2 * dt;
            // 积分限幅：不超过关节端钳位的 50%（防漂移）
            const double i_lim = 0.5 * tau_lim;
            if (integ_[i] > i_lim) integ_[i] = i_lim;
            if (integ_[i] < -i_lim) integ_[i] = -i_lim;
        }

        if (!std::isfinite(tau)) tau = 0.0;   // 数值兜底（MitCtl 安全门再拦）
        out.tau_cmd[i] = tau;
    }
    out.hold_request = any_hold || !ik_ok_;
    return out;
}

} // namespace ws