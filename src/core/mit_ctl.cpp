#include "ws/mit_ctl.h"

#include <cmath>
#include <cstdio>

namespace ws {

void MitCtl::configure(const AppConfig& cfg) {
    cfg_ = &cfg;
    dt_ = 1.0 / cfg.gait.control_hz;
    for (int leg = 0; leg < kNumLegs; ++leg)
        for (int k = 0; k < kJointsPerLeg; ++k)
            jc_[leg * kJointsPerLeg + k] = &cfg.legs[leg].joints[k];
    backend_ = cfg.use_real ? makeRealBackend(cfg)
               : cfg.use_mujoco ? makeMujocoBackend(cfg)
                                : makeSimBackend(cfg);
    fault_ = false;
    reason_.clear();
}

bool MitCtl::start(std::string& err) {
    return backend_->start(err);
}

State MitCtl::readState(double t_now) {
    State s;
    s.t_s = t_now;
    backend_->fillRaw(s);   // 填 motor_q/motor_v/电流/温度/年龄 + P 的 q/v（编码器口径）

    // 反馈分流（方案 5.3）：
    //   P：q/v 由后端编码器线程给（差分+中值+IIR 已在后端做）
    //   Y：q = sign·motor_q（R=1），v = sign·motor_v + 一阶低通（首帧直置）
    for (int i = 0; i < kNumJoints; ++i) {
        const JointConfig& j = *jc_[i];
        if (!j.is_p) {
            s.q[i] = j.sign * s.motor_q[i];   // R=1
            const double raw_v = j.sign * s.motor_v[i];
            if (!s.fb_valid[i]) {
                // 无效帧不进滤波（否则零速被锁进低通状态，恢复后出假速度）
                s.v[i] = 0.0;
            } else {
                if (!y_vel_init_[i]) {
                    y_vel_filt_[i] = raw_v;   // 首有效帧直置防 kd 突跳
                    y_vel_init_[i] = true;
                } else {
                    const double rc = 1.0 / (2.0 * kPi * j.vel_filter_hz);
                    const double a = dt_ / (rc + dt_);
                    y_vel_filt_[i] += a * (raw_v - y_vel_filt_[i]);
                }
                s.v[i] = y_vel_filt_[i];
            }
        }
        s.tau_fb[i] = j.sign * j.R * s.tau_fb[i];  // 后端给电机端 → 关节端
    }
    return s;
}

MitStatus MitCtl::apply(const DynOut& dyn, const GaitOut& g, const State& s,
                        double t_now, double dt) {
    MitStatus st;
    double motor_tau[kNumJoints] = {};
    (void)t_now;

    for (int i = 0; i < kNumJoints; ++i) {
        const JointConfig& j = *jc_[i];
        uint32_t gates = kGateOk;
        const bool valid = s.fb_valid[i];

        // ── 反馈侧安全门（沿用现有 torqueStep 门限）──
        if (!valid) {
            gates |= kGateFbTimeout;
        } else {
            if (std::abs(s.motor_v[i]) > j.max_fb_speed_motor)
                gates |= kGateSpeed;
            if (std::abs(s.current_a[i]) > j.max_fb_current_a)
                gates |= kGateCurrent;
            if (std::abs(s.tau_fb[i] / (j.sign * j.R)) > j.max_fb_torque_motor)
                gates |= kGateTorque;
            // 限位预检：3° 余量
            const double margin = 3.0 * kDeg;
            if (s.q[i] < j.q_min + margin || s.q[i] > j.q_max - margin)
                gates |= kGateLimit;
        }
        // 温度门
        const double coil = s.coil_temp[i], board = s.board_temp[i];
        double derate = 1.0;
        if (coil >= 85.0 || board >= 85.0) {
            gates |= kGateTempHold;
        } else if (coil >= 70.0 || board >= 75.0) {
            gates |= kGateTempDerate;
            derate = 0.5;
        }

        // ── ⑦→⑧ 换算 + 钳位（方案口径：clamp，不是 fault）──
        double tau = dyn.tau_cmd[i];
        if (!std::isfinite(tau)) {
            gates |= kGateNonFinite;
            tau = 0.0;
        }
        double tm = j.sign * tau / j.R * j.safety_scale * derate;
        const double lim = j.tau_clamp_motor;
        if (tm > lim) { tm = lim; gates |= kGateClamped; }
        if (tm < -lim) { tm = -lim; gates |= kGateClamped; }

        // 故障类门：本拍零力矩（软停），连续/严重故障在下方判 fault
        const uint32_t fatal = kGateSpeed | kGateCurrent | kGateTorque |
                               kGateTempHold | kGateNonFinite;
        if (gates & fatal) {
            tm = 0.0;
            if (!fault_) {
                fault_ = true;
                reason_ = "关节 " + std::to_string(i) + " 安全门故障 gates=0x" +
                          ([](uint32_t g_) {
                              char buf[16];
                              std::snprintf(buf, sizeof buf, "%X", g_);
                              return std::string(buf);
                          })(gates);
            }
        }
        if (gates & kGateFbTimeout) tm = 0.0;   // 反馈失效：零力矩等待恢复
        if (fault_) tm = 0.0;                   // 全局故障：全部零力矩

        motor_tau[i] = tm;
        st.gates[i] = gates;
        st.tau_motor_sent[i] = tm;
    }

    // 反馈超时升级为故障（连续超时由后端年龄体现，>0.15s/0.05s 门已在 valid）
    // 10° 跟踪误差门（最后一级）：DynSolver 治理器先介入，这里只兜底
    if (!fault_) {
        for (int i = 0; i < kNumJoints; ++i) {
            // 跟踪误差在 DynSolver 内治理；此处用「命令满力矩但反馈不动」
            // 的简化兜底：限位门连续触发视为故障。
            if (st.gates[i] & kGateLimit) {
                fault_ = true;
                reason_ = "关节 " + std::to_string(i) + " 触发限位预检门";
                break;
            }
        }
    }

    backend_->exchange(motor_tau, g.grip_cmd, dt);
    st.fault = fault_;
    st.fault_reason = reason_;
    return st;
}

void MitCtl::stop() {
    if (backend_) backend_->stop();
}

} // namespace ws