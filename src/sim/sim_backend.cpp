#include "sim_backend.h"

#include <cmath>

namespace ws {

namespace {
inline double sgn(double x) { return (x > 0.0) - (x < 0.0); }
}

SimBackend::SimBackend(const AppConfig& cfg) : cfg_(cfg) {
    for (int i = 0; i < kNumJoints; ++i) {
        latest_[i] = DelayedSample{};
    }
}

bool SimBackend::start(std::string& err) {
    (void)err;
    // 初始位形：V1 t=0 名义足端（A: x=+S；B: 相位差半周期 → 飞行中点）
    // 直接从 IK 求初始 q，保证仿真从轨迹上起动（真实后端从编码器实测起动）。
    const SpeedProfile& p = cfg_.gait.profile;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        Vec3 f;
        f.y = cfg_.gait.y_rail;
        f.z = cfg_.gait.z_rail;
        if (leg == 0) {
            f.x = p.S_mm;                       // A 支撑起点
        } else {
            // B 相位 = Tc/2：V1 Tc/2=3.3 < Tfix=4.0 → 支撑相 x=S−v·3.3
            const double tB = 0.5 * p.T_c;
            f.x = (tB < p.T_fix) ? p.S_mm - p.v_mm_s * tB : 0.0;
        }
        double q3[3];
        if (!legInverse(cfg_.geom, f, q3)) {
            err = "仿真初始位形不可达";
            return false;
        }
        for (int k = 0; k < 3; ++k) {
            const int i = leg * kJointsPerLeg + k;
            q_[i] = q3[k];
            motor_q_[i] = q3[k];
        }
    }
    // 手爪初始：双支撑双夹持（与初始相位一致）
    for (int leg = 0; leg < kNumLegs; ++leg) {
        grip_[leg].phase = GripPhase::Closed;
        grip_[leg].phys = GripPhase::Closed;
        grip_[leg].last_dir = GripCmd::Close;
        grip_[leg].confirm_t = 0.0;
        grip_[leg].verified = true;
    }
    started_ = true;
    return true;
}

// 单关节对象积分（半隐式欧拉，h 子步）。tau_motor 为电机端力矩。
void SimBackend::integrate(double tau_motor, int i, double h) {
    const JointConfig& j = cfg_.legs[i / kJointsPerLeg].joints[i % kJointsPerLeg];
    const SimConfig& sc = cfg_.sim;
    // 电机端力矩 → 关节端（虚功）：τ_joint = sign·R·τ_motor
    const double tau_joint = j.sign * j.R * tau_motor;

    // ---- 单质量隐式积分（库仑摩擦隐式化，防低速抖振发散）----
    // J·(v'−v)/h = τ − b·v' − Fc(v') − τ_g；Fc 在 |v|<v_eps 内线性、之外饱和。
    const double grav = sc.grav_A[i] * std::cos(q_[i]) +
                        sc.grav_B[i] * std::sin(q_[i]) + sc.grav_C[i];
    const double J = sc.J_joint[i];
    const double b = sc.viscous[i];
    const double Fc = sc.coulomb[i];
    const double v_eps = 0.01;
    const double drive = tau_joint - grav;

    // 隐式解：先试线性区 v' = (J·v + h·drive) / (J + h·(b + Fc/v_eps))
    auto implicitStep = [&](double v0, double tau_in, double Jm,
                            double bm, double Fcm) -> double {
        const double k_lin = Fcm / v_eps;
        double v1 = (Jm * v0 + h * tau_in) / (Jm + h * (bm + k_lin));
        if (std::abs(v1) < v_eps) return v1;   // 线性区自洽
        // 饱和区：Fc·sgn(v1)，符号取试探解符号
        const double fs = (v1 > 0.0) ? Fcm : -Fcm;
        v1 = (Jm * v0 + h * (tau_in - fs)) / (Jm + h * bm);
        // 跨零检测：若解翻号且驱动力不足以克服静摩擦 → 停住（stiction）
        if (v0 * v1 < 0.0 && std::abs(tau_in) <= Fcm) return 0.0;
        return v1;
    };

    if (!j.is_p) {
        // Y 直驱：单质量
        v_[i] = implicitStep(v_[i], drive, J, b, Fc);
        q_[i] += v_[i] * h;
        motor_q_[i] = q_[i];
        motor_v_[i] = v_[i];
        return;
    }

    // ---- P 关节：齿隙双质量 ----
    // gap = motor_q − q ∈ [−bw, +bw]；接触面单侧约束（只推不拉）。
    const double bw = sc.backlash_rad;
    const double Jm = J * 0.25;          // 转子折算惯量
    const double bm = 0.2 * b;           // 电机侧粘性（简化）
    const double gap = motor_q_[i] - q_[i];
    int contact = 0;
    if (gap >= bw - 1e-9) contact = +1;
    else if (gap <= -bw + 1e-9) contact = -1;

    if (contact != 0) {
        // 假设继续啮合：一体隐式积分
        const double v_com = implicitStep(v_[i], drive, J + Jm, b + bm, Fc);
        // 单侧约束检查：电机侧对负载的作用力
        // τ_contact = J·(v_com−v)/h + b·v_com + Fc_eff + grav（负载侧需要的力）
        // 若接触力符号与接触面方向相反（拉），则脱离。
        const double acc_com = (v_com - v_[i]) / h;
        double fc_eff = (std::abs(v_com) < v_eps) ? Fc * v_com / v_eps
                        : ((v_com > 0.0) ? Fc : -Fc);
        const double tau_contact = J * acc_com + b * v_com + fc_eff + grav;
        // +1 面：电机在正侧推负载 → tau_contact ≥ 0 合法；−1 面反之
        if (contact * tau_contact >= 0.0) {
            v_[i] = v_com;
            motor_v_[i] = v_com;
            q_[i] += v_[i] * h;
            motor_q_[i] = q_[i] + contact * bw;
            return;
        }
        // 脱离 → 落入空程分支
    }

    // 空程：两侧独立隐式积分
    const double vm_new = implicitStep(motor_v_[i], tau_joint, Jm, bm, 0.0);
    const double vl_new = implicitStep(v_[i], -grav, J, b, Fc);
    double mq = motor_q_[i] + vm_new * h;
    double lq = q_[i] + vl_new * h;
    const double gap2 = mq - lq;
    if (gap2 > bw || gap2 < -bw) {
        // 本子步内撞齿：完全非弹性碰撞合并动量，剩余步长近似一体推进
        const int side = (gap2 > 0.0) ? +1 : -1;
        const double v_merge = (Jm * vm_new + J * vl_new) / (Jm + J);
        v_[i] = v_merge;
        motor_v_[i] = v_merge;
        q_[i] = lq;
        motor_q_[i] = lq + side * bw;
    } else {
        motor_v_[i] = vm_new;
        v_[i] = vl_new;
        motor_q_[i] = mq;
        q_[i] = lq;
    }
}

void SimBackend::encoderFilter(int i, double q_new, double dt_enc) {
    // 复刻 encoderLoop：差分 → 中值(3) → IIR(10Hz)
    if (!enc_init_[i]) {
        enc_prev_q_[i] = q_new;
        enc_prev_diff_[i] = 0.0;
        enc_vel_[i] = 0.0;
        enc_init_[i] = true;
        enc_valid_[i] = true;
        return;
    }
    const double diff = (q_new - enc_prev_q_[i]) / dt_enc;
    // 中值 3：当前差分、上次差分、上次滤波输出的原始差分近似
    double a = diff, b = enc_prev_diff_[i], c = enc_vel_[i];
    double med = (a > b) ? ((b > c) ? b : ((a > c) ? c : a))
                         : ((a > c) ? a : ((b > c) ? c : b));
    const JointConfig& j = cfg_.legs[i / kJointsPerLeg].joints[i % kJointsPerLeg];
    const double rc = 1.0 / (2.0 * kPi * j.vel_filter_hz);
    const double alpha = dt_enc / (rc + dt_enc);
    enc_vel_[i] += alpha * (med - enc_vel_[i]);
    enc_prev_diff_[i] = diff;
    enc_prev_q_[i] = q_new;
}

void SimBackend::pushFeedback(int i) {
    const JointConfig& j = cfg_.legs[i / kJointsPerLeg].joints[i % kJointsPerLeg];
    DelayedSample ds;
    ds.t = t_ + cfg_.sim.fb_delay_s;
    // 电机端反馈（rad，电机自身刻度 = 关节刻度 × R × sign）
    ds.motor_q = motor_q_[i] * j.R * j.sign;
    ds.motor_v = motor_v_[i] * j.R * j.sign;
    // 电流：τ_motor = Kt·gear·I → 由对象反推（用最近命令近似，见 exchange 存值）
    ds.current_a = last_current_[i];
    ds.coil = 35.0;   // 恒温（温升模型未建，门限逻辑仍可测）
    ds.board = 32.0;
    ds.bus_v = 48.0;
    ds.enc_q = q_[i];   // MPT 装于关节端：直接量负载角
    ds.valid = true;
    delay_[i].push_back(ds);
}

void SimBackend::stepGrip(int leg, GripCmd cmd, double dt) {
    GripSim& gs = grip_[leg];
    const SimConfig& sc = cfg_.sim;
    const GaitConfig& gc = cfg_.gait;
    const bool opt = gc.grip_optimistic;

    // ── 动作启动 ──
    // 旧模式：边沿触发看上报相位（B25 语义，两层同步）。
    // 乐观模式：看物理层——上报相位可能已乐观到位而机构仍在动作，
    // 同向指令不重启、反向指令必须能中断在途动作（冻结期换向重试）。
    // Fault 锁存：拒绝一切新指令，但物理推进必须继续（提前 return
    // 会冻结物理层 → 永不 verified → 永不恢复）。verified 后的解锁
    // 恢复在物理推进之后处理；机构真卡死则保持 Fault（安全停）。
    const bool stale_latch = gs.stale && opt;
    const GripPhase ref = opt ? gs.phys : gs.phase;
    const bool new_action =
        !stale_latch &&
        cmd != GripCmd::Hold &&
        !(cmd == GripCmd::Close && ref == GripPhase::Closed) &&
        !(cmd == GripCmd::Open && ref == GripPhase::Open) &&
        (cmd != gs.active || (ref != GripPhase::Closing &&
                              ref != GripPhase::Opening));
    if (new_action) {
        // 乐观模式换向判定看物理动作方向（中断在途闭合→Open 需静默）
        const bool prev_close = gs.phys == GripPhase::Closed ||
                                gs.phys == GripPhase::Closing;
        const bool prev_open = gs.phys == GripPhase::Open ||
                               gs.phys == GripPhase::Opening;
        const bool reversing = opt
            ? ((cmd == GripCmd::Open && prev_close) ||
               (cmd == GripCmd::Close && prev_open))
            : ((gs.last_dir == GripCmd::Close && cmd == GripCmd::Open) ||
               (gs.last_dir == GripCmd::Open && cmd == GripCmd::Close));
        gs.active = cmd;
        gs.verified = false;
        gs.measured = -1.0;
        gs.motion_start = -1.0;
        gs.cmd_start = t_;
        gs.stale = false;
        gs.confirm_t = -1.0;
        // 物理层（B25 逐拍语义）：旧模式 timer=0 起步（启动拍递减、
        // 归零拍装载动作时长）；乐观模式预载（回归零差异只约束旧模式）。
        // 换向先排静默；旧模式静默结束拍预载动作时长（B25 原语义，
        // timer=0 再排一拍会慢一拍——回归 118 行 diff 的教训）。
        gs.phys = (cmd == GripCmd::Close) ? GripPhase::Closing : GripPhase::Opening;
        gs.phys_settling = reversing;
        gs.phys_timer = reversing ? sc.grip_settle_s
                      : (!opt ? 0.0
                              : (cmd == GripCmd::Close ? sc.grip_close_s
                                                       : sc.grip_open_s)
                                    * sc.grip_time_scale);
        if (opt) {
            // 乐观层：静默+预测动作时长一次排完（1b 标定 μ+2σ）
            gs.settling = false;
            gs.timer = (reversing ? sc.grip_settle_s : 0.0) +
                       (cmd == GripCmd::Close ? gc.grip_T_close_s
                                              : gc.grip_T_open_s);
        } else {
            // 旧模式：上报层与物理层同步（B25 行为）
            gs.settling = reversing;
            gs.timer = gs.phys_timer;
        }
        gs.phase = gs.phys;
    }

    // ── 物理真值推进（对象模型，逐拍复刻 B25 stepGrip）──
    // 每拍先递减；归零拍：静默段结束→当拍装载动作时长（B25 语义），
    // 旧模式 timer=0 起步（motion_start 未记录）→下一拍才装载；
    // 否则完成。
    if (gs.phys == GripPhase::Closing || gs.phys == GripPhase::Opening) {
        gs.phys_timer -= dt;
        if (gs.phys_timer <= 0.0) {
            // 方向取自物理相位而非 active：乐观计时可能先到位并把
            // active 置 Hold，用 active 会把物理完成错判成 Open →
            // verified=1 但方向错 → 冻结指令反复重启（1a 死锁根因）。
            // 旧模式 active 恒等于物理方向，行为逐拍不变。
            const bool phys_close = gs.phys == GripPhase::Closing;
            if (gs.phys_settling) {
                gs.phys_settling = false;
                gs.phys_timer = (phys_close ? sc.grip_close_s
                                            : sc.grip_open_s)
                                * sc.grip_time_scale;
                gs.motion_start = t_;
            } else {
                gs.phys = phys_close ? GripPhase::Closed : GripPhase::Open;
                gs.last_dir = phys_close ? GripCmd::Close : GripCmd::Open;
                if (gs.motion_start >= 0.0) gs.measured = t_ - gs.motion_start;
                gs.verify_delay = sc.grip_verify_delay_s;
            }
        }
    }
    // 物理证据（霍尔判定）延迟可见
    if (!gs.verified &&
        (gs.phys == GripPhase::Closed || gs.phys == GripPhase::Open)) {
        gs.verify_delay -= dt;
        if (gs.verify_delay <= 0.0) gs.verified = true;
    }
    // Fault 恢复：物理真到位且证据可见 → 解锁，上报相位对齐物理，
    // 守卫（看 Closed&&verified）自然放行解冻恢复行走。
    if (stale_latch && gs.verified) {
        gs.stale = false;
        gs.phase = gs.phys;
    }

    // ── 上报相位推进 ──
    if (!opt) {
        // 旧模式：上报层=物理层（无证据延迟概念，保持 B25 行为）。
        // confirm_t 只在到位边沿记录（每拍刷新会污染实测时长统计）。
        const bool done_edge =
            (gs.phase == GripPhase::Closing || gs.phase == GripPhase::Opening) &&
            (gs.phys == GripPhase::Closed || gs.phys == GripPhase::Open);
        gs.phase = gs.phys;
        gs.settling = gs.phys_settling;
        if (done_edge) {
            gs.confirm_t = t_;
            gs.active = GripCmd::Hold;
        }
        gs.verified = gs.phys == GripPhase::Closed || gs.phys == GripPhase::Open;
        gs.stale = false;
        return;
    }
    if (gs.phase == GripPhase::Closing || gs.phase == GripPhase::Opening) {
        gs.timer -= dt;
        if (gs.timer <= 0.0) {
            // 乐观到位：相位切换不等物理证据（守卫看 verified）
            gs.phase = (gs.active == GripCmd::Close) ? GripPhase::Closed
                                                     : GripPhase::Open;
            gs.confirm_t = t_;
            gs.active = GripCmd::Hold;
        }
    }
    // 超时看护：指令发出后（含静默+预测+裕量）迟迟无物理确认 → Fault。
    // 锚在指令时刻而非乐观到位时刻：欠预测（T<真实）时指令可能被
    // 冻结期规则反复重启，乐观到位永不发生，锚 confirm_t 会永不触发。
    // Fault 锁存后守卫 verified=false 冻结相位（安全停），指令转 Hold
    // 不再干扰在途机构动作，物理完成后 verified=true 自动解冻恢复。
    const double pred_T = gs.last_dir == GripCmd::Close ||
                                  gs.active == GripCmd::Close
                              ? gc.grip_T_close_s : gc.grip_T_open_s;
    if (!gs.verified && gs.cmd_start >= 0.0 &&
        (gs.phys == GripPhase::Closing || gs.phys == GripPhase::Opening) &&
        t_ - gs.cmd_start > sc.grip_settle_s + pred_T + gc.grip_stale_s) {
        gs.phase = GripPhase::Fault;
        gs.stale = true;
    }
}

void SimBackend::exchange(const double motor_tau[kNumJoints],
                          const GripCmd grip[kNumLegs], double dt) {
    if (!started_) return;
    // 电流估计（反馈帧里的电流 = 命令力矩 / Kt / gear，理想驱动器）
    for (int i = 0; i < kNumJoints; ++i) {
        const JointConfig& j = cfg_.legs[i / kJointsPerLeg].joints[i % kJointsPerLeg];
        const double kt_gear = (j.motor_model == "5060") ? 0.089 * 81.0 : 0.024 * 101.0;
        last_current_[i] = motor_tau[i] / kt_gear;
    }
    // 子步积分（1ms）
    const int nsub = 5;
    const double h = dt / nsub;
    for (int k = 0; k < nsub; ++k) {
        for (int i = 0; i < kNumJoints; ++i) integrate(motor_tau[i], i, h);
        t_ += h;
    }
    // 请求-应答：本拍发了帧 → 生成反馈样本（延迟后可见）
    for (int i = 0; i < kNumJoints; ++i) pushFeedback(i);
    for (int leg = 0; leg < kNumLegs; ++leg) stepGrip(leg, grip[leg], dt);
}

void SimBackend::fillRaw(State& s) {
    const double t_now = t_;
    for (int i = 0; i < kNumJoints; ++i) {
        const JointConfig& j = cfg_.legs[i / kJointsPerLeg].joints[i % kJointsPerLeg];
        // 弹出延迟到期样本
        while (!delay_[i].empty() && delay_[i].front().t <= t_now) {
            latest_[i] = delay_[i].front();
            delay_[i].pop_front();
            has_latest_[i] = true;
            last_fb_t_[i] = latest_[i].t - cfg_.sim.fb_delay_s;
        }
        if (!has_latest_[i]) {
            s.fb_valid[i] = false;
            s.fb_age_us[i] = static_cast<uint64_t>(1e9);
            continue;
        }
        const DelayedSample& ds = latest_[i];
        s.motor_q[i] = ds.motor_q;
        s.motor_v[i] = ds.motor_v;
        s.current_a[i] = ds.current_a;
        s.coil_temp[i] = ds.coil;
        s.board_temp[i] = ds.board;
        s.bus_v[i] = ds.bus_v;
        // 电机端力矩（由电流反推）
        const double kt_gear = (j.motor_model == "5060") ? 0.089 * 81.0 : 0.024 * 101.0;
        s.tau_fb[i] = ds.current_a * kt_gear;   // MitCtl 再换算关节端

        const double age = t_now - last_fb_t_[i];
        s.fb_age_us[i] = static_cast<uint64_t>(age * 1e6);

        if (j.is_p) {
            // MPT 200Hz 采样保持：只在采样时刻更新保持值
            const double enc_period = 1.0 / cfg_.sim.enc_sample_hz;
            if (t_now - enc_last_sample_t_[i] >= enc_period - 1e-9) {
                const double dt_enc = enc_init_[i]
                                          ? t_now - enc_last_sample_t_[i]
                                          : enc_period;
                enc_last_sample_t_[i] = t_now;
                // 仿真 enc_q 已是关节角（真实链路中的 enc_direction 对齐
                // 在仿真里等价于恒等变换），直接采样保持。
                enc_held_q_[i] = ds.enc_q;
                encoderFilter(i, enc_held_q_[i], dt_enc);
            }
            s.q[i] = enc_held_q_[i];
            s.v[i] = enc_vel_[i];
            s.fb_valid[i] = enc_valid_[i] && age < j.enc_fb_timeout_s;
        } else {
            s.fb_valid[i] = age < j.motor_fb_timeout_s;
            // Y 的 q/v 由 MitCtl 分流（sign 换算+低通）
        }
    }
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const GripSim& gs = grip_[leg];
        s.grip[leg].phase = gs.phase;
        s.grip[leg].confirm_time_s = gs.confirm_t;
        s.grip[leg].confirmed = gs.phase == GripPhase::Closed ||
                                gs.phase == GripPhase::Open;
        s.grip[leg].verified = gs.verified;
        s.grip[leg].phys_phase = gs.phys;
        s.grip[leg].measured_action_s = gs.measured;
        s.grip[leg].action_start_s = gs.motion_start;
    }
}

void SimBackend::stop() {
    started_ = false;
}

std::unique_ptr<Backend> makeSimBackend(const AppConfig& cfg) {
    return std::make_unique<SimBackend>(cfg);
}

} // namespace ws