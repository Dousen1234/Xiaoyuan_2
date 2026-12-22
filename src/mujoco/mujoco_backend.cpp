#include "mujoco_backend.h"

#include <cmath>
#include <cstdio>
#include <cstring>

#include <mujoco/mujoco.h>

namespace ws {

namespace {
constexpr int kSub = 5;   // 200Hz 控制拍内 5×1ms 子步（与 SimBackend 一致）

inline double sgn(double x) { return (x > 0.0) - (x < 0.0); }

// 单质量隐式积分（与 SimBackend::implicitStep 同款；库仑隐式化防抖振）
double implicitStep(double v0, double tau_in, double Jm, double bm, double Fcm,
                    double h) {
    const double v_eps = 0.01;
    const double k_lin = Fcm / v_eps;
    double v1 = (Jm * v0 + h * tau_in) / (Jm + h * (bm + k_lin));
    if (std::abs(v1) < v_eps) return v1;
    const double fs = (v1 > 0.0) ? Fcm : -Fcm;
    v1 = (Jm * v0 + h * (tau_in - fs)) / (Jm + h * bm);
    if (v0 * v1 < 0.0 && std::abs(tau_in) <= Fcm) return 0.0;
    return v1;
}

double ktGear(const JointConfig& j) {
    return (j.motor_model == "5060") ? 0.089 * 81.0 : 0.024 * 101.0;
}
} // namespace

MujocoBackend::MujocoBackend(const AppConfig& cfg) : cfg_(cfg) {}

MujocoBackend::~MujocoBackend() {
    if (d_) mj_deleteData(d_);
    if (m_) mj_deleteModel(m_);
}

bool MujocoBackend::start(std::string& err) {
    char merr[1024] = {};
    m_ = mj_loadXML(cfg_.mj_model.c_str(), nullptr, merr, sizeof merr);
    if (!m_) {
        err = std::string("MJCF 加载失败：") + merr;
        return false;
    }
    // URDF 对象保留 J_M 自由度（锁定微限位，恒 0）→ nq=10；calibrated nq=9
    const int nq_expect = kNumJoints + 1 + (cfg_.dyn_urdf ? 1 : 0);
    if (m_->nq != nq_expect || m_->nu != kNumJoints ||
        m_->neq != kNumLegs || std::abs(m_->opt.timestep - 0.001) > 1e-9) {
        err = "MJCF 结构不符（nq=" + std::to_string(nq_expect) +
              ", nu=8, neq=2, timestep=1ms）";
        return false;
    }
    const int basejid = mj_name2id(m_, mjOBJ_JOINT, "base_x");
    if (basejid < 0 || m_->jnt_type[basejid] != mjJNT_SLIDE) {
        err = "MJCF 缺少浮动基座 slide 关节 base_x（方案 B）";
        return false;
    }
    baseadr_ = m_->jnt_qposadr[basejid];
    basedof_ = m_->jnt_dofadr[basejid];
    d_ = mj_makeData(m_);

    // 对象侧参数副本。注意：手爪时序不可缩短静默来"提前锁定"——
    // 实验证明提前 0.15s 锁定会在足端高速回摆时钉死锚点，几何失配
    // 使双支撑期 Y1 力矩持续饱和 → 治理器 hold 永不解除（B5 死锁）。
    // 保持与 Sim/Real 相同时序（settle 0.35 + close 0.30）。
    sim_ = cfg_.sim;

    const char* jn[kJointsPerLeg] = {"Y1", "P1", "P2", "Y2"};
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const char* ln = (leg == 0) ? "A" : "B";
        char name[64];
        for (int k = 0; k < kJointsPerLeg; ++k) {
            const int i = leg * kJointsPerLeg + k;
            std::snprintf(name, sizeof name, "%s_%s", ln, jn[k]);
            const int jid = mj_name2id(m_, mjOBJ_JOINT, name);
            std::snprintf(name, sizeof name, "m_%s_%s", ln, jn[k]);
            actid_[i] = mj_name2id(m_, mjOBJ_ACTUATOR, name);
            if (jid < 0 || actid_[i] < 0) {
                err = std::string("MJCF 缺少关节/执行器 ") + ln + "_" + jn[k];
                return false;
            }
            dofadr_[i] = m_->jnt_dofadr[jid];
            arm_base_[i] = m_->dof_armature[dofadr_[i]];
            damp_base_[i] = m_->dof_damping[dofadr_[i]];
        }
        std::snprintf(name, sizeof name, "w_%s_grip", ln);
        eqid_[leg] = mj_name2id(m_, mjOBJ_EQUALITY, name);
        std::snprintf(name, sizeof name, "%s_grip", ln);
        const int bid = mj_name2id(m_, mjOBJ_BODY, name);
        std::snprintf(name, sizeof name, "%s_tip", ln);
        tipsite_[leg] = mj_name2id(m_, mjOBJ_SITE, name);
        if (eqid_[leg] < 0 || bid < 0 || m_->body_mocapid[bid] < 0 ||
            tipsite_[leg] < 0) {
            err = std::string("MJCF 缺少手爪约束/mocap/site：") + ln;
            return false;
        }
        mocapid_[leg] = m_->body_mocapid[bid];
    }

    // ── URDF 尺蠖初始位形（manual 起动口径）：贴轨 z=580、双爪锚定。
    // 零位（q=0）足端 s=+D1=70、z=619.91 不在轨上；用平面 IK 摆到
    // A s=+70 / B s=−70 → 爪世界 x=±295（髋 ±225 + s），间距 590mm。
    // 起动定相由实测足端反解（seeded_）：c=−f.y=s →
    // t_A=(S−70)/v=1.3125s、offB=(S+70)/v=3.0625s。相位差 1.75s <
    // Tfix=4.375，支撑交替成立（无双悬空）。grip_hold 不依赖半周期对称。
    if (cfg_.dyn_urdf) {
        d_->qpos[baseadr_] = 0.0;
        const double s0[kNumLegs] = {+cfg_.geom.D1, -cfg_.geom.D1};
        for (int leg = 0; leg < kNumLegs; ++leg) {
            Vec3 f{0.0, -s0[leg], cfg_.gait.z_rail};
            double q3[3];
            if (!legInverse(cfg_.geom, f, q3)) {
                err = "URDF 初始位形不可达（检查 z_rail 与几何）";
                return false;
            }
            for (int k = 0; k < kJointsPerLeg; ++k) {
                const int i = leg * kJointsPerLeg + k;
                const double q = (k < 3) ? q3[k] : 0.0;
                d_->qpos[dofadr_[i]] = q;
                motor_q_[i] = q;
            }
        }
        mj_forward(m_, d_);
        for (int leg = 0; leg < kNumLegs; ++leg) {
            grip_[leg].phase = GripPhase::Closed;
            grip_[leg].phys = GripPhase::Closed;
            grip_[leg].last_dir = GripCmd::Close;
            grip_[leg].confirm_t = 0.0;
            grip_[leg].verified = true;
            applyGripAnchor(leg, true);
            support_prev_[leg] = true;
        }
        support_seen_ = true;
        mj_forward(m_, d_);
        started_ = true;
        return true;
    }

    // 初始位形（方案 B 浮动基座）：机身初始居中 base_x0=0；两腿名义足端
    // （Sim 口径，基座系）+ base_x0 = 世界锚点。导轨行程有限，居中给后续
    // 行走留最大余量。
    const SpeedProfile& p = cfg_.gait.profile;
    const double tB0 = 0.5 * p.T_c;
    const double nomA = p.S_mm;
    const double nomB = (tB0 < p.T_fix) ? p.S_mm - p.v_mm_s * tB0 : 0.0;
    const double base_x0 = 0.0;
    d_->qpos[baseadr_] = base_x0;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        Vec3 f;
        f.y = cfg_.gait.y_rail;
        f.z = cfg_.gait.z_rail;
        f.x = (leg == 0) ? nomA : nomB;
        double q3[3];
        if (!legInverse(cfg_.geom, f, q3)) {
            err = "仿真初始位形不可达";
            return false;
        }
        for (int k = 0; k < 3; ++k) {
            const int i = leg * kJointsPerLeg + k;
            d_->qpos[dofadr_[i]] = q3[k];
            motor_q_[i] = q3[k];
        }
    }
    mj_forward(m_, d_);

    // 手爪初始：双支撑双夹持（锚点放到各腿当前末端位置）
    for (int leg = 0; leg < kNumLegs; ++leg) {
        grip_[leg].phase = GripPhase::Closed;
        grip_[leg].phys = GripPhase::Closed;
        grip_[leg].last_dir = GripCmd::Close;
        grip_[leg].confirm_t = 0.0;
        grip_[leg].verified = true;
        applyGripAnchor(leg, true);
    }
    mj_forward(m_, d_);
    started_ = true;
    return true;
}

void MujocoBackend::applyGripAnchor(int leg, bool closed) {
    if (closed) {
        // 夹在哪锚在哪：mocap 移到当前末端世界位置（mj_forward 后读取）
        const mjtNum* p = d_->site_xpos + 3 * tipsite_[leg];
        mjtNum* mp = d_->mocap_pos + 3 * mocapid_[leg];
        mp[0] = p[0]; mp[1] = p[1]; mp[2] = p[2];
    }
    d_->eq_active[eqid_[leg]] = closed ? 1 : 0;
}

void MujocoBackend::exchange(const double motor_tau[kNumJoints],
                             const GripCmd grip[kNumLegs], double dt) {
    if (!started_) return;
    const SimConfig& sc = sim_;
    const double h = dt / kSub;
    const double bw = sc.backlash_rad;

    // 恢复上一拍临时并入的电机侧惯量/粘性（MJCF 基础值 = 负载侧）
    for (int i = 0; i < kNumJoints; ++i) {
        m_->dof_armature[dofadr_[i]] = arm_base_[i];
        m_->dof_damping[dofadr_[i]] = damp_base_[i];
    }

    // 电流估计（理想驱动器：反馈电流 = 命令力矩 / Kt / gear）
    for (int i = 0; i < kNumJoints; ++i) {
        const JointConfig& j = cfg_.legs[i / kJointsPerLeg].joints[i % kJointsPerLeg];
        last_current_[i] = motor_tau[i] / ktGear(j);
    }

    for (int sub = 0; sub < kSub; ++sub) {
        // ── 关节端力矩（虚功）+ 经验重力注入 ──
        double grav[kNumJoints];
        for (int i = 0; i < kNumJoints; ++i) {
            const JointConfig& j = cfg_.legs[i / kJointsPerLeg].joints[i % kJointsPerLeg];
            const int a = dofadr_[i];
            const double q = d_->qpos[a];
            // urdf 模式：MJCF 含 URDF 真质量/惯量 + gravity=−9.81，重力由
            // MuJoCo 真多体接管，不再注入经验单关节重力（会双重补偿）。
            grav[i] = cfg_.dyn_urdf
                ? 0.0
                : sc.grav_A[i] * std::cos(q) + sc.grav_B[i] * std::sin(q) +
                  sc.grav_C[i];
            d_->ctrl[actid_[i]] = j.sign * j.R * motor_tau[i];
            d_->qfrc_applied[a] = -grav[i];   // 对象方程 J q̈ = τ − grav
        }

        // ── P 关节齿隙：空程子步电机侧独立积分 / 撞齿动量合并 ──
        for (int i = 0; i < kNumJoints; ++i) {
            const JointConfig& j = cfg_.legs[i / kJointsPerLeg].joints[i % kJointsPerLeg];
            const int a = dofadr_[i];
            if (!j.is_p) {
                motor_q_[i] = d_->qpos[a];   // 直驱：随负载（子步后刷新）
                continue;
            }
            const double J = sc.J_joint[i], Jm = 0.25 * J;
            const double b = sc.viscous[i], bm = 0.2 * b;
            const double q = d_->qpos[a], v = d_->qvel[a];
            // 每子步恢复基础参数：本子步默认空程（ctrl 清零），啮合分支再并入
            m_->dof_armature[a] = arm_base_[i];
            m_->dof_damping[a] = damp_base_[i];
            const bool was_engaged = engaged_prev_[i];
            engaged_prev_[i] = false;
            const double gap = motor_q_[i] - q;
            // 间隙边界数值抖振：负载速度每子步微小变化会让 gap 在 bw±ε
            // 间摆动，若严格贴边判啮合则啮合↔空程每子步交替，负载速度在
            // v 与动量合并值之间跳动（P2 实测 ~4rad/s 抖动 → 电机侧速度
            // 门误杀）。加迟滞：越过边界 hyst 才重新判啮合，深入齿隙内
            // 则保持空程自由飞行。
            const double hyst = 1e-4;
            int contact = 0;
            if (gap >= bw + hyst) contact = +1;
            else if (gap <= -bw - hyst) contact = -1;
            else if (gap >= bw - 1e-9 && was_engaged) contact = +1;
            else if (gap <= -bw + 1e-9 && was_engaged) contact = -1;

            if (contact != 0) {
                // 啮合候选：一体隐式预测，检查单侧接触力（只推不拉）
                const double Fc = sc.coulomb[i];
                const double drive = j.sign * j.R * motor_tau[i] - grav[i];
                const double v_com = implicitStep(v, drive, J + Jm, b + bm, Fc, h);
                const double acc = (v_com - v) / h;
                const double fc_eff = (std::abs(v_com) < 0.01)
                                          ? Fc * v_com / 0.01
                                          : Fc * sgn(v_com);
                const double tau_contact = J * acc + b * v_com + fc_eff + grav[i];
                if (contact * tau_contact >= 0.0) {
                    // 继续啮合：电机侧惯量/粘性并入 MJCF，负载侧由 MuJoCo 积分
                    d_->ctrl[actid_[i]] = j.sign * j.R * motor_tau[i];
                    m_->dof_armature[a] = arm_base_[i] + Jm;
                    m_->dof_damping[a] = damp_base_[i] + bm;
                    engaged_prev_[i] = true;
                    continue;   // motor_q/v 子步后由负载刷新
                }
                // 脱离 → 空程
            }
            // 空程：MuJoCo 只积分负载（基础 armature/damping，ctrl=0）
            m_->dof_armature[a] = arm_base_[i];
            m_->dof_damping[a] = damp_base_[i];
            engaged_prev_[i] = false;
            d_->ctrl[actid_[i]] = 0.0;
            const double tau_joint = j.sign * j.R * motor_tau[i];
            const double vm_new = implicitStep(motor_v_[i], tau_joint, Jm, bm, 0.0, h);
            double mq = motor_q_[i] + vm_new * h;
            // 负载侧本子步由 MuJoCo 积分（τ=0，仅摩擦+重力），预测位置用于撞齿检测
            const double vl_pred = d_->qvel[a];   // 上子步末速度近似
            const double lq_pred = q + vl_pred * h;
            const double gap2 = mq - lq_pred;
            if (gap2 > bw || gap2 < -bw) {
                // 撞齿：完全非弹性动量合并，写回 MuJoCo 负载速度
                const int side = (gap2 > 0.0) ? +1 : -1;
                const double v_merge = (Jm * vm_new + J * vl_pred) / (Jm + J);
                d_->qvel[a] = v_merge;
                motor_v_[i] = v_merge;
                motor_q_[i] = lq_pred + side * bw;
                // 本子步按啮合参数积分（惯量并入）
                m_->dof_armature[a] = arm_base_[i] + Jm;
                m_->dof_damping[a] = damp_base_[i] + bm;
                d_->ctrl[actid_[i]] = tau_joint;
                engaged_prev_[i] = true;
            } else {
                motor_v_[i] = vm_new;
                motor_q_[i] = mq;
            }
        }

        mj_step(m_, d_);
        t_ += h;

        // ── 子步后：啮合/直驱关节的电机侧随负载刷新 ──
        for (int i = 0; i < kNumJoints; ++i) {
            const JointConfig& j = cfg_.legs[i / kJointsPerLeg].joints[i % kJointsPerLeg];
            const int a = dofadr_[i];
            if (!j.is_p) {
                motor_q_[i] = d_->qpos[a];
                motor_v_[i] = d_->qvel[a];
            } else if (engaged_prev_[i]) {
                const double gap = motor_q_[i] - d_->qpos[a];
                const int side = (gap >= 0.0) ? +1 : -1;
                motor_q_[i] = d_->qpos[a] + side * bw;
                motor_v_[i] = d_->qvel[a];
            }
        }
    }

    // 请求-应答反馈（延迟队列）+ 手爪时序
    for (int i = 0; i < kNumJoints; ++i) pushFeedback(i);
    for (int leg = 0; leg < kNumLegs; ++leg) {
        // grip_hold 替身：爪指令恒 Hold，锚定切换由 setSupport 边沿驱动
        if (cfg_.gait.grip_hold) continue;
        const GripPhase before = grip_[leg].phys;
        stepGrip(leg, grip[leg], dt);
        const GripPhase after = grip_[leg].phys;
        // 物理到位边沿 → 切换 connect 约束（Closed 时锚到当前末端）。
        // 必须看物理层而非上报层：乐观模式下相位可提前到位，提前锚定
        // 会把还没夹上的足端锁住（旧模式两层同步，行为不变）。
        if (after != before &&
            (after == GripPhase::Closed || after == GripPhase::Open)) {
            mj_forward(m_, d_);
            applyGripAnchor(leg, after == GripPhase::Closed);
        }
    }
}

void MujocoBackend::setSupport(const bool support[kNumLegs]) {
    if (!started_ || !cfg_.gait.grip_hold) return;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const bool changed = support_seen_ && support[leg] != support_prev_[leg];
        support_prev_[leg] = support[leg];
        if (!changed) continue;
        GripSim& gs = grip_[leg];
        // 保持窗边界名义足端几乎静止（s5 端点速度 0），边沿拍切锚安全
        mj_forward(m_, d_);
        applyGripAnchor(leg, support[leg]);
        gs.phys = gs.phase = support[leg] ? GripPhase::Closed : GripPhase::Open;
        gs.last_dir = support[leg] ? GripCmd::Close : GripCmd::Open;
        gs.active = GripCmd::Hold;
        gs.confirm_t = t_;
        gs.verified = true;
        gs.stale = false;
        gs.measured = cfg_.gait.profile.T_hand_s * 0.5;   // 替身动作时长
        gs.motion_start = t_ - gs.measured;
    }
    support_seen_ = true;
}

void MujocoBackend::pushFeedback(int i) {
    const JointConfig& j = cfg_.legs[i / kJointsPerLeg].joints[i % kJointsPerLeg];
    DelayedSample ds;
    ds.t = t_ + cfg_.sim.fb_delay_s;
    ds.motor_q = motor_q_[i] * j.R * j.sign;
    ds.motor_v = motor_v_[i] * j.R * j.sign;
    ds.current_a = last_current_[i];
    ds.coil = 35.0;
    ds.board = 32.0;
    ds.bus_v = 48.0;
    ds.enc_q = d_->qpos[dofadr_[i]];   // MPT 装于关节端：量负载角
    ds.valid = true;
    delay_[i].push_back(ds);
}

void MujocoBackend::stepGrip(int leg, GripCmd cmd, double dt) {
    GripSim& gs = grip_[leg];
    const SimConfig& sc = sim_;
    const GaitConfig& gc = cfg_.gait;
    const bool opt = gc.grip_optimistic;

    // Fault 锁存：拒绝一切新指令，但物理推进必须继续（提前 return
    // 会冻结物理层 → 永不 verified → 永不恢复）。verified 后的解锁
    // 恢复在物理推进之后处理；机构真卡死则保持 Fault（安全停）。
    const bool stale_latch = gs.stale && opt;
    // 旧模式看上报相位（B25 语义）；乐观模式看物理层：上报可能已乐观
    // 到位而机构仍在动作，同向不重启、反向必须能中断在途动作。
    const GripPhase ref = opt ? gs.phys : gs.phase;
    const bool new_action =
        !stale_latch &&
        cmd != GripCmd::Hold &&
        !(cmd == GripCmd::Close && ref == GripPhase::Closed) &&
        !(cmd == GripCmd::Open && ref == GripPhase::Open) &&
        (cmd != gs.active || (ref != GripPhase::Closing &&
                              ref != GripPhase::Opening));
    if (new_action) {
        // 乐观模式换向判定看物理动作方向（中断在途闭合→Open 需静默）。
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
        // 物理层：旧模式 timer=0 起步（逐拍复刻 B25，预载会快一拍）；
        // 乐观模式预载真实时长（回归零差异只约束旧模式）。换向排静默。
        gs.phys = (cmd == GripCmd::Close) ? GripPhase::Closing : GripPhase::Opening;
        gs.phys_settling = reversing;
        gs.phys_timer = reversing ? sc.grip_settle_s
                      : (!opt ? 0.0
                              : (cmd == GripCmd::Close ? sc.grip_close_s
                                                       : sc.grip_open_s)
                                    * sc.grip_time_scale);
        if (opt) {
            gs.settling = false;
            gs.timer = (reversing ? sc.grip_settle_s : 0.0) +
                       (cmd == GripCmd::Close ? gc.grip_T_close_s
                                              : gc.grip_T_open_s);
        } else {
            gs.settling = reversing;
            gs.timer = gs.phys_timer;
        }
        gs.phase = gs.phys;
    }

    // 物理真值推进（逐拍复刻 B25 stepGrip：静默归零拍当拍装载动作
    // 时长；旧模式 0 起步（motion_start 未记录）下一拍装载；否则完成）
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

    if (!opt) {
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
            gs.phase = (gs.active == GripCmd::Close) ? GripPhase::Closed
                                                     : GripPhase::Open;
            gs.confirm_t = t_;
            gs.active = GripCmd::Hold;
        }
    }
    // 超时看护：锚在指令时刻（欠预测时指令可能被反复重启，乐观到位
    // 永不发生，锚 confirm_t 会永不触发）。Fault 锁存后指令不再干扰
    // 在途机构动作，物理完成后 verified=true 自动解冻恢复。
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

void MujocoBackend::encoderFilter(int i, double q_new, double dt_enc) {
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

void MujocoBackend::fillRaw(State& s) {
    const double t_now = t_;
    for (int i = 0; i < kNumJoints; ++i) {
        const JointConfig& j = cfg_.legs[i / kJointsPerLeg].joints[i % kJointsPerLeg];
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
        s.tau_fb[i] = ds.current_a * ktGear(j);

        const double age = t_now - last_fb_t_[i];
        s.fb_age_us[i] = static_cast<uint64_t>(age * 1e6);

        if (j.is_p) {
            const double enc_period = 1.0 / cfg_.sim.enc_sample_hz;
            if (t_now - enc_last_sample_t_[i] >= enc_period - 1e-9) {
                const double dt_enc = enc_init_[i] ? t_now - enc_last_sample_t_[i]
                                                   : enc_period;
                enc_last_sample_t_[i] = t_now;
                enc_held_q_[i] = ds.enc_q;
                encoderFilter(i, enc_held_q_[i], dt_enc);
            }
            s.q[i] = enc_held_q_[i];
            s.v[i] = enc_vel_[i];
            s.fb_valid[i] = enc_valid_[i] && age < j.enc_fb_timeout_s;
        } else {
            s.fb_valid[i] = age < j.motor_fb_timeout_s;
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

double MujocoBackend::trueQ(int i) const {
    return d_ ? d_->qpos[dofadr_[i]] : 0.0;
}
double MujocoBackend::trueV(int i) const {
    return d_ ? d_->qvel[dofadr_[i]] : 0.0;
}
double MujocoBackend::baseX() const {
    return (d_ && baseadr_ >= 0) ? d_->qpos[baseadr_] : 0.0;
}
double MujocoBackend::baseV() const {
    return (d_ && basedof_ >= 0) ? d_->qvel[basedof_] : 0.0;
}

void MujocoBackend::stop() {
    if (!started_) return;
    for (int i = 0; i < kNumJoints; ++i) d_->ctrl[actid_[i]] = 0.0;
    started_ = false;
}

std::unique_ptr<Backend> makeMujocoBackend(const AppConfig& cfg) {
    return std::make_unique<MujocoBackend>(cfg);
}

} // namespace ws