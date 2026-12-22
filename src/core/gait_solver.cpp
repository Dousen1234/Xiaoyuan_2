#include "ws/gait_solver.h"

#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace ws {

namespace {

inline double s5(double u) {           // 五次多项式 0→1
    if (u <= 0.0) return 0.0;
    if (u >= 1.0) return 1.0;
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
}
inline double ds5(double u) {          // d s5 / du
    if (u <= 0.0 || u >= 1.0) return 0.0;
    return 30.0 * u * u * (1.0 - u) * (1.0 - u);
}

} // namespace

void GaitSolver::configure(const GaitConfig& cfg, const LegGeometry& geom) {
    cfg_ = cfg;
    geom_ = geom;
    if (cfg_.profile.level == 3 && !cfg_.v3_prerequisites_met)
        throw std::runtime_error(
            "V3 需三前提（手爪≤0.4s + 卸载≥80% + 前馈精度）确认后开放");
    last_.cycle_time_s = cfg_.profile.T_c;
}

// 腿本地相位 → 足端目标/速度（闭式）。t ∈ [0,Tc)。
Vec3 GaitSolver::nominalFoot(int leg, double t, Vec3& vel) const {
    const SpeedProfile& p = cfg_.profile;
    const double S = p.S_mm;
    if (cfg_.inchworm) {
        // 尺蠖直线：x≡0，沿 −y 轨道。支撑 +S→−S（机体沿 −y 前进）；
        // 飞行回摆 −S→+S；lift 朝机体（−z）。与 scan_signed.py 锁定公式
        // 一致：f.y = −(旧 x 轨迹)，vel.y = −(旧 vel.x)。
        Vec3 f;
        f.x = 0.0;
        if (t < p.T_fix) {
            f.y = -(S - p.v_mm_s * t);
            f.z = cfg_.z_rail;
            vel = {0.0, p.v_mm_s, 0.0};
        } else {
            const double u = (t - p.T_fix) / p.T_fly;
            f.y = S - 2.0 * S * s5(u);
            const double su = std::sin(kPi * u);
            f.z = cfg_.z_rail - cfg_.lift * su * su;
            vel.x = 0.0;
            vel.y = -2.0 * S * ds5(u) / p.T_fly;
            vel.z = -cfg_.lift * kPi * std::sin(2.0 * kPi * u) / p.T_fly;
        }
        (void)leg;
        return f;
    }
    Vec3 f;
    f.y = cfg_.y_rail;
    if (t < p.T_fix) {
        // 支撑相：足端固定于轨道，基座系中从 +S 匀速退到 −S
        f.x = S - p.v_mm_s * t;
        f.z = cfg_.z_rail;
        vel = {-p.v_mm_s, 0.0, 0.0};
    } else {
        // 飞行相 [Tfix, Tc)：全程 Tfly 五次多项式回摆 −S→+S，sin² 抬升
        // （+z，v3.0 勘误后）。报告 4.3 节：τ=(t−Tfix)/Tfly∈[0,1]，无驻留窗；
        // Tfly=Tfix−Thand（表 3），手爪时序余量已含在 Tfly 内，不再另扣。
        // s5 端点速度/加速度为 0，手爪窗（飞行相两端各 Thand/2）内足端低速。
        const double u = (t - p.T_fix) / p.T_fly;
        f.x = -S + 2.0 * S * s5(u);
        const double su = std::sin(kPi * u);
        f.z = cfg_.z_rail + cfg_.lift * su * su;
        vel.x = 2.0 * S * ds5(u) / p.T_fly;
        vel.y = 0.0;
        vel.z = cfg_.lift * kPi * std::sin(2.0 * kPi * u) / p.T_fly;
    }
    (void)leg;   // A/B 同式，相位差半周期由调用方的 t_leg 体现
    return f;
}

double GaitSolver::phaseOffsetB() const {
    const SpeedProfile& p = cfg_.profile;
    // 支撑相坐标：旧路径 x = S−v·t；inchworm −y = S−v·t（f.y=−x）
    const double c = cfg_.inchworm ? -walk_seed_[1].y : walk_seed_[1].x;
    if (c <= p.S_mm && c >= -p.S_mm && p.v_mm_s > 0.0) {
        const double tB0 = (p.S_mm - c) / p.v_mm_s;
        if (cfg_.inchworm) {
            // inchworm 的 t_cycle_ 已定相到 A 实测支撑时刻 tA0（seeded_），
            // 偏移须取相对值 tB0−tA0，否则 B 相位整体超前 tA0。
            const double cA = -walk_seed_[0].y;
            double off = tB0;
            if (cA <= p.S_mm && cA >= -p.S_mm)
                off = tB0 - (p.S_mm - cA) / p.v_mm_s;
            off = std::fmod(off, p.T_c);
            if (off < 0.0) off += p.T_c;
            return off;
        }
        return tB0;
    }
    return 0.5 * p.T_c;
}

// 段切换守卫（先夹后松）：任一腿即将失去支撑（双支撑→单支撑）时，
// 接替支撑腿必须已夹持确认，否则冻结相位等待。
bool GaitSolver::gripGuardOk(const State& s, double t_next) const {
    const SpeedProfile& p = cfg_.profile;
    const double offB = phaseOffsetB();
    const double tB_now = std::fmod(t_cycle_ + offB, p.T_c);
    const double tB_next = std::fmod(t_next + offB, p.T_c);
    const bool supA_now = t_cycle_ < p.T_fix;
    const bool supB_now = tB_now < p.T_fix;
    const bool supA_next = t_next < p.T_fix;
    const bool supB_next = tB_next < p.T_fix;
    // 乐观模式看物理确认（verified）：相位可能提前到位但机构还没夹上，
    // 松开另一腿前必须有物理证据。旧模式维持 B25 行为（看相位）。
    const bool opt = cfg_.grip_optimistic;
    const bool closedB = opt ? (s.grip[1].phase == GripPhase::Closed &&
                                s.grip[1].verified)
                             : s.grip[1].phase == GripPhase::Closed;
    const bool closedA = opt ? (s.grip[0].phase == GripPhase::Closed &&
                                s.grip[0].verified)
                             : s.grip[0].phase == GripPhase::Closed;
    if (supA_now && !supA_next && !closedB)
        return false;   // A 松开：B 必须已夹持
    if (supB_now && !supB_next && !closedA)
        return false;   // B 松开：A 必须已夹持
    return true;
}

void GaitSolver::applyTask(TaskId t, const State& s) {
    if (t == task_) return;
    if (t == TaskId::Walk) {
        beginWalk(s);
    } else {
        for (int leg = 0; leg < kNumLegs; ++leg)
            hold_foot_[leg] = last_.foot_target[leg];
        hold_captured_ = true;
    }
    task_ = t;
}

void GaitSolver::beginWalk(const State& s) {
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const double q[3] = {s.q[leg * kJointsPerLeg + 0],
                             s.q[leg * kJointsPerLeg + 1],
                             s.q[leg * kJointsPerLeg + 2]};
        blend_from_[leg] = legForward(geom_, q);
        walk_seed_[leg] = blend_from_[leg];
    }
    blending_ = true;
    blend_t_ = 0.0;
    t_cycle_ = 0.0;
    cycles_done_ = 0;
    phase_frozen_ = false;
    hand_active_ = false;
    hand_timer_ = 0.0;
    for (int leg = 0; leg < kNumLegs; ++leg)
        hand_done_[leg][0] = hand_done_[leg][1] = false;
    hold_release_t_ = cfg_.hold_release_s;   // 起动不因解冻等待卡住
    seeded_ = false;   // 等反馈有效后用真实足端重定相位种子
}

GaitOut GaitSolver::step(const State& s, const DynOut& prev_dyn, double dt) {
    GaitOut out = last_;

    // ── 手爪时长 EMA 在线自标定（乐观模式）──
    // 实测值 = 物理完成时刻 − 动作开始（不含换向静默），由后端上报。
    // 首次实测直接采纳；此后 EMA(α)。漂移报警只提示不改行为——
    // 预测 T 的正式更新由 1b 标定统计（μ+2σ）决定，EMA 用于监控磨损。
    if (cfg_.grip_optimistic) {
        for (int leg = 0; leg < kNumLegs; ++leg) {
            const GripState& gp = s.grip[leg];
            if (gp.measured_action_s <= 0.0 || gp.action_start_s < 0.0)
                continue;
            const double done_t = gp.action_start_s + gp.measured_action_s;
            const int dir = (gp.phase == GripPhase::Closed) ? 0 : 1;
            double& last_seen = ema_last_done_[leg][dir];
            if (done_t <= last_seen + 1e-9) continue;   // 同一次完成只采一次
            last_seen = done_t;
            double& ema = (dir == 0) ? ema_close_s_ : ema_open_s_;
            const double meas = gp.measured_action_s;
            if (ema <= 0.0) ema = meas;
            else ema += cfg_.grip_ema_alpha * (meas - ema);
            const double pred = (dir == 0) ? cfg_.grip_T_close_s
                                           : cfg_.grip_T_open_s;
            if (!drift_warned_[leg][dir] &&
                std::abs(meas - pred) > cfg_.grip_drift_alarm * pred) {
                drift_warned_[leg][dir] = true;
                std::fprintf(stderr,
                    "[gait] 手爪%c %s 实测 %.3fs 偏离预测 %.3fs >%.0f%%（磨损？）\n",
                    'A' + leg, dir == 0 ? "闭合" : "张开", meas, pred,
                    cfg_.grip_drift_alarm * 100.0);
            }
        }
    }

    // ── ② drain 任务：Freeze/Stop 任意拍切断；其余锁存到周期边界 ──
    TaskCommand cmd;
    while (queue_.pop(cmd)) {
        if (cmd.task == TaskId::Freeze || cmd.task == TaskId::Stop) {
            applyTask(cmd.task, s);
            has_pending_ = false;
        } else {
            pending_task_ = cmd.task;
            has_pending_ = true;
        }
    }
    if (has_pending_ && task_ == TaskId::Idle) {
        applyTask(pending_task_, s);     // Idle→Walk 无需等边界
        has_pending_ = false;
    }
    out.task_id = task_;

    const SpeedProfile& p = cfg_.profile;

    // ── Idle / Freeze / Stop：保持位形，零速度，手爪 Hold ──
    if (task_ != TaskId::Walk) {
        out.phase = 0.0;
        out.seg = Segment::DoubleSupport;
        out.support[0] = out.support[1] = true;
        out.phase_frozen = true;
        for (int leg = 0; leg < kNumLegs; ++leg) {
            out.foot_target[leg] = hold_captured_ ? hold_foot_[leg]
                                                  : Vec3{0.0, cfg_.y_rail, cfg_.z_rail};
            out.foot_vel[leg] = {0, 0, 0};
            out.grip_cmd[leg] = GripCmd::Hold;
        }
        last_ = out;
        return out;
    }

    // ── 起动定相：首个全反馈有效拍，用实测足端重定 blend 起点与 B 相位种子 ──
    // （任务在 t=0 推入时反馈尚无效，beginWalk 捕获的是零位形，必须在此修正）
    if (!seeded_) {
        bool all_valid = true;
        for (int i = 0; i < kNumJoints; ++i)
            if (!s.fb_valid[i]) all_valid = false;
        if (all_valid) {
            for (int leg = 0; leg < kNumLegs; ++leg) {
                const double q[3] = {s.q[leg * kJointsPerLeg + 0],
                                     s.q[leg * kJointsPerLeg + 1],
                                     s.q[leg * kJointsPerLeg + 2]};
                blend_from_[leg] = legForward(geom_, q);
                walk_seed_[leg] = blend_from_[leg];
            }
            if (cfg_.inchworm) {
                // inchworm 初始位形不在名义 t=0（s_A=+S）：用 A 实测支撑
                // 坐标反解 tA0 并定相 t_cycle_，否则名义目标与锚点差
                // (S−s_A) → P1 饱和、基座被拖、Y1 极限环（首跑实证）。
                const double cA = -walk_seed_[0].y;
                if (cA <= p.S_mm && cA >= -p.S_mm && p.v_mm_s > 0.0)
                    t_cycle_ = (p.S_mm - cA) / p.v_mm_s;
            }
            seeded_ = true;
        }
    }

    // ── 误差治理器降级：冻结相位（机体停在当前位形，保持夹持）──
    // 软起动混合期间不冻结：截断属正常追赶，冻结会把 blend 锁死（B9 实证）。
    if (prev_dyn.hold_request && !blending_) {
        if (!phase_frozen_) {
            // 进入冻结拍捕获实测足端：冻结期目标钉在真实位置。否则浮动
            // 基座被锚点拖停/摆动足触壁后，名义目标与实测持续偏差 →
            // 误差钉在治理器上限 → clip_streak 永不清零 → 死锁（V2 实证）。
            for (int leg = 0; leg < kNumLegs; ++leg) {
                bool valid = true;
                for (int k = 0; k < 3; ++k)
                    if (!s.fb_valid[leg * kJointsPerLeg + k]) valid = false;
                if (valid) {
                    const double q[3] = {s.q[leg * kJointsPerLeg + 0],
                                         s.q[leg * kJointsPerLeg + 1],
                                         s.q[leg * kJointsPerLeg + 2]};
                    hold_foot_[leg] = legForward(geom_, q);
                } else {
                    hold_foot_[leg] = last_.foot_target[leg];
                }
                hold_captured_ = true;
            }
        }
        phase_frozen_ = true;
        hold_release_t_ = 0.0;
    } else if (phase_frozen_) {
        hold_release_t_ += dt;
    }

    // ── grip_hold 手爪替身保持窗（inchworm）：任一腿进入飞行相两端窗
    // （[Tfix,Tfix+half) 松开 / [Tc−half,Tc) 重夹）→ 全局冻结 half 秒，
    // 全关节保持姿态（用户指定的夹/松耗时模拟），计时到点放行；每窗每
    // 周期只消费一次。名义相位时序不变，墙钟周期 = Tc+4·half = Tc+2·Thand。
    if (cfg_.grip_hold && !prev_dyn.hold_request && !blending_) {
        const double half = 0.5 * p.T_hand_s;
        if (hand_active_) {
            hand_timer_ += dt;
            if (hand_timer_ >= half) hand_active_ = false;
        } else if (!phase_frozen_) {
            const double tB_chk = std::fmod(t_cycle_ + phaseOffsetB(), p.T_c);
            const double tl[2] = {t_cycle_, tB_chk};
            for (int leg = 0; leg < kNumLegs && !hand_active_; ++leg) {
                if (tl[leg] >= p.T_fix && tl[leg] < p.T_fix + half &&
                    !hand_done_[leg][0]) {
                    hand_done_[leg][0] = true;
                    hand_active_ = true;
                    hand_timer_ = 0.0;
                } else if (tl[leg] >= p.T_c - half && !hand_done_[leg][1]) {
                    hand_done_[leg][1] = true;
                    hand_active_ = true;
                    hand_timer_ = 0.0;
                }
            }
            if (hand_active_) {
                // 窗边界名义足端几乎静止（s5 端点速度 0），直接钉名义值
                for (int leg = 0; leg < kNumLegs; ++leg) {
                    Vec3 vv;
                    hold_foot_[leg] = nominalFoot(leg, tl[leg], vv);
                }
                hold_captured_ = true;
            }
        }
    }

    // ── ③ 相位推进：时间为主；守卫失败冻结，条件恢复自动解冻 ──
    double t_next = t_cycle_ + dt;
    if (t_next >= p.T_c) t_next -= p.T_c;
    // grip_hold 窗内先夹后松由全局保持保证（接替腿保持夹持），守卫旁路
    const bool guard_ok = cfg_.grip_hold || gripGuardOk(s, t_next);
    if (!guard_ok || (cfg_.grip_hold && hand_active_)) {
        phase_frozen_ = true;
        hold_release_t_ = 0.0;
    } else if (phase_frozen_ && !prev_dyn.hold_request &&
               hold_release_t_ >= (cfg_.grip_hold ? 0.0 : cfg_.hold_release_s)) {
        // 仅在冻结→解冻的转换沿触发一次。缺少 phase_frozen_ 守卫会让
        // 此分支每拍重触发，blend_t_ 每拍清零 → w≈0 → 目标永久钉死
        // （B9/B10/B12 原地踏步的共同根因）。
        phase_frozen_ = false;
        if (!cfg_.grip_hold) {
            // 不重定相位种子：重定会把支撑目标钉在锚点处，浮动基座失去
            // 推进力 → 原地踏步（B10 实证）。保持名义时间相位，解冻后由
            // 软起动混合把目标从实测足端平滑拉回名义轨迹，消除参考跳变。
            for (int leg = 0; leg < kNumLegs; ++leg)
                blend_from_[leg] = hold_foot_[leg];
            blending_ = true;
            blend_t_ = 0.0;
        }
        // grip_hold 手爪替身窗：冻结期间 t_cycle 停走、hold_foot 钉在窗边界
        // 名义值，解冻拍名义轨迹与保持值连续（s5 端点速度 0）→ 无需混合，
        // 直接恢复名义。若此处重触发 1s 混合，会把飞行参考钉在窗边界附近
        // 缓慢爬升，摆动腿实际跟不上 → 误差治理器把 q_ref 拖住 → 失稳。
    }
    if (!phase_frozen_) {
        if (t_cycle_ + dt >= p.T_c) {
            ++cycles_done_;
            for (int leg = 0; leg < kNumLegs; ++leg)
                hand_done_[leg][0] = hand_done_[leg][1] = false;
            if (has_pending_) {          // 周期边界应用锁存任务
                applyTask(pending_task_, s);
                has_pending_ = false;
                if (task_ != TaskId::Walk) {
                    out.task_id = task_;
                    out.seg = Segment::DoubleSupport;
                    out.support[0] = out.support[1] = true;
                    out.phase_frozen = true;
                    for (int leg = 0; leg < kNumLegs; ++leg) {
                        out.foot_target[leg] = hold_foot_[leg];
                        out.foot_vel[leg] = {0, 0, 0};
                        out.grip_cmd[leg] = GripCmd::Hold;
                    }
                    last_ = out;
                    return out;
                }
            }
        }
        t_cycle_ = t_next;
    }
    out.phase = t_cycle_ / p.T_c;
    out.phase_frozen = phase_frozen_;
    out.cycle_time_s = t_cycle_;

    // ── ④ 段判定 + 足端目标 + 手爪指令 ──
    const double tA = t_cycle_;
    // B 相位偏移：由起动时 B 实测足端反解支撑相时刻（种子），标称半周期是其特例
    const double offB = phaseOffsetB();
    const double tB = std::fmod(t_cycle_ + offB, p.T_c);
    const double t_leg[kNumLegs] = {tA, tB};
    const bool flyA = tA >= p.T_fix, flyB = tB >= p.T_fix;
    out.support[0] = !flyA;
    out.support[1] = !flyB;
    out.seg = (!flyA && !flyB) ? Segment::DoubleSupport
              : flyB ? Segment::FixAFlyB : Segment::FixBFlyA;

    double w = 1.0;
    if (blending_) {
        if (!phase_frozen_) blend_t_ += dt;
        w = s5(blend_t_ / cfg_.startup_blend_s);
        if (blend_t_ >= cfg_.startup_blend_s) blending_ = false;
    }

    for (int leg = 0; leg < kNumLegs; ++leg) {
        Vec3 vel;
        Vec3 f = nominalFoot(leg, t_leg[leg], vel);
        if (phase_frozen_ && hold_captured_ && !blending_) {
            // 冻结期（含解冻等待）：目标钉在捕获的实测足端，零速度
            f = hold_foot_[leg];
            vel = {0, 0, 0};
        }
        if (blending_) {
            const Vec3& f0 = blend_from_[leg];
            f.x = f0.x + (f.x - f0.x) * w;
            f.y = f0.y + (f.y - f0.y) * w;
            f.z = f0.z + (f.z - f0.z) * w;
            vel.x *= w; vel.y *= w; vel.z *= w;
        }
        out.foot_target[leg] = f;
        out.foot_vel[leg] = vel;

        // 手爪窗（飞行相两端各 Thand/2，报告表 4）：
        //   支撑 [0,Tfix)             → Close（夹持）
        //   飞行前段 [Tfix,Tfix+half)  → Open（脱夹，s5 起步段足端低速）
        //   飞行中段（回摆）           → Hold（保持张开）
        //   飞行末段 [Tc−half,Tc)      → Close（重夹，s5 末段足端速度趋零）
        // 双支撑重叠 = Thand 由 A/B 半周期相位差自然形成（表 3），
        // 先夹后松由 gripGuardOk 守卫兜底。
        const double t = t_leg[leg];
        const double half = 0.5 * p.T_hand_s;
        if (phase_frozen_) {
            // 冻结期手爪跟随规划支撑标志（而非 Hold）：治理器冻结可能落在
            // 名义飞行窗内（实测足端仍贴轨、锚点未脱开），若冻结期发 Hold
            // 会把"张开"锁存整个冻结期，解冻 blend 带着开爪目标拉向轨道 →
            // 足端撞壁、锚点拖停基座（V2 B14 实证）。支撑标志由相位给出，
            // 冻结期相位不变 → 指令稳定；飞行窗内的冻结发 Close 让足端
            // 重新夹持贴轨，blend 期间有锚点兜底。
            // 注：Closing 中冻结改发 Open 会打断重夹并换向重来（B25
            // t=7.075/14.475），但实验表明保持 Close 反而把畸变位形固化
            // 进锚点（B26 base 1.095 < B25 1.129），换向重来给了足端
            // 更优的重夹时机——保留跟随支撑标志的简单规则。
            out.grip_cmd[leg] = out.support[leg] ? GripCmd::Close : GripCmd::Open;
        } else if (t < p.T_fix)
            out.grip_cmd[leg] = GripCmd::Close;
        else if (t < p.T_fix + half)
            out.grip_cmd[leg] = GripCmd::Open;
        else if (t < p.T_c - half)
            out.grip_cmd[leg] = GripCmd::Hold;
        else {
            // ── 重夹门控：实测足端收敛到名义重夹点才发 Close ──
            // 后端"夹在哪锚在哪"，若按名义相位在足端仍偏轨时重夹，畸变
            // 几何被固化（B19 锚点 y≈-200 vs 轨道 -160、双支撑期锚点拖退
            // 基座 → 周期推进 0.31m<2S）。未到位则发 Hold 等待收敛，不
            // 冻结相位（飞行末段 s5 速度趋零，目标几乎静止，继续跟踪即
            // 收敛）；另一腿先夹后松由 gripGuardOk 在下一拍兜底，必要时
            // 由守卫冻结。反馈缺失退化为名义时序（Sim 兜底）。
            const int b = leg * kJointsPerLeg;
            bool valid = true;
            for (int k = 0; k < 3; ++k)
                if (!s.fb_valid[b + k]) valid = false;
            bool ready = !valid;
            if (valid) {
                const double q[3] = {s.q[b], s.q[b + 1], s.q[b + 2]};
                const Vec3 fm = legForward(geom_, q);
                const Vec3 fn = nominalFoot(leg, t, vel);
                const double dx = fm.x - fn.x, dy = fm.y - fn.y, dz = fm.z - fn.z;
                const double pos_err = std::sqrt(dx * dx + dy * dy + dz * dz);
                double v2 = 0.0;
                for (int k = 0; k < 3; ++k) v2 += s.v[b + k] * s.v[b + k];
                // 门限：位置 20mm + 关节低速 |v|<1rad/s（s5 末段名义点
                // 几乎静止，跟踪滞后可达 ~30mm，门控推迟重夹到真正收敛）
                ready = pos_err < 20.0 && v2 < 1.0;
            }
            // 窗末兜底（t ≥ Tc−0.05）不再冻结等待：冻结会把目标钉在实测
            // 足端 → 门控永远不满足 → 相位死锁（B23/B24 实证）。直接放行
            // Close，锚点偏差由门控前段（0.65s 窗）已压到最小，残余畸变
            // 由下一周期重夹自愈；支撑腿安全由 gripGuardOk 兜底。
            out.grip_cmd[leg] = (ready || t >= p.T_c - 0.05)
                                    ? GripCmd::Close : GripCmd::Hold;
        }
    }

    // ── grip_hold 手爪替身：不发爪指令（恒 Hold）。夹/松由保持窗模拟，
    // 后端按 support 边沿切锚（见 MujocoBackend）。──
    if (cfg_.grip_hold) {
        out.grip_cmd[0] = out.grip_cmd[1] = GripCmd::Hold;
    }

    // ── 乐观模式防活锁：机构物理在途时不打断、不重排 ──
    // 欠预测（T<真实）时乐观相位提前到位→守卫冻结→冻结期/重夹指令
    // 反向重启在途动作→物理永远到不了位→循环重启死锁（1a 注入实证）。
    // 规则：物理 Closing/Opening 且尚未 verified 时——
    //   同向指令 → Hold（动作已在执行，重发会重置物理计时）；
    //   反向指令 → Hold（让机构做完当前动作；verified 后守卫自然
    //   解冻，需要反向时物理已静止、正常受理）。
    // 旧模式不走此分支（B25 换向重试/重发语义逐拍保持）。真卡死由
    // 后端 stale 看护（锚 cmd_start，不再被重启重置）判 Fault 安全停。
    if (cfg_.grip_optimistic && task_ == TaskId::Walk) {
        for (int leg = 0; leg < kNumLegs; ++leg) {
            const GripState& gp = s.grip[leg];
            const bool busy = (gp.phys_phase == GripPhase::Closing ||
                               gp.phys_phase == GripPhase::Opening) &&
                              !gp.verified;
            if (busy && out.grip_cmd[leg] != GripCmd::Hold)
                out.grip_cmd[leg] = GripCmd::Hold;
        }
    }

    last_ = out;
    return out;
}

} // namespace ws