// 单元/集成测试（无框架，断言即退出码）
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>

#include "ws/config.h"
#include "ws/dyn_solver.h"
#include "ws/gait_solver.h"
#include "ws/kinematics.h"
#include "ws/mit_ctl.h"
#include "../src/sim/sim_backend.h"

static int g_failed = 0;
#define CHECK(cond, ...) do { if (!(cond)) { \
    std::printf("FAIL %s:%d  ", __FILE__, __LINE__); \
    std::printf(__VA_ARGS__); std::printf("\n"); ++g_failed; } } while (0)

using namespace ws;

// ── IK/FK 闭环 ──
static void testKinematics() {
    LegGeometry gm;
    std::mt19937 rng(42);
    std::uniform_real_distribution<double> ux(-120.0, 120.0);
    std::uniform_real_distribution<double> uy(-260.0, -80.0);
    std::uniform_real_distribution<double> uz(420.0, 580.0);
    double worst = 0.0;
    int ok = 0;
    for (int n = 0; n < 5000; ++n) {
        Vec3 f{ux(rng), uy(rng), uz(rng)};
        double q[3];
        if (!legInverse(gm, f, q)) continue;
        const Vec3 back = legForward(gm, q);
        const double err = std::hypot(back.x - f.x, back.y - f.y, back.z - f.z);
        worst = std::max(worst, err);
        ++ok;
    }
    CHECK(ok > 4000, "IK 可达率过低 %d/5000", ok);
    CHECK(worst < 1e-9, "IK/FK 闭环残差 %.3e mm", worst);
    std::printf("[kinematics] %d 可达点，最大闭环残差 %.3e mm\n", ok, worst);
}

// ── URDF 共线几何（planar）IK/FK 往返 + 纵向过零 ──
static void testUrdfKinematics() {
    const LegGeometry gm = urdfGeometry();
    CHECK(gm.planar, "urdfGeometry 应为 planar");
    CHECK(std::abs(gm.L4 - 232.91) < 1e-9 && std::abs(gm.L1 - 130.0) < 1e-9 &&
          std::abs(gm.L2 - 257.0) < 1e-9, "URDF 共线几何 L1/L2/L4 不符");
    std::mt19937 rng(7);
    // s∈[−250,250]（含过零）、z∈[500,600]：尺蠖工作域包络
    std::uniform_real_distribution<double> us(-250.0, 250.0);
    std::uniform_real_distribution<double> uz(500.0, 600.0);
    double worst = 0.0;
    int ok = 0;
    for (int n = 0; n < 5000; ++n) {
        Vec3 f{0.0, -us(rng), uz(rng)};
        double q[3];
        if (!legInverse(gm, f, q)) continue;
        CHECK(q[0] == 0.0, "planar IK q1 应恒 0");
        const Vec3 back = legForward(gm, q);
        worst = std::max(worst, std::hypot(back.y - f.y, back.z - f.z));
        ++ok;
    }
    CHECK(ok > 4500, "planar IK 可达率过低 %d/5000", ok);
    CHECK(worst < 1e-9, "planar IK/FK 闭环残差 %.3e mm", worst);
    std::printf("[urdf-kin] %d 可达点，最大闭环残差 %.3e mm\n", ok, worst);
}

// ── planar 雅可比：纵向过零（s=0）不奇异 + 数值导数对照 ──
static void testPlanarJacobian() {
    const LegGeometry gm = urdfGeometry();
    // ① s=0（足端在髋正下方）：旧 3×3 det 含因子 s 会误判奇异；
    //    planar 2×2 det 与 s 无关，必须可解且 dq1≡0。
    double q0[3];
    CHECK(legInverse(gm, Vec3{0.0, 0.0, 560.0}, q0), "s=0 点不可达");
    double J[9], dq[3];
    legJacobian(gm, q0, J);
    CHECK(legJointVel(J, Vec3{0.0, -80.0, 0.0}, dq), "s=0 过零被误判奇异");
    CHECK(dq[0] == 0.0, "planar dq1 应恒 0");
    // ② J[7]（∂z/∂q2）与数值导数对照：历史公式 cos/sin 项混用曾使
    //    det 错号（−1197 vs +45478）→ v_ref 放大发散（run3 实证）。
    const double h = 1e-6;
    double worst = 0.0;
    for (double s = -175.0; s <= 175.0; s += 25.0) {
        double q[3];
        if (!legInverse(gm, Vec3{0.0, -s, 580.0}, q)) continue;
        legJacobian(gm, q, J);
        for (int col = 1; col <= 2; ++col) {
            double qp[3] = {q[0], q[1], q[2]};
            qp[col] += h;
            const Vec3 fp = legForward(gm, qp);
            qp[col] -= 2.0 * h;
            const Vec3 fm = legForward(gm, qp);
            const double dy = (fp.y - fm.y) / (2.0 * h);
            const double dz = (fp.z - fm.z) / (2.0 * h);
            worst = std::max(worst, std::abs(J[3 + col] - dy));
            worst = std::max(worst, std::abs(J[6 + col] - dz));
        }
        // ③ 速度映射闭环：J·dq 应还原足端速度
        const Vec3 v{0.0, -80.0, 5.0};
        CHECK(legJointVel(J, v, dq), "s=%.0f 速度映射奇异", s);
        const double ey = J[4] * dq[1] + J[5] * dq[2] - v.y;
        const double ez = J[7] * dq[1] + J[8] * dq[2] - v.z;
        CHECK(std::hypot(ey, ez) < 1e-9, "s=%.0f J·dq 残差 %.3e", s,
              std::hypot(ey, ez));
    }
    CHECK(worst < 1e-4, "planar 雅可比 vs 数值导数残差 %.3e mm/rad", worst);
    std::printf("[planar-jac] 过零可解，数值导数最大残差 %.3e mm/rad\n", worst);
}

// ── 尺蠖定相 + grip_hold 保持窗周期（URDF 路径运动学侧）──
// 初始位形取 s0={117.5,−22.5}（z=580）验证定相机制：tA0=0.71875s、
// offB=1.75s（相对偏移）。注意后端 start 实际摆 s0={±D1}={±70}
// （运行时 tA0=1.3125s）；offB=(sA−sB)/v 对两组初值同为 1.75s。
// 每周期 4 个 0.5s 全局保持窗 → 墙钟周期 = Tc+2·Thand = 9.75s；
// 窗内目标钉窗边界、恒 Hold。
static void testInchwormGripHold() {
    GaitConfig gc;
    gc.inchworm = true;
    gc.grip_hold = true;
    gc.profile = inchwormProfile();
    gc.y_rail = 0.0;
    gc.z_rail = 580.0;
    gc.lift = 5.0;
    const LegGeometry gm = urdfGeometry();
    const SpeedProfile& p = gc.profile;
    CHECK(std::abs(p.T_fix - 4.375) < 1e-9 && std::abs(p.T_c - 7.75) < 1e-9,
          "inchworm Tfix/Tc 不符");
    GaitSolver gs;
    gs.configure(gc, gm);
    State s;
    const double s0[2] = {117.5, -22.5};   // −y 投影（定相机制测试初值）
    for (int leg = 0; leg < kNumLegs; ++leg) {
        double q[3];
        CHECK(legInverse(gm, Vec3{0.0, -s0[leg], 580.0}, q),
              "尺蠖起点不可达 leg%d", leg);
        for (int j = 0; j < 4; ++j) {
            s.q[leg * kJointsPerLeg + j] = (j < 3) ? q[j] : 0.0;
            s.fb_valid[leg * kJointsPerLeg + j] = true;
        }
        s.grip[leg].phase = GripPhase::Closed;
        s.grip[leg].confirmed = true;
    }
    gs.pushTask({TaskId::Walk, 1});
    DynOut d;
    const double dt = 0.005;
    const double tA0 = (p.S_mm - s0[0]) / p.v_mm_s;
    const double offB_expect = (s0[0] - s0[1]) / p.v_mm_s;   // 1.75s
    bool phase_seeded = false, grip_hold_ok = true, window_pin_ok = true;
    bool offB_ok = true, lift_ok = true;
    double wall[4] = {0.0, 0.0, 0.0, 0.0};   // 完成 1..3 周期的墙钟
    Vec3 pin_target[2];
    bool pinning = false;
    const int n = static_cast<int>(35.0 / dt);
    for (int k = 0; k < n; ++k) {
        const GaitOut g = gs.step(s, d, dt);
        const double wall_t = (k + 1) * dt;
        if (gs.completedCycles() >= 1 && gs.completedCycles() <= 3 &&
            wall[gs.completedCycles()] == 0.0)
            wall[gs.completedCycles()] = wall_t;
        // 首拍：Idle→Walk 立即生效 + 定相 tA0 + 推进一拍
        if (k == 0) {
            phase_seeded = std::abs(g.cycle_time_s - (tA0 + dt)) < 1e-9;
        }
        if (g.grip_cmd[0] != GripCmd::Hold || g.grip_cmd[1] != GripCmd::Hold)
            grip_hold_ok = false;
        if (g.phase_frozen) {
            if (!pinning) {
                pinning = true;
                pin_target[0] = g.foot_target[0];
                pin_target[1] = g.foot_target[1];
            } else {
                for (int leg = 0; leg < kNumLegs; ++leg)
                    if (std::hypot(g.foot_target[leg].y - pin_target[leg].y,
                                   g.foot_target[leg].z - pin_target[leg].z)
                        > 1e-9)
                        window_pin_ok = false;
            }
        } else {
            pinning = false;
            // offB 反解：B 支撑相 f.y = −(S−v·tB) → tB=(S+f.y)/v
            if (!g.support[1] && g.foot_vel[1].y > 0.0) {
                // B 支撑（vel.y=+v）：tB=(S+f.y)/v，offB=fmod(tB−tA, Tc)
                const double tB = (p.S_mm + g.foot_target[1].y) / p.v_mm_s;
                double off = std::fmod(tB - g.cycle_time_s, p.T_c);
                if (off < 0.0) off += p.T_c;
                if (std::abs(off - offB_expect) > 1e-6) offB_ok = false;
            }
            // lift 朝机体（−z）：z ≤ z_rail，最低 z_rail−lift
            for (int leg = 0; leg < kNumLegs; ++leg)
                if (g.foot_target[leg].z > gc.z_rail + 1e-9 ||
                    g.foot_target[leg].z < gc.z_rail - gc.lift - 1e-9)
                    lift_ok = false;
        }
        if (gs.completedCycles() >= 3 && wall[3] > 0.0) break;
    }
    CHECK(phase_seeded, "尺蠖定相失败（tA0=%.5f）", tA0);
    CHECK(grip_hold_ok, "grip_hold 应恒 Hold");
    CHECK(window_pin_ok, "保持窗内目标未钉住");
    CHECK(offB_ok, "offB != %.5f（相对偏移）", offB_expect);
    CHECK(lift_ok, "lift 方向/幅值越界");
    CHECK(gs.completedCycles() >= 3, "尺蠖 3 周期未完成（%d）",
          gs.completedCycles());
    // 墙钟周期 = Tc+2·Thand=9.75s（4 个 0.5s 窗）；首周期含 blend 余量
    const double wc_expect = p.T_c + 2.0 * p.T_hand_s;
    for (int c = 2; c <= 3; ++c) {
        const double wc = wall[c] - wall[c - 1];
        CHECK(std::abs(wc - wc_expect) < 0.02,
              "周期%d 墙钟 %.4f != %.4f", c, wc, wc_expect);
    }
    std::printf("[inchworm] 定相 tA0=%.5f offB=%.2f 墙钟周期 %.3f/%.3f s\n",
                tA0, offB_expect, wall[2] - wall[1], wall[3] - wall[2]);
}

// ── V1 设计点 ──
static void testProfile() {
    const auto p1 = makeProfile(1);
    CHECK(std::abs(p1.T_fix - 4.0) < 1e-9, "V1 Tfix=%.6f", p1.T_fix);
    CHECK(std::abs(p1.T_fly - 2.6) < 1e-9, "V1 Tfly=%.6f", p1.T_fly);
    CHECK(std::abs(p1.T_c - 6.6) < 1e-9, "V1 Tc=%.6f", p1.T_c);
    CHECK(std::abs(p1.D - 0.606060606) < 1e-6, "V1 D=%.6f", p1.D);
    const auto p2 = makeProfile(2);
    CHECK(std::abs(p2.T_c - 3.933333333) < 1e-6, "V2 Tc=%.6f", p2.T_c);
}

// ── 飞行相全程 s5 回摆（报告 4.3 节 / 表 8 峰速）──
static void testSwingTrajectory() {
    GaitConfig gc;
    LegGeometry gm;
    // A 起点 +S（支撑相起点）、B 起点 −S（飞行相起点）→ offB = Tfix = 半周期
    double foot_x[2];
    const double peak_expect[3] = {82.6, 212.0, 220.3};   // 表 8（deg/s）
    for (int level = 1; level <= 3; ++level) {
        gc.profile = makeProfile(level);
        foot_x[0] = gc.profile.S_mm;
        foot_x[1] = -gc.profile.S_mm;
        if (level == 3) gc.v3_prerequisites_met = true;   // 测试放行 V3 设计点
        GaitSolver gs;
        gs.configure(gc, gm);
        gs.pushTask({TaskId::Walk, level});
        State s;
        for (int leg = 0; leg < kNumLegs; ++leg) {
            const Vec3 f{foot_x[leg], gc.y_rail, gc.z_rail};
            double q[3];
            CHECK(legInverse(gm, f, q), "V%d 起点不可达", level);
            for (int j = 0; j < 3; ++j) {
                s.q[leg * kJointsPerLeg + j] = q[j];
                s.fb_valid[leg * kJointsPerLeg + j] = true;
            }
            s.grip[leg].phase = GripPhase::Closed;
            s.grip[leg].confirmed = true;
        }
        s.fb_valid[3] = s.fb_valid[7] = true;   // Y2 也有效
        DynOut d;
        const double dt = 0.005;
        double peak_deg = 0.0;
        bool endpoint_ok = true, monotone_ok = true, grip_ok = true, overlap_ok = true;
        double prev_x = foot_x[0];
        bool prev_valid = false;
        // 跳过第一周期（含软起动与相位跨越），取完整稳态周期
        const int n = static_cast<int>(2.0 * gc.profile.T_c / dt) + 1;
        const SpeedProfile& p = gc.profile;
        for (int k = 0; k < n; ++k) {
            const GaitOut g = gs.step(s, d, dt);
            const double t = g.cycle_time_s;
            if (gs.completedCycles() < 1) { prev_valid = false; continue; }
            if (t >= p.T_fix) {   // A 腿飞行相
                const double u = (t - p.T_fix) / p.T_fly;
                // Y1 角速度峰速用 Jacobian 换算（表 8 口径）
                double q[3];
                if (legInverse(gm, g.foot_target[0], q)) {
                    double J[9], dq[3];
                    legJacobian(gm, q, J);
                    if (legJointVel(J, g.foot_vel[0], dq))
                        peak_deg = std::max(peak_deg, std::abs(dq[0]) / kDeg);
                }
                // 全程 s5：位置单调、端点 −S/+S、无驻留平台
                if (prev_valid && g.foot_target[0].x < prev_x - 1e-9)
                    monotone_ok = false;
                if (u < 1e-9 && std::abs(g.foot_target[0].x + p.S_mm) > 1e-6)
                    endpoint_ok = false;
                if (u > 0.999 && std::abs(g.foot_target[0].x - p.S_mm) > 0.1)
                    endpoint_ok = false;
                // 手爪窗（表 4）：前 Thand/2 Open，中段 Hold，末 Thand/2
                // 为收敛门控窗：允许 Hold 等实测足端收敛，最迟 Tc−0.05
                // 兜底放行 Close（重夹门控，防畸变锚点固化）
                const double half = 0.5 * p.T_hand_s;
                if (t < p.T_fix + half) {
                    if (g.grip_cmd[0] != GripCmd::Open) grip_ok = false;
                } else if (t < p.T_c - half) {
                    if (g.grip_cmd[0] != GripCmd::Hold) grip_ok = false;
                } else if (t >= p.T_c - 0.05) {
                    if (g.grip_cmd[0] != GripCmd::Close) grip_ok = false;
                } else {
                    if (g.grip_cmd[0] != GripCmd::Close &&
                        g.grip_cmd[0] != GripCmd::Hold) grip_ok = false;
                }
            } else {
                if (g.grip_cmd[0] != GripCmd::Close) grip_ok = false;
                // 双支撑重叠 = Thand（表 3：(2D−1)·Tc），本实现集中在
                // [Tfix−Thand, Tfix)（B 先夹稳后 A 才松，先夹后松）
                const bool both = g.support[0] && g.support[1];
                const bool in_overlap =
                    t > p.T_fix - p.T_hand_s + 1e-9 && t < p.T_fix;
                if (both != in_overlap) overlap_ok = false;
            }
            prev_x = g.foot_target[0].x;
            prev_valid = true;
        }
        CHECK(std::abs(peak_deg - peak_expect[level - 1]) < 1.0,
              "V%d Y1 峰速 %.1f deg/s，期望 %.1f", level, peak_deg,
              peak_expect[level - 1]);
        CHECK(endpoint_ok, "V%d 飞行相端点位置偏差", level);
        CHECK(monotone_ok, "V%d 回摆非单调（存在驻留窗？）", level);
        CHECK(grip_ok, "V%d 手爪窗时序不符", level);
        CHECK(overlap_ok, "V%d 双支撑重叠窗 != Thand", level);
        std::printf("[swing] V%d 峰速 %.1f deg/s（表 8：%.1f）\n",
                    level, peak_deg, peak_expect[level - 1]);
    }
}

// ── 全闭环仿真回归（V1/V2 三周期：零故障、零 hold、误差有界）──
static void testClosedLoopSim(int level) {
    AppConfig cfg;
    loadJointParams("params/legs_joint_params.json", cfg);
    cfg.gait.profile = makeProfile(level);
    GaitSolver gait;
    DynSolver dyn;
    MitCtl mit;
    gait.configure(cfg.gait, cfg.geom);
    dyn.configure(cfg);
    mit.configure(cfg);
    std::string err;
    CHECK(mit.start(err), "V%d 后端启动失败 %s", level, err.c_str());
    gait.pushTask({TaskId::Walk, level});
    const double dt = 1.0 / cfg.gait.control_hz;
    double t = 0.0, max_err = 0.0, max_v = 0.0;
    int hold_ticks = 0, sat_ticks = 0, fault_ticks = 0, nan_ticks = 0;
    DynOut prev{};
    bool stopping = false;
    double stop_t = 0.0;
    for (int k = 0; k < 20000; ++k) {
        const State s = mit.readState(t);
        const GaitOut g = gait.step(s, prev, dt);
        const DynOut d = dyn.step(g, s, dt);
        prev = d;
        const MitStatus ms = mit.apply(d, g, s, t, dt);
        if (ms.fault) ++fault_ticks;
        if (d.hold_request || g.phase_frozen) {
            if (g.task_id == TaskId::Walk && !stopping) ++hold_ticks;
        }
        for (int i = 0; i < kNumJoints; ++i) {
            if (!std::isfinite(s.q[i]) || !std::isfinite(d.tau_cmd[i])) ++nan_ticks;
            max_err = std::max(max_err, std::abs(dyn.qRef(i) - s.q[i]));
            max_v = std::max(max_v, std::abs(s.v[i]));
            if (dyn.saturated(i)) ++sat_ticks;
        }
        if (!stopping && gait.completedCycles() >= 3) {
            gait.pushTask({TaskId::Stop, level});
            stopping = true;
        }
        if (stopping) {
            stop_t += dt;
            if (stop_t > cfg.gait.startup_blend_s + 0.5) break;
        }
        t += dt;
    }
    mit.stop();
    CHECK(gait.completedCycles() >= 3, "V%d 完成周期 %d < 3", level,
          gait.completedCycles());
    CHECK(fault_ticks == 0, "V%d 故障 %d 拍", level, fault_ticks);
    CHECK(nan_ticks == 0, "V%d 非有限值 %d", level, nan_ticks);
    CHECK(hold_ticks == 0, "V%d Walk 中 hold/frozen %d 拍", level, hold_ticks);
    CHECK(max_err < 8.0 * kDeg, "V%d 最大跟踪误差 %.2f deg", level, max_err / kDeg);
    CHECK(max_v < 9.0, "V%d 最大速度 %.2f rad/s", level, max_v);
    // V1 零饱和；V2 允许 Y1 回摆峰速附近少量钳位（<1% 拍）
    const int sat_limit = (level == 1) ? 0 : 100;
    CHECK(sat_ticks <= sat_limit, "V%d 饱和 %d 拍（限 %d）", level, sat_ticks,
          sat_limit);
    std::printf("[closedloop] V%d 3 周期 max|e|=%.2f deg maxv=%.2f rad/s "
                "sat=%d hold=%d fault=%d\n", level, max_err / kDeg, max_v,
                sat_ticks, hold_ticks, fault_ticks);
}

// ── 阶段 1a 手爪三层时序（乐观模式）注入回归 ──
// 场景：标定准（T=0.39 vs 真实 0.39）、欠预测（T=0.30 vs 0.39）、
// 极端慢爪（scale=10 → stale Fault 必须触发且能自动恢复完成）。
static void testGripOptimistic(double T_pred, double scale, double delay,
                               bool expect_fault, const char* name,
                               bool mujoco = false) {
    AppConfig cfg;
    loadJointParams("params/legs_joint_params.json", cfg);
    cfg.gait.profile = makeProfile(2);
    if (mujoco) {
        cfg.use_mujoco = true;
        cfg.mj_model = "models/walker_z530.xml";
        cfg.gait.z_rail = 530.0;
    }
    cfg.gait.grip_optimistic = true;
    cfg.gait.grip_T_close_s = T_pred;
    cfg.gait.grip_T_open_s = T_pred;
    cfg.sim.grip_time_scale = scale;
    cfg.sim.grip_verify_delay_s = delay;
    GaitSolver gait;
    DynSolver dyn;
    MitCtl mit;
    gait.configure(cfg.gait, cfg.geom);
    dyn.configure(cfg);
    mit.configure(cfg);
    std::string err;
    CHECK(mit.start(err), "[1a/%s] 后端启动失败 %s", name, err.c_str());
    gait.pushTask({TaskId::Walk, 2});
    const double dt = 1.0 / cfg.gait.control_hz;
    double t = 0.0;
    int grip_fault_ticks = 0, nan_ticks = 0;
    DynOut prev{};
    bool stopping = false;
    double stop_t = 0.0;
    for (int k = 0; k < 40000; ++k) {
        const State s = mit.readState(t);
        const GaitOut g = gait.step(s, prev, dt);
        const DynOut d = dyn.step(g, s, dt);
        prev = d;
        mit.apply(d, g, s, t, dt);
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (s.grip[leg].phase == GripPhase::Fault) ++grip_fault_ticks;
        }
        for (int i = 0; i < kNumJoints; ++i)
            if (!std::isfinite(s.q[i]) || !std::isfinite(d.tau_cmd[i]))
                ++nan_ticks;
        if (!stopping && gait.completedCycles() >= 3) {
            gait.pushTask({TaskId::Stop, 2});
            stopping = true;
        }
        if (stopping) {
            stop_t += dt;
            if (stop_t > cfg.gait.startup_blend_s + 0.5) break;
        }
        t += dt;
    }
    mit.stop();
    CHECK(gait.completedCycles() >= 3, "[1a/%s] 完成周期 %d < 3", name,
          gait.completedCycles());
    CHECK(nan_ticks == 0, "[1a/%s] 非有限值 %d", name, nan_ticks);
    if (expect_fault)
        CHECK(grip_fault_ticks > 0, "[1a/%s] stale Fault 未触发", name);
    else
        CHECK(grip_fault_ticks == 0, "[1a/%s] 意外 Fault %d 拍", name,
              grip_fault_ticks);
    std::printf("[1a/%s] 3 周期 t=%.2fs gripFault=%d 拍\n", name, t,
                grip_fault_ticks);
}

int main() {
    testKinematics();
    testUrdfKinematics();
    testPlanarJacobian();
    testInchwormGripHold();
    testProfile();
    testSwingTrajectory();
    testClosedLoopSim(1);
    testClosedLoopSim(2);
    testGripOptimistic(0.39, 1.3, 0.0, false, "标定准+慢爪");
    testGripOptimistic(0.30, 1.3, 0.0, false, "欠预测");
    testGripOptimistic(0.39, 1.3, 0.2, false, "标定准+慢爪+证据延迟");
    // 极端慢爪用 MuJoCo 物理后端：理想对象仿真的限位预检门在解冻
    // 混合中会先触发安全停（实机语义正确，但不适合验证恢复路径）。
    testGripOptimistic(0.05, 10.0, 0.0, true, "极端慢爪stale恢复", true);
    if (g_failed == 0) std::printf("ALL PASS\n");
    else std::printf("%d FAILED\n", g_failed);
    return g_failed == 0 ? 0 : 1;
}