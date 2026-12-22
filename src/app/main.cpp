// =============================================================================
//  main.cpp —— 200Hz 九步流水线主循环（方案 v3.0 第 2.3 节）
//
//  ① MitCtl.readState（上一拍反馈→State）
//  ② GaitSolver.step（边界 drain 任务/相位/角色/足端/手爪）
//  ③④ 包含在 ② 内
//  ⑤⑥ DynSolver.step（IK→治理器→PID+ff→tau_cmd）
//  ⑦⑧ MitCtl.apply（安全门→换算钳位→PT 帧→后端 exchange）
//  ⑨ 日志 + overrun 统计（连续 3 次超时 → HOLD）
//
//  节拍：clock_nanosleep 绝对时刻（TIMER_ABSTIME），仿真后端用逻辑钟推进
//  （--fast 免墙钟等待，跑完即出结果）；真实后端墙钟 200Hz。
// =============================================================================
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fstream>
#include <string>

#include <sys/mman.h>
#include <sched.h>

#include "ws/config.h"
#include "ws/dyn_solver.h"
#include "ws/gait_solver.h"
#include "ws/mit_ctl.h"
#include "ws/rigid_model.h"
#include "calib_runner.h"
#ifdef WS_WITH_MUJOCO
#include "mujoco/mujoco_backend.h"
#ifdef WS_WITH_VIEWER
#include "mujoco/mj_viewer.h"
#endif
#endif

namespace {
std::atomic<bool> g_stop{false};
void onSignal(int) { g_stop.store(true); }

struct Options {
    std::string backend = "sim";
    std::string params = "params/legs_joint_params.json";
    int speed = 1;
    int cycles = 3;
    double duration = 0.0;
    std::string log = "logs/run.csv";
    bool rt = false;
    bool fast = false;          ///< 仿真免墙钟（逻辑钟全速跑）
    bool viewer = false;        ///< MuJoCo 交互窗口（仅 --backend mujoco）
    std::string mj_model = "models/walker_simple.xml";
    bool mj_model_set = false;  ///< urdf 模式默认切 walker_urdf.xml
    double z_rail = 520.0;      ///< 轨道高度 mm（须与 MJCF 生成时一致）
    bool z_rail_set = false;    ///< urdf 模式默认 580
    std::string calib;          ///< 标定脚本路径（--calib，绕过步态/动力学）
    // ── URDF 动力学（--dyn-model urdf）──
    std::string dyn_model = "empirical";   ///< empirical|urdf
    std::string urdf;           ///< URDF 路径（dyn-model=urdf 必需）
    // ── 手爪三层时序（阶段 1a）──
    bool grip_optimistic = false;
    double grip_T_close = 0.30, grip_T_open = 0.30;   ///< 乐观预测时长 s
    double grip_time_scale = 1.0;    ///< 仿真对象动作时长乘子（故障注入）
    double grip_verify_delay = 0.0;  ///< 仿真霍尔确认延迟 s（故障注入）
};

void usage() {
    std::printf(
        "用法: ws_walk [选项]\n"
        "  --backend sim|real|mujoco  后端（默认 sim）\n"
        "  --mj-model PATH      MuJoCo MJCF 模型（默认 models/walker_simple.xml）\n"
        "  --z-rail MM          轨道高度 mm（默认 520；须与 MJCF 生成时一致）\n"
        "  --viewer             MuJoCo 交互窗口（仅 mujoco 后端）\n"
        "  --params PATH        关节参数 json\n"
        "  --speed 1|2|3        速度档 V1/V2/V3（默认 1）\n"
        "  --cycles N           跑 N 个步态周期后收尾（默认 3；0=按 duration）\n"
        "  --duration T         运行 T 秒后收尾（与 cycles 二选一）\n"
        "  --log PATH           CSV 日志路径（默认 logs/run.csv）\n"
        "  --rt                 SCHED_FIFO+mlockall（需权限，仅 real）\n"
        "  --fast               仿真逻辑钟全速（不等墙钟）\n"
        "  --dyn-model M        动力学模型 empirical|urdf（默认 empirical）\n"
        "  --urdf PATH          URDF 路径（--dyn-model urdf 必需；联动尺蠖\n"
        "                       步态+grip_hold+平面几何，仅 mujoco 后端）\n"
        "  --calib SCRIPT       标定采集模式：按 JSON 工况脚本逐项执行\n"
        "                       （单关节 PD+前馈 / 手爪指令），采数落 --log\n"
        "  --grip-optimistic    手爪三层时序：乐观切换+物理确认守卫+EMA\n"
        "  --grip-T-close S     闭合预测时长 s（默认 0.30，1b 标定 μ+2σ）\n"
        "  --grip-T-open S      张开预测时长 s（默认 0.30）\n"
        "  --grip-time-scale F  仿真手爪真实时长乘子（故障注入，默认 1）\n"
        "  --grip-verify-delay S 仿真霍尔确认延迟 s（故障注入，默认 0）\n");
}

bool parseArgs(int argc, char** argv, Options& o) {
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&](const char* name) -> const char* {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "%s 缺少参数\n", name);
                return nullptr;
            }
            return argv[++i];
        };
        if (a == "--backend") { auto v = next("--backend"); if (!v) return false; o.backend = v; }
        else if (a == "--params") { auto v = next("--params"); if (!v) return false; o.params = v; }
        else if (a == "--speed") { auto v = next("--speed"); if (!v) return false; o.speed = std::atoi(v); }
        else if (a == "--cycles") { auto v = next("--cycles"); if (!v) return false; o.cycles = std::atoi(v); }
        else if (a == "--duration") { auto v = next("--duration"); if (!v) return false; o.duration = std::atof(v); }
        else if (a == "--log") { auto v = next("--log"); if (!v) return false; o.log = v; }
        else if (a == "--rt") o.rt = true;
        else if (a == "--fast") o.fast = true;
        else if (a == "--viewer") o.viewer = true;
        else if (a == "--mj-model") { auto v = next("--mj-model"); if (!v) return false; o.mj_model = v; o.mj_model_set = true; }
        else if (a == "--z-rail") { auto v = next("--z-rail"); if (!v) return false; o.z_rail = std::atof(v); o.z_rail_set = true; }
        else if (a == "--calib") { auto v = next("--calib"); if (!v) return false; o.calib = v; }
        else if (a == "--dyn-model") { auto v = next("--dyn-model"); if (!v) return false; o.dyn_model = v; }
        else if (a == "--urdf") { auto v = next("--urdf"); if (!v) return false; o.urdf = v; }
        else if (a == "--grip-optimistic") o.grip_optimistic = true;
        else if (a == "--grip-T-close") { auto v = next("--grip-T-close"); if (!v) return false; o.grip_T_close = std::atof(v); }
        else if (a == "--grip-T-open") { auto v = next("--grip-T-open"); if (!v) return false; o.grip_T_open = std::atof(v); }
        else if (a == "--grip-time-scale") { auto v = next("--grip-time-scale"); if (!v) return false; o.grip_time_scale = std::atof(v); }
        else if (a == "--grip-verify-delay") { auto v = next("--grip-verify-delay"); if (!v) return false; o.grip_verify_delay = std::atof(v); }
        else if (a == "--help" || a == "-h") { usage(); return false; }
        else { std::fprintf(stderr, "未知参数 %s\n", a.c_str()); usage(); return false; }
    }
    if (o.backend != "sim" && o.backend != "real" && o.backend != "mujoco") {
        std::fprintf(stderr, "backend 必须是 sim、real 或 mujoco\n");
        return false;
    }
    if (o.viewer && o.backend != "mujoco") {
        std::fprintf(stderr, "--viewer 仅支持 mujoco 后端\n");
        return false;
    }
    if (!o.calib.empty() && o.viewer) {
        std::fprintf(stderr, "--calib 与 --viewer 互斥\n");
        return false;
    }
    if (o.dyn_model != "empirical" && o.dyn_model != "urdf") {
        std::fprintf(stderr, "--dyn-model 必须是 empirical 或 urdf\n");
        return false;
    }
    if (o.dyn_model == "urdf") {
        if (o.urdf.empty()) {
            std::fprintf(stderr, "--dyn-model urdf 需要 --urdf PATH\n");
            return false;
        }
        if (o.backend != "mujoco") {
            std::fprintf(stderr, "--dyn-model urdf 目前仅支持 mujoco 后端\n");
            return false;
        }
        if (!o.calib.empty()) {
            std::fprintf(stderr, "--dyn-model urdf 与 --calib 互斥\n");
            return false;
        }
    }
    return true;
}

timespec addNs(timespec t, long ns) {
    t.tv_nsec += ns;
    while (t.tv_nsec >= 1000000000L) { t.tv_nsec -= 1000000000L; ++t.tv_sec; }
    return t;
}
long diffNs(const timespec& a, const timespec& b) {
    return (a.tv_sec - b.tv_sec) * 1000000000L + (a.tv_nsec - b.tv_nsec);
}
} // namespace

int main(int argc, char** argv) {
    Options opt;
    if (!parseArgs(argc, argv, opt)) return 1;

    ws::AppConfig cfg;
    try {
        ws::loadJointParams(opt.params, cfg);
        cfg.gait.profile = ws::makeProfile(opt.speed);
        cfg.gait.z_rail = opt.z_rail;
        if (opt.dyn_model == "urdf") {
            cfg.dyn_urdf = true;
            cfg.urdf_path = opt.urdf;
            ws::applyUrdfMode(cfg);   // geom/inchworm/grip_hold/e_gate/J_joint
            if (!opt.z_rail_set) cfg.gait.z_rail = 580.0;
            if (!opt.mj_model_set) opt.mj_model = "models/walker_urdf.xml";
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "参数装载失败：%s\n", e.what());
        return 1;
    }
    // ── 标定采集模式：独立执行路径，不进步行流水线 ──
    if (!opt.calib.empty()) {
        cfg.use_real = (opt.backend == "real");
        cfg.use_mujoco = (opt.backend == "mujoco");
        cfg.mj_model = opt.mj_model;
        if (opt.rt && cfg.use_real) {
            if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0)
                std::perror("mlockall（继续，无实时内存锁定）");
            sched_param sp{};
            sp.sched_priority = 80;
            if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0)
                std::perror("SCHED_FIFO（继续，普通调度）");
        }
        std::signal(SIGINT, onSignal);
        std::signal(SIGTERM, onSignal);
        return ws::runCalibration(cfg, opt.calib, opt.log, opt.fast, g_stop);
    }

    cfg.use_real = (opt.backend == "real");
    cfg.use_mujoco = (opt.backend == "mujoco");
    cfg.mj_model = opt.mj_model;
    cfg.gait.grip_optimistic = opt.grip_optimistic;
    cfg.gait.grip_T_close_s = opt.grip_T_close;
    cfg.gait.grip_T_open_s = opt.grip_T_open;
    cfg.sim.grip_time_scale = opt.grip_time_scale;
    cfg.sim.grip_verify_delay_s = opt.grip_verify_delay;
    cfg.cycles = opt.cycles;
    cfg.duration_s = opt.duration;
    cfg.log_csv = opt.log;

    if (opt.rt && cfg.use_real) {
        if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0)
            std::perror("mlockall（继续，无实时内存锁定）");
        sched_param sp{};
        sp.sched_priority = 80;
        if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0)
            std::perror("SCHED_FIFO（继续，普通调度）");
    }

    ws::RigidBodyModel rigid;
    if (cfg.dyn_urdf) {
        // Pinocchio 用控制约定 URDF（gen_mjcf_urdf.py 生成，与 MJCF 逐轴
        // 一致）：字面 URDF 的 B 腿 P 轴 (0,+1,0) 是镜像，直传 q_ctrl 会
        // 在镜像位形算重力（B_P1 −0.4227 vs qfrc_bias −0.4884）。
        // 约定：MJCF 同目录同名 .ctrl.urdf；缺失则报错（先运行
        // tools/gen_mjcf_urdf.py）。
        std::string ctrl_urdf = opt.mj_model;
        const auto dot = ctrl_urdf.rfind('.');
        if (dot != std::string::npos) ctrl_urdf.erase(dot);
        ctrl_urdf += ".ctrl.urdf";
        std::string rerr;
        if (!rigid.load(ctrl_urdf, rerr)) {
            std::fprintf(stderr, "URDF 动力学装载失败（%s）：%s\n"
                         "请先运行 python3 tools/gen_mjcf_urdf.py 生成模型\n",
                         ctrl_urdf.c_str(), rerr.c_str());
            return 1;
        }
    }

    ws::GaitSolver gait;
    ws::DynSolver dyn;
    ws::MitCtl mit;
    gait.configure(cfg.gait, cfg.geom);
    dyn.setRigidModel(&rigid);
    try {
        dyn.configure(cfg);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "动力学配置失败：%s\n", e.what());
        return 1;
    }
    mit.configure(cfg);

#if defined(WS_WITH_MUJOCO) && defined(WS_WITH_VIEWER)
    MjViewer viewer;
#endif

    std::string err;
    if (!mit.start(err)) {
        std::fprintf(stderr, "后端启动失败：%s\n", err.c_str());
        return 1;
    }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

#if defined(WS_WITH_MUJOCO) && defined(WS_WITH_VIEWER)
    if (opt.viewer && cfg.use_mujoco) {
        auto* mb = dynamic_cast<ws::MujocoBackend*>(mit.backend());
        if (!mb || !viewer.open(mb->model(), mb->data(), err)) {
            std::fprintf(stderr, "viewer 启动失败：%s\n", err.c_str());
            mit.stop();
            return 1;
        }
    }
#endif

    // 日志（缓冲写，不在实时路径上做格式化 I/O —— 攒行批量 flush）
    std::ofstream log(opt.log);
    if (!log) {
        std::fprintf(stderr, "无法打开日志 %s\n", opt.log.c_str());
        mit.stop();
        return 1;
    }
    log << "t_s,phase,seg,task,frozen,hold_req,fault,overrun";
    for (int i = 0; i < ws::kNumJoints; ++i)
        log << ",q" << i << ",qr" << i << ",v" << i << ",tau" << i << ",tm" << i
            << ",gate" << i << ",sat" << i;
    log << ",gripA,gripB";
    if (cfg.gait.grip_optimistic)
        log << ",vfrA,vfrB,measA,measB,emaC,emaO";
    ws::MujocoBackend* mjb = nullptr;
#if defined(WS_WITH_MUJOCO)
    if (cfg.use_mujoco) {
        mjb = dynamic_cast<ws::MujocoBackend*>(mit.backend());
        log << ",base_x,base_v";   // 方案 B：机身沿导轨真值
    }
#endif
    log << "\n";

    const double dt = 1.0 / cfg.gait.control_hz;
    const long period_ns = static_cast<long>(dt * 1e9);
    const bool wall_clock = cfg.use_real || !opt.fast;

    // 起动任务：Walk（软起动在 GaitSolver 内做）
    gait.pushTask({ws::TaskId::Walk, opt.speed});

    timespec next{};
    clock_gettime(CLOCK_MONOTONIC, &next);
    double t_logic = 0.0;
    ws::DynOut prev_dyn{};
    int overruns = 0, overrun_streak = 0, total_overruns = 0;
    int viewer_tick = 0;
    int log_flush_countdown = 40;   // 每 0.2s flush 一次
    bool stopping = false;
    double stop_blend_t = 0.0;
    char line[4096];

    std::printf("[ws_walk] backend=%s speed=V%d Tc=%.3fs cycles=%d log=%s\n",
                opt.backend.c_str(), opt.speed, cfg.gait.profile.T_c,
                opt.cycles, opt.log.c_str());

    while (!g_stop.load()) {
        // ── ① 状态 ──
        const ws::State s = mit.readState(t_logic);
        // ── ②③④ 步态 ──
        const ws::GaitOut g = gait.step(s, prev_dyn, dt);
#if defined(WS_WITH_MUJOCO)
        // grip_hold 替身：爪指令恒 Hold，锚定切换由支撑边沿驱动
        if (mjb && cfg.gait.grip_hold) mjb->setSupport(g.support);
#endif
        // ── ⑤⑥ 动力学 ──
        const ws::DynOut d = dyn.step(g, s, dt);
        prev_dyn = d;
        // ── ⑦⑧ 控制律 + 发送 ──
        const ws::MitStatus ms = mit.apply(d, g, s, t_logic, dt);

        // ── ⑨ 日志 ──
        int n = std::snprintf(line, sizeof line, "%.4f,%.4f,%d,%d,%d,%d,%d,%d",
                              t_logic, g.phase, static_cast<int>(g.seg),
                              static_cast<int>(g.task_id), g.phase_frozen ? 1 : 0,
                              d.hold_request ? 1 : 0, ms.fault ? 1 : 0, total_overruns);
        for (int i = 0; i < ws::kNumJoints && n < (int)sizeof line - 80; ++i) {
            n += std::snprintf(line + n, sizeof line - n,
                               ",%.6f,%.6f,%.6f,%.4f,%.4f,%u,%d",
                               s.q[i], dyn.qRef(i), s.v[i], d.tau_cmd[i],
                               ms.tau_motor_sent[i], ms.gates[i],
                               dyn.saturated(i) ? 1 : 0);
        }
        n += std::snprintf(line + n, sizeof line - n, ",%d,%d",
                           static_cast<int>(s.grip[0].phase),
                           static_cast<int>(s.grip[1].phase));
        if (cfg.gait.grip_optimistic)
            n += std::snprintf(line + n, sizeof line - n, ",%d,%d,%.4f,%.4f,%.4f,%.4f",
                               s.grip[0].verified ? 1 : 0,
                               s.grip[1].verified ? 1 : 0,
                               s.grip[0].measured_action_s,
                               s.grip[1].measured_action_s,
                               gait.gripEmaClose(), gait.gripEmaOpen());
        if (mjb)
            n += std::snprintf(line + n, sizeof line - n, ",%.6f,%.6f",
                               mjb->baseX(), mjb->baseV());
        n += std::snprintf(line + n, sizeof line - n, "\n");
        log.write(line, n);
        if (--log_flush_countdown <= 0) { log.flush(); log_flush_countdown = 40; }

        // ── 终止条件 ──
        if (ms.fault) {
            std::fprintf(stderr, "[ws_walk] 故障停机：%s\n", ms.fault_reason.c_str());
            break;
        }
        if (!stopping) {
            // cycles 模式兜底：死锁/hold 锁存时周期永不推进，防止日志无限膨胀
            if (opt.cycles > 0 && opt.duration <= 0 &&
                t_logic > cfg.gait.profile.T_c * (opt.cycles + 2) + 10.0) {
                std::fprintf(stderr, "[ws_walk] cycles 兜底超时：t=%.1fs 仅完成 %d 周期\n",
                             t_logic, gait.completedCycles());
                break;
            }
            if (opt.cycles > 0 && gait.completedCycles() >= opt.cycles) {
                gait.pushTask({ws::TaskId::Stop, opt.speed});
                stopping = true;
            } else if (opt.duration > 0 && t_logic >= opt.duration) {
                gait.pushTask({ws::TaskId::Stop, opt.speed});
                stopping = true;
            }
        } else {
            stop_blend_t += dt;
            if (stop_blend_t > cfg.gait.startup_blend_s + 0.5) break;
        }

#if defined(WS_WITH_MUJOCO) && defined(WS_WITH_VIEWER)
        // viewer 仅观测：约 30Hz 抽帧渲染，避免每拍渲染挤占 5ms 控制预算
        if (viewer.active()) {
            if (++viewer_tick >= 7) {
                viewer_tick = 0;
                viewer.render();
            }
            if (viewer.shouldClose()) g_stop.store(true);
        }
#endif

        // ── 节拍 ──
        t_logic += dt;
        if (wall_clock) {
            next = addNs(next, period_ns);
            timespec now{};
            clock_gettime(CLOCK_MONOTONIC, &now);
            const long lag = diffNs(next, now);
            if (lag < 0) {
                ++total_overruns;
                ++overrun_streak;
                if (overrun_streak >= 3) {
                    // 连续 3 拍超时 → 降级 HOLD（冻结相位）
                    gait.pushTask({ws::TaskId::Freeze, opt.speed});
                    overrun_streak = 0;
                    std::fprintf(stderr, "[ws_walk] 连续超时，降级 Freeze\n");
                }
                next = now;   // 重置基准，避免追拍风暴
            } else {
                overrun_streak = 0;
                clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, nullptr);
            }
        }
    }

    // 平滑收尾：零力矩 → 抱闸（后端 stop 内做）
    log.flush();
    log.close();
    mit.stop();
    std::printf("[ws_walk] 完成：t=%.2fs cycles=%d overruns=%d\n",
                t_logic, gait.completedCycles(), total_overruns);
    (void)overruns;
    return 0;
}