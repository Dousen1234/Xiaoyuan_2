// =============================================================================
//  calib_runner.cpp —— 标定采集模式实现（见 calib_runner.h 头注释）
//
//  工况脚本格式（json_lite 宽松语法：允许注释/尾逗号）：
//  {
//    "max_vel_deg_s": 30,            // 可选，全局速度上限（默认 30）
//    "gap_s": 0.5,                   // 可选，项间静止间隔（默认 0.5）
//    "items": [
//      { "type": "hold",     "joint": 0, "q_deg": 10.0, "duration_s": 3.0 },
//      { "type": "ramp",     "joint": 1, "q_deg": -20.0, "vel_deg_s": 3.0 },
//      { "type": "const_vel","joint": 0, "vel_deg_s": 15.0, "duration_s": 4.0 },
//      { "type": "grip",     "leg": 0,   "cmd": "close", "duration_s": 3.0 },
//      { "type": "settle",   "duration_s": 1.0 }
//    ]
//  }
//  joint = 全局索引 0..7（A: Y1=0 P1=1 P2=2 Y2=3；B: +4）。
//  hold/ramp：PD+经验前馈把关节带到目标角并保持；ramp 以 vel_deg_s 匀速逼近。
//  const_vel：目标角以恒速推进（摩擦扫描），越限位内缩界自动截断并结束该项。
//  grip：发手爪指令并采霍尔/相位（时间标定）。settle：零速保持。
// =============================================================================
#include "calib_runner.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fstream>
#include <vector>

#include "ws/mit_ctl.h"
#include "../drivers/json_lite.h"
#include "../real/real_backend.h"

namespace ws {

namespace {

constexpr double kMargin = 5.0 * kDeg;   // 标定限位内缩（比行走 3° 更保守）

enum class ItemType { Hold, Ramp, ConstVel, Grip, Settle };

struct CalibItem {
    ItemType type = ItemType::Settle;
    int joint = -1;             // Hold/Ramp/ConstVel
    int leg = -1;               // Grip
    double q_target = 0.0;      // rad
    double vel = 0.0;           // rad/s（带符号；ramp 取幅值）
    double duration = 0.0;      // s（hold/const_vel/grip/settle）
    GripCmd grip_cmd = GripCmd::Hold;
};

double jnum(const JsonValue& o, const char* k, double fb) {
    const JsonValue* v = o.find(k);
    return (v && v->isNumber()) ? v->number_value : fb;
}

bool parseScript(const std::string& path, double& max_vel, double& gap_s,
                 std::vector<CalibItem>& items, std::string& err) {
    JsonValue root = loadJsonFile(path);   // 失败抛异常，由调用方捕获
    if (!root.isObject()) { err = "脚本根必须是对象"; return false; }
    max_vel = jnum(root, "max_vel_deg_s", 30.0) * kDeg;
    gap_s = jnum(root, "gap_s", 0.5);
    if (max_vel <= 0 || max_vel > 400.0 * kDeg) { err = "max_vel_deg_s 非法"; return false; }
    const JsonValue* arr = root.find("items");
    if (!arr || !arr->isArray() || arr->array_value.empty()) {
        err = "缺少 items 数组"; return false;
    }
    for (const auto& jv : arr->array_value) {
        if (!jv.isObject()) { err = "item 必须是对象"; return false; }
        const JsonValue* tv = jv.find("type");
        if (!tv || !tv->isString()) { err = "item 缺少 type"; return false; }
        CalibItem it;
        const std::string& t = tv->string_value;
        if (t == "hold" || t == "ramp" || t == "const_vel") {
            it.type = (t == "hold") ? ItemType::Hold
                    : (t == "ramp") ? ItemType::Ramp : ItemType::ConstVel;
            it.joint = static_cast<int>(jnum(jv, "joint", -1));
            if (it.joint < 0 || it.joint >= kNumJoints) {
                err = "joint 必须为 0..7"; return false;
            }
            if (t == "const_vel") {
                it.vel = jnum(jv, "vel_deg_s", 0.0) * kDeg;
                it.duration = jnum(jv, "duration_s", 0.0);
                if (it.vel == 0.0 || it.duration <= 0.0) {
                    err = "const_vel 需要非零 vel_deg_s 与正 duration_s"; return false;
                }
                if (std::abs(it.vel) > max_vel) {
                    err = "vel_deg_s 超过 max_vel_deg_s"; return false;
                }
            } else {
                const JsonValue* qv = jv.find("q_deg");
                if (!qv || !qv->isNumber()) { err = t + " 需要 q_deg"; return false; }
                it.q_target = qv->number_value * kDeg;
                it.vel = jnum(jv, "vel_deg_s", 10.0) * kDeg;
                if (it.vel <= 0 || it.vel > max_vel) {
                    err = "vel_deg_s 非法或超上限"; return false;
                }
                it.duration = jnum(jv, "duration_s", t == "hold" ? 2.0 : 0.0);
            }
        } else if (t == "grip") {
            it.type = ItemType::Grip;
            it.leg = static_cast<int>(jnum(jv, "leg", -1));
            if (it.leg < 0 || it.leg >= kNumLegs) { err = "leg 必须为 0/1"; return false; }
            const JsonValue* cv = jv.find("cmd");
            if (!cv || !cv->isString()) { err = "grip 需要 cmd"; return false; }
            if (cv->string_value == "close") it.grip_cmd = GripCmd::Close;
            else if (cv->string_value == "open") it.grip_cmd = GripCmd::Open;
            else { err = "cmd 必须为 close/open"; return false; }
            it.duration = jnum(jv, "duration_s", 3.0);
            if (it.duration <= 0.0) { err = "grip duration_s 必须为正"; return false; }
        } else if (t == "settle") {
            it.type = ItemType::Settle;
            it.duration = jnum(jv, "duration_s", 1.0);
        } else {
            err = "未知 type: " + t; return false;
        }
        items.push_back(it);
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

int runCalibration(const AppConfig& cfg, const std::string& script_path,
                   const std::string& log_path, bool fast,
                   const std::atomic<bool>& stop) {
    double max_vel = 0, gap_s = 0;
    std::vector<CalibItem> items;
    std::string err;
    try {
        if (!parseScript(script_path, max_vel, gap_s, items, err)) {
            std::fprintf(stderr, "[calib] 脚本错误：%s\n", err.c_str());
            return 1;
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[calib] 脚本装载失败：%s\n", e.what());
        return 1;
    }

    MitCtl mit;
    mit.configure(cfg);
    if (!mit.start(err)) {
        std::fprintf(stderr, "[calib] 后端启动失败：%s\n", err.c_str());
        return 1;
    }
    RealBackend* rb = cfg.use_real
        ? dynamic_cast<RealBackend*>(mit.backend()) : nullptr;

    std::ofstream log(log_path);
    if (!log) {
        std::fprintf(stderr, "[calib] 无法打开日志 %s\n", log_path.c_str());
        mit.stop();
        return 1;
    }
    log << "t_s,item,item_type,active_joint,grip_cmd,gripA,gripB,"
           "hallA0,hallA1,hallA2,hallB0,hallB1,hallB2,fault";
    for (int i = 0; i < kNumJoints; ++i)
        log << ",q" << i << ",qr" << i << ",v" << i << ",mq" << i
            << ",cur" << i << ",taufb" << i << ",tm" << i
            << ",tc" << i << ",tb" << i << ",gate" << i;
    log << "\n";

    const double dt = 1.0 / cfg.gait.control_hz;
    const long period_ns = static_cast<long>(dt * 1e9);
    const bool wall_clock = cfg.use_real || !fast;

    // 参考与积分状态（绕过 DynSolver，控制律在此实现，安全门仍在 MitCtl）
    double q_ref[kNumJoints] = {};
    double integ[kNumJoints] = {};
    bool initialized = false;
    int latch_sign[kNumJoints] = {};

    // 项执行状态
    size_t item_idx = 0;
    double item_t = 0.0;            // 当前项到位后保持时间
    double item_total_t = 0.0;      // 当前项总时长（看门狗）
    double q_ref_start = 0.0;       // 项开始时参考角（看门狗预算）
    bool item_warned = false;
    bool item_active = false;       // 本项完成标志
    double gap_t = 0.0;
    bool in_gap = false;
    double cv_target[kNumJoints] = {};   // const_vel 推进目标

    double t_logic = 0.0;
    timespec next{};
    clock_gettime(CLOCK_MONOTONIC, &next);
    char line[4096];
    int flush_cd = 40;
    int rc = 0;

    std::printf("[calib] %zu 项，max_vel=%.1f°/s gap=%.2fs log=%s\n",
                items.size(), max_vel / kDeg, gap_s, log_path.c_str());

    while (!stop.load() && item_idx < items.size()) {
        const CalibItem& it = items[item_idx];
        const State s = mit.readState(t_logic);

        // 首个全反馈有效拍：参考置为实测（无扰起动）
        if (!initialized) {
            bool all = true;
            for (int i = 0; i < kNumJoints; ++i) if (!s.fb_valid[i]) all = false;
            if (all) {
                for (int i = 0; i < kNumJoints; ++i) {
                    q_ref[i] = s.q[i];
                    cv_target[i] = s.q[i];
                }
                initialized = true;
                if (!items.empty() && items[0].joint >= 0)
                    q_ref_start = q_ref[items[0].joint];
                std::printf("[calib] 反馈就绪，开始执行\n");
            }
        }

        // ── 项推进 ──
        int active_joint = -1;
        GripCmd grip[kNumLegs] = {GripCmd::Hold, GripCmd::Hold};
        if (initialized && !in_gap) {
            const JointConfig* jp = nullptr;
            double q_lo = 0, q_hi = 0;
            if (it.joint >= 0) {
                jp = &cfg.legs[it.joint / kJointsPerLeg]
                        .joints[it.joint % kJointsPerLeg];
                q_lo = jp->q_min + kMargin;
                q_hi = jp->q_max - kMargin;
            }
            switch (it.type) {
            case ItemType::Hold:
            case ItemType::Ramp: {
                // 两者同构：以 vel 匀速逼近目标，到位后保持 duration。
                // 区别仅在语义/默认值：hold 默认保持 2s，ramp 默认 0s
                // （ramp 用于双向逼近采数，逼近段本身就是数据）。
                active_joint = it.joint;
                const double tgt = std::clamp(it.q_target, q_lo, q_hi);
                if (!item_warned && std::abs(tgt - it.q_target) > 1e-9) {
                    std::printf("[calib] 项 %zu 目标越限，截到 %.2f°\n",
                                item_idx, tgt / kDeg);
                    item_warned = true;
                }
                const double step = it.vel * dt;
                double d = tgt - q_ref[it.joint];
                d = std::clamp(d, -step, step);
                q_ref[it.joint] += d;
                if (std::abs(tgt - q_ref[it.joint]) < 0.05 * kDeg) {
                    item_t += dt;                       // 到位后计时
                    if (item_t >= it.duration) item_active = true;
                }
                item_total_t += dt;                     // 看门狗：项总时长
                if (item_total_t > it.duration +
                        std::abs(it.q_target - q_ref_start) / it.vel + 2.0)
                    item_active = true;
                break;
            }
            case ItemType::ConstVel: {
                active_joint = it.joint;
                cv_target[it.joint] += it.vel * dt;
                if (cv_target[it.joint] < q_lo || cv_target[it.joint] > q_hi) {
                    cv_target[it.joint] = std::clamp(cv_target[it.joint], q_lo, q_hi);
                    item_active = true;   // 触界提前结束
                }
                q_ref[it.joint] = cv_target[it.joint];
                item_t += dt;
                item_total_t += dt;
                if (item_t >= it.duration || item_total_t > it.duration + 2.0)
                    item_active = true;
                break;
            }
            case ItemType::Grip:
                grip[it.leg] = it.grip_cmd;
                item_t += dt;
                if (item_t >= it.duration) item_active = true;
                break;
            case ItemType::Settle:
                item_t += dt;
                if (item_t >= it.duration) item_active = true;
                break;
            }
        }

        // ── 控制律：PD + 经验前馈（与 DynSolver 同口径，含 latch_sign）──
        DynOut dyn;
        if (initialized) {
            for (int i = 0; i < kNumJoints; ++i) {
                const JointConfig& j =
                    cfg.legs[i / kJointsPerLeg].joints[i % kJointsPerLeg];
                if (!s.fb_valid[i]) { dyn.tau_cmd[i] = 0.0; continue; }
                const double e = q_ref[i] - s.q[i];
                // const_vel 项的名义速度用脚本速度；其余参考静止 → 0
                double vref = 0.0;
                if (!in_gap && it.type == ItemType::ConstVel && i == it.joint)
                    vref = it.vel;
                else if (!in_gap && it.type == ItemType::Ramp && i == it.joint) {
                    const double d = it.q_target - q_ref[i];
                    vref = (std::abs(d) > 0.05 * kDeg)
                               ? ((d > 0) ? it.vel : -it.vel) : 0.0;
                }
                const double ev = vref - s.v[i];
                int& ls = latch_sign[i];
                if (vref >= j.ff_deadband) ls = 1;
                else if (vref <= -j.ff_deadband) ls = -1;
                else if (std::abs(e) > j.ff_realign_rad) ls = (e > 0) ? 1 : -1;
                const double ff = j.ff_A * std::cos(q_ref[i]) +
                                  j.ff_B * std::sin(q_ref[i]) + j.ff_C +
                                  j.ff_Fc * ls + j.ff_b * vref + j.ff_extra;
                const double tau_lim = j.R * j.tau_clamp_motor * j.safety_scale;
                if (std::abs(e) < j.e_gate) {   // 误差有界才积分（防失控）
                    integ[i] += j.ki * e * dt;
                    integ[i] = std::clamp(integ[i], -0.5 * tau_lim, 0.5 * tau_lim);
                }
                double tau = j.kp * e + j.kd * ev + integ[i] + ff;
                if (!std::isfinite(tau)) tau = 0.0;
                dyn.tau_cmd[i] = tau;
            }
        }

        GaitOut g;   // 仅 grip_cmd 被 MitCtl 使用
        g.grip_cmd[0] = grip[0];
        g.grip_cmd[1] = grip[1];
        const MitStatus ms = mit.apply(dyn, g, s, t_logic, dt);

        // ── 日志 ──
        uint8_t hall[2][3] = {};
        if (rb) { rb->latestHall(0, hall[0]); rb->latestHall(1, hall[1]); }
        const char* type_name = "?";
        switch (it.type) {
        case ItemType::Hold: type_name = "hold"; break;
        case ItemType::Ramp: type_name = "ramp"; break;
        case ItemType::ConstVel: type_name = "const_vel"; break;
        case ItemType::Grip: type_name = "grip"; break;
        case ItemType::Settle: type_name = "settle"; break;
        }
        int n = std::snprintf(line, sizeof line,
                              "%.4f,%zu,%s,%d,%d,%d,%d,%u,%u,%u,%u,%u,%u,%d",
                              t_logic, item_idx, type_name, active_joint,
                              static_cast<int>(it.grip_cmd),
                              static_cast<int>(s.grip[0].phase),
                              static_cast<int>(s.grip[1].phase),
                              hall[0][0], hall[0][1], hall[0][2],
                              hall[1][0], hall[1][1], hall[1][2],
                              ms.fault ? 1 : 0);
        for (int i = 0; i < kNumJoints && n < (int)sizeof line - 100; ++i) {
            n += std::snprintf(line + n, sizeof line - n,
                               ",%.6f,%.6f,%.6f,%.6f,%.4f,%.4f,%.4f,%.1f,%.1f,%u",
                               s.q[i], q_ref[i], s.v[i], s.motor_q[i],
                               s.current_a[i], s.tau_fb[i],
                               ms.tau_motor_sent[i], s.coil_temp[i],
                               s.board_temp[i], ms.gates[i]);
        }
        n += std::snprintf(line + n, sizeof line - n, "\n");
        log.write(line, n);
        if (--flush_cd <= 0) { log.flush(); flush_cd = 40; }

        if (ms.fault) {
            std::fprintf(stderr, "[calib] 故障停机：%s\n", ms.fault_reason.c_str());
            rc = 2;
            break;
        }

        // ── 项切换 ──
        if (item_active) {
            std::printf("[calib] 项 %zu (%s) 完成 t=%.2fs\n",
                        item_idx, type_name, t_logic);
            ++item_idx;
            item_t = 0.0;
            item_total_t = 0.0;
            item_warned = false;
            item_active = false;
            if (item_idx < items.size() && items[item_idx].joint >= 0)
                q_ref_start = q_ref[items[item_idx].joint];
            in_gap = true;
            gap_t = 0.0;
            // 项间静止：全部参考钉在当前值（const_vel 目标同步重置）
            for (int i = 0; i < kNumJoints; ++i) cv_target[i] = q_ref[i];
        } else if (in_gap) {
            gap_t += dt;
            if (gap_t >= gap_s) in_gap = false;
        }

        // ── 节拍 ──
        t_logic += dt;
        if (wall_clock) {
            next = addNs(next, period_ns);
            timespec now{};
            clock_gettime(CLOCK_MONOTONIC, &now);
            if (diffNs(next, now) < 0) next = now;   // 采集模式超时只重置不降级
            else clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, nullptr);
        }
    }

    log.flush();
    log.close();
    mit.stop();
    if (stop.load()) rc = 3;
    std::printf("[calib] 结束：完成 %zu/%zu 项 t=%.2fs rc=%d\n",
                item_idx, items.size(), t_logic, rc);
    return rc;
}

} // namespace ws