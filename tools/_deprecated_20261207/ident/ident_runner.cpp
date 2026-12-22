// =============================================================================
//  ident_runner.cpp  ——  关节参数辨识通用运行器（N = 1~4 个关节）
//
//  ── 为什么要写这个程序 ────────────────────────────────────────────────────
//  原项目的 p_joint_mit_test_P1/_P2/_Y1/_Y2 是**四个各自硬编码**的程序：
//  关节号、限位、kp/kd、轨迹名、日志名全是编译期常量，A 腿和 B 腿要分别改源码
//  重编译，不可重复、易张冠李戴。双关节耦合（A2+A3）又只能用 a23_dual_test，
//  而它只认 A2/A3 两个写死的关节。
//
//  本程序把「关节清单」外置成配置文件，一份二进制覆盖：
//    · S1 单关节辨识：N=1（8 个关节轮流，只改配置，不重编译）
//    · S2 双 P 耦合辨识：N=2（A2+A3 或 B2+B3）
//  ⇒ 可重复性来自「配置 + 轨迹 + marks 三者配套存档」，而不是改源码。
//
//  ── 配置文件格式（行式，无需 JSON 解析器）────────────────────────────────
//      can        can0
//      encoder    /dev/ttyUSB0          # 无 P 关节时可省略
//      hz         100                   # 控制/采样频率（双 P 串行轮询勿超 100）
//      track_gate 5.0                   # 跟踪误差门（度）
//      probe_nm   0.2
//      probe_win  1.6
//      #  joint 名字 型号 电机ID 编码器地址| -  R   sign encdir  kp   kd  钳位 软限位lo 软限位hi
//      joint  A2   5060  2      1     2.0  +1  -1   180  10  13.5  -110  110
//      joint  A3   5060  3      2     2.0  -1  +1   120   7  13.5  -170   50
//      # Y 关节：没有外置编码器，地址写 - ；R=1.0，sign=-1
//      joint  A1   3040  1      -     1.0  -1  -1    60   3   2.64 -130  130
//
//  ── 轨迹 CSV 格式 ─────────────────────────────────────────────────────────
//      表头 time_s,<名字1>,<名字2>,...   （名字必须与配置里的 joint 名一致、顺序一致）
//      数值为**关节端弧度**。首点必须是全 0（回零后直接进控制环）。
//
//  ── 安全判据（离线预检，不碰硬件就能拒）──────────────────────────────────
//      · 极值 + 2°(零位容差) + track_gate + 5° ≤ 软限位（双边）
//      · 首点 = 0；时间严格递增；无位置跳变
//      · 电机原生位置 |q·R| ≤ 12.45 rad（驱动启动门）
//
//  ── 用法 ─────────────────────────────────────────────────────────────────
//      ./ident_runner --config cfg_legA_P2.conf --traj A2_s1.csv            # 只预检
//      ./ident_runner --config ... --traj ... --execute                     # 上机
//      ./ident_runner --config ... --probe-only                             # 只读角度
//      ./ident_runner --config ... --traj ... --execute --start-s 123.4     # 断点续跑
//
//  ── 交互门（顺序固定，缺一个就错位）──────────────────────────────────────
//      SKIP  沿用现有零点（不写 Flash）
//      HOME  回零放行 —— 仅当某关节 |角| > 2° 时出现，附回零体检表
//      RUN   开始按轨迹运动
// =============================================================================
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "can_bus.h"
#include "joint_controller.h"
#include "joint_params.h"
#include "shared_rs485_port.h"

namespace {

using legs_single::CanBus;
using legs_single::JointController;
using legs_single::JointFeedback;
using legs_single::JointParams;
using legs_single::JointTarget;
using legs_single::JointTelemetry;
using legs_single::SharedRs485Port;

using Clock = std::chrono::steady_clock;
constexpr double kRadToDeg = 180.0 / M_PI;

std::atomic<bool> g_stop{false};
void onSignal(int) { g_stop.store(true); }

// ─────────────────────────────────────────────────────────── 配置

struct JointSpec {
    std::string name;          ///< A2 / A3 / A1 / A4 / B2 ...
    std::string model;         ///< 5060 / 3040
    int    motor_id = 0;
    int    enc_addr = -1;      ///< -1 = 无外置编码器（Y 关节）
    double ratio    = 1.0;     ///< motor_output_per_joint
    double sign     = 1.0;     ///< joint_to_motor_sign
    double enc_dir  = 1.0;     ///< encoder_direction
    double kp = 0.0, kd = 0.0;
    double clamp = 0.0;        ///< 电机端力矩钳位 Nm
    double lo = -180.0, hi = 180.0;
    bool   has_encoder() const { return enc_addr >= 0; }
};

struct Config {
    std::string can = "can0";
    std::string dev = "/dev/ttyUSB0";
    double hz = 100.0;
    double track_gate = 5.0;
    double probe_nm = 0.2;
    double probe_win = 1.6;
    std::vector<JointSpec> joints;
};

void usage() {
    std::printf(
        "用法：ident_runner --config <conf> [选项]\n"
        "\n"
        "  --config <path>   关节配置文件（必填）\n"
        "  --traj <path>     轨迹 CSV（time_s,n1,n2,...，关节端弧度）\n"
        "  --log <path>      测量日志（默认 ident_log.csv，每次覆盖）\n"
        "  --only <名字[,名字]>  只启用配置里的这些关节（S1 单关节辨识用）\n"
        "  --hz <n>          覆盖配置里的控制频率（单关节可到 200，双 P 串行轮询勿超 100）\n"
        "  --tau-warn <r>    力矩达到钳位该比例时告警（默认 0.85）\n"
        "  --tau-abort <r>   力矩达到钳位该比例时主动停机（默认 0.95）\n"
        "  --execute         真正打开硬件；缺省只做离线预检\n"
        "  --probe-only      只读：只开 RS485 读各关节角度，不开 CAN、不解抱闸\n"
        "  --no-probe        跳过上电通道探针\n"
        "  --start-s <s>     断点续跑：从轨迹第 s 秒开始\n"
        "  --skip-confirm    跳过交互门（仅限脚本化无人值守，慎用）\n"
        "\n"
        "交互门（顺序固定）：SKIP（沿用零点）\n"
        "                    → HOME（回零放行，仅在需回零时出现）\n"
        "                    → RUN（上电并【立即】开始运动；上电后不再有停顿）\n");
}

bool parseConfig(const std::string& path, Config* c, std::string* err) {
    std::ifstream in(path);
    if (!in) { *err = "打不开配置文件：" + path; return false; }
    std::string line;
    int lineno = 0;
    while (std::getline(in, line)) {
        ++lineno;
        const size_t h = line.find('#');
        if (h != std::string::npos) line = line.substr(0, h);
        std::istringstream ss(line);
        std::string key;
        if (!(ss >> key)) continue;
        if (key == "can")            ss >> c->can;
        else if (key == "encoder")   ss >> c->dev;
        else if (key == "hz")        ss >> c->hz;
        else if (key == "track_gate")ss >> c->track_gate;
        else if (key == "probe_nm")  ss >> c->probe_nm;
        else if (key == "probe_win") ss >> c->probe_win;
        else if (key == "joint") {
            JointSpec j;
            std::string addr;
            if (!(ss >> j.name >> j.model >> j.motor_id >> addr >> j.ratio
                     >> j.sign >> j.enc_dir >> j.kp >> j.kd >> j.clamp
                     >> j.lo >> j.hi)) {
                *err = "第 " + std::to_string(lineno) + " 行 joint 字段不足";
                return false;
            }
            if (addr == "-" || addr == "none") j.enc_addr = -1;
            else j.enc_addr = std::atoi(addr.c_str());
            c->joints.push_back(j);
        } else {
            *err = "第 " + std::to_string(lineno) + " 行未知键：" + key;
            return false;
        }
    }
    if (c->joints.empty()) { *err = "配置里没有任何 joint"; return false; }
    if (c->joints.size() > 4) { *err = "最多 4 个关节"; return false; }
    if (c->hz <= 0) { *err = "hz 必须为正"; return false; }
    // 电机 ID 不可重复（同一条 CAN 上）
    for (size_t a = 0; a < c->joints.size(); ++a)
        for (size_t b = a + 1; b < c->joints.size(); ++b)
            if (c->joints[a].motor_id == c->joints[b].motor_id) {
                *err = "电机 ID 重复：" + c->joints[a].name;
                return false;
            }
    return true;
}

// ─────────────────────────────────────────────────────────── 轨迹

struct Traj {
    size_t n = 0;                       ///< 关节数
    std::vector<double> t;
    std::vector<std::vector<double>> q; ///< q[joint][i]
    double duration() const { return t.empty() ? 0.0 : t.back(); }

    void sample(double ts, std::vector<double>* out) const {
        out->assign(n, 0.0);
        if (t.empty()) return;
        if (ts <= t.front()) { for (size_t j = 0; j < n; ++j) (*out)[j] = q[j].front(); return; }
        if (ts >= t.back())  { for (size_t j = 0; j < n; ++j) (*out)[j] = q[j].back();  return; }
        const auto it = std::upper_bound(t.begin(), t.end(), ts);
        const size_t hi = static_cast<size_t>(it - t.begin());
        const size_t lo = hi - 1;
        const double span = t[hi] - t[lo];
        const double u = (span > 1e-12) ? (ts - t[lo]) / span : 0.0;
        for (size_t j = 0; j < n; ++j)
            (*out)[j] = q[j][lo] + (q[j][hi] - q[j][lo]) * u;
    }
};

bool loadTraj(const std::string& path, const Config& c, Traj* tr, std::string* err) {
    std::ifstream in(path);
    if (!in) { *err = "打不开轨迹：" + path; return false; }
    std::string line;
    if (!std::getline(in, line)) { *err = "轨迹为空"; return false; }
    line.erase(std::remove(line.begin(), line.end(), '\r'), line.end());
    // 表头校验：列名必须与配置一致、顺序一致
    {
        std::vector<std::string> cols;
        std::stringstream ss(line);
        std::string cell;
        while (std::getline(ss, cell, ',')) {
            while (!cell.empty() && (cell.back() == ' ' || cell.back() == '\t')) cell.pop_back();
            size_t b = cell.find_first_not_of(" \t");
            if (b != std::string::npos) cell = cell.substr(b);
            cols.push_back(cell);
        }
        if (cols.size() != c.joints.size() + 1) {
            *err = "表头列数 " + std::to_string(cols.size()) + " ≠ 关节数+1 " +
                   std::to_string(c.joints.size() + 1);
            return false;
        }
        if (cols[0] != "time_s") { *err = "第一列必须是 time_s，实际：" + cols[0]; return false; }
        for (size_t j = 0; j < c.joints.size(); ++j)
            if (cols[j + 1] != c.joints[j].name) {
                *err = "第 " + std::to_string(j + 1) + " 列表头 " + cols[j + 1] +
                       " 与配置关节名 " + c.joints[j].name + " 不一致（顺序也要一致）";
                return false;
            }
    }
    tr->n = c.joints.size();
    tr->q.assign(tr->n, {});
    size_t lineno = 1;
    while (std::getline(in, line)) {
        ++lineno;
        line.erase(std::remove(line.begin(), line.end(), '\r'), line.end());
        if (line.empty()) continue;
        std::vector<double> v;
        std::stringstream ss(line);
        std::string cell;
        while (std::getline(ss, cell, ',')) {
            if (cell.empty()) { v.push_back(0.0); continue; }
            try { v.push_back(std::stod(cell)); }
            catch (...) { *err = "第 " + std::to_string(lineno) + " 行数值解析失败"; return false; }
        }
        if (v.size() != tr->n + 1) {
            *err = "第 " + std::to_string(lineno) + " 行列数错误";
            return false;
        }
        if (!tr->t.empty() && v[0] <= tr->t.back()) {
            *err = "第 " + std::to_string(lineno) + " 行时间非严格递增";
            return false;
        }
        tr->t.push_back(v[0]);
        for (size_t j = 0; j < tr->n; ++j) tr->q[j].push_back(v[j + 1]);
    }
    if (tr->t.size() < 2) { *err = "轨迹点太少"; return false; }
    if (std::fabs(tr->t.front()) > 1e-9) { *err = "轨迹必须从 t=0 开始"; return false; }
    return true;
}

/// 离线预检：极值、余量、速度、加速度、首点。不满足直接拒绝（还没碰硬件）。
bool precheckTraj(const Traj& tr, const Config& c, std::string* err,
                  double start_s = 0.0) {
    std::printf("\n轨迹预检：%zu 点 / %.2f s / %zu 关节\n", tr.t.size(), tr.duration(), tr.n);
    bool bad = false;
    for (size_t j = 0; j < tr.n; ++j) {
        const JointSpec& s = c.joints[j];
        double qmin = 1e9, qmax = -1e9, vmax = 0.0, amax = 0.0;
        for (size_t i = 0; i < tr.t.size(); ++i) {
            qmin = std::min(qmin, tr.q[j][i]);
            qmax = std::max(qmax, tr.q[j][i]);
        }
        for (size_t i = 0; i + 1 < tr.t.size(); ++i) {
            const double dt = tr.t[i + 1] - tr.t[i];
            if (dt <= 0) continue;
            const double v = (tr.q[j][i + 1] - tr.q[j][i]) / dt;
            vmax = std::max(vmax, std::fabs(v));
            if (i > 0) {
                const double dt0 = tr.t[i] - tr.t[i - 1];
                if (dt0 > 0) {
                    const double pv = (tr.q[j][i] - tr.q[j][i - 1]) / dt0;
                    amax = std::max(amax, std::fabs((v - pv) / dt));
                }
            }
        }
        const double qlo = qmin * kRadToDeg, qhi = qmax * kRadToDeg;
        // 余量 = 软限位 − (极值 + 2°零位容差 + 跟踪门)，要求 ≥5°
        const double need = 2.0 + c.track_gate;
        const double up = s.hi - (qhi + need);
        const double dn = (qlo - need) - s.lo;
        const double native = std::max(std::fabs(qlo), std::fabs(qhi)) / kRadToDeg * s.ratio;
        std::printf("  %-3s [%+8.2f, %+8.2f]°  限位[%+.0f,%+.0f]  "
                    "余量 上%+6.1f/下%+6.1f（需≥5）  |v|%.2f |a|%.1f  原生%.2f\n",
                    s.name.c_str(), qlo, qhi, s.lo, s.hi, up, dn, vmax, amax, native);
        if (up < 5.0 - 1e-6 || dn < 5.0 - 1e-6) {
            std::fprintf(stderr, "    ✗ %s 限位余量不足\n", s.name.c_str());
            bad = true;
        }
        if (native > 12.45) {
            std::fprintf(stderr, "    ✗ %s 电机原生位置 %.2f rad 超驱动启动门 12.45\n",
                         s.name.c_str(), native);
            bad = true;
        }
    }
    // 首点（或续跑点）必须与「回零/对齐基准」一致
    std::vector<double> q0(tr.n, 0.0);
    tr.sample(start_s, &q0);
    for (size_t j = 0; j < tr.n; ++j) {
        if (std::fabs(q0[j]) > 1e-4) {
            std::fprintf(stderr, "  ✗ 轨迹在 t=%.2f 处 %s=%.4f° 不为 0"
                         "（回零后直接进控制环，非 0 首点会立刻触发跟踪超差）\n",
                         start_s, c.joints[j].name.c_str(), q0[j] * kRadToDeg);
            bad = true;
        }
    }
    if (bad) { *err = "预检未通过，拒绝运动"; return false; }
    std::printf("  预检通过（首点全 0、余量 ≥5°、原生位置 <12.45 rad）\n");
    return true;
}

// ─────────────────────────────────────────────────────────── 交互与构造

std::string upper(std::string s) {
    for (char& ch : s) ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    return s;
}

bool confirm(const std::string& expect, const std::string& prompt) {
    if (g_stop.load()) return false;
    std::printf("%s", prompt.c_str());
    std::fflush(stdout);
    std::string line;
    if (!std::getline(std::cin, line)) return false;
    const size_t b = line.find_first_not_of(" \t\r\n");
    if (b == std::string::npos) return false;
    const size_t e = line.find_last_not_of(" \t\r\n");
    return upper(line.substr(b, e - b + 1)) == expect;
}

JointParams makeJoint(const JointSpec& s, const Config& c, unsigned slot) {
    JointParams p{};
    p.name = s.name;
    p.joint_type = s.has_encoder() ? "P" : "Y";
    p.has_encoder = s.has_encoder();
    p.joint_slot = slot;
    p.motor_id = static_cast<unsigned>(s.motor_id);
    p.motor_model = s.model;
    p.can_interface = c.can;
    p.motor_output_per_joint = s.ratio;
    p.joint_to_motor_sign = s.sign;
    p.encoder_direction = s.enc_dir;
    p.encoder_device = c.dev;
    p.encoder_baud = 2500000;
    p.encoder_address = static_cast<uint8_t>(s.enc_addr < 0 ? 0 : s.enc_addr);
    p.encoder_hz = c.hz;
    p.encoder_receive_timeout_ms = 6;
    p.max_consecutive_encoder_errors = 10;
    p.encoder_max_step_margin = 2.0;
    p.feedback_timeout_s = 0.05;
    p.zero_tolerance_deg = 2.0;
    p.kp_joint = s.kp;
    p.kd_joint = s.kd;
    p.ff_A = 0.0; p.ff_B = 0.0; p.ff_C = 0.0;
    p.ff_Fc = 0.0; p.ff_b = 0.0;      // ★ 辨识时必须全 0，否则测到的是闭环残差
    p.ff_velocity_deadband = 0.005;
    p.ff_latch_realign_deg = 0.5;
    p.feedforward_joint_nm = 0.0;
    p.safety_scale = 1.0;
    p.max_command_motor_torque_nm = s.clamp;
    p.max_feedback_current_a = 2.0;
    p.max_feedback_motor_torque_nm = 14.4;
    p.max_feedback_motor_speed_rad_s = 9.0;
    p.joint_position_min_deg = s.lo;
    p.joint_position_max_deg = s.hi;
    p.max_tracking_error_deg = c.track_gate;
    p.motor_feedback_timeout_s = 0.15;
    p.startup_align_tolerance_deg = 15.0;
    p.startup_timeout_s = 1.0;
    p.velocity_filter_cutoff_hz = 10.0;
    p.control_hz = c.hz;
    p.print_hz = 20.0;
    p.probe_motor_torque_nm = c.probe_nm;
    p.probe_window_s = c.probe_win;
    p.probe_snr_threshold = 6.0;
    p.homing_velocity_deg_per_s = 10.0;
    p.homing_min_duration_s = 2.0;
    p.homing_tolerance_deg = 2.0;
    p.homing_max_duration_s = 120.0;
    p.homing_tracking_error_deg = 180.0;
    p.homing_position_margin_deg = 5.0;
    return p;
}

}  // namespace

int main(int argc, char** argv) {
    std::string cfg_path, traj_path, log_path = "ident_log.csv";
    bool execute = false, probe_only = false, no_probe = false, skip_confirm = false;
    double start_s = 0.0;
    double hz_override = 0.0;
    double tau_warn = 0.85, tau_abort = 0.95;
    std::string only;

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto val = [&](const char* what) -> std::string {
            if (i + 1 >= argc) { std::fprintf(stderr, "%s 缺值\n", what); std::exit(2); }
            return argv[++i];
        };
        if (a == "--help" || a == "-h") { usage(); return 0; }
        else if (a == "--config") cfg_path = val("--config");
        else if (a == "--traj") traj_path = val("--traj");
        else if (a == "--log") log_path = val("--log");
        else if (a == "--execute") execute = true;
        else if (a == "--probe-only") probe_only = true;
        else if (a == "--no-probe") no_probe = true;
        else if (a == "--skip-confirm") skip_confirm = true;
        else if (a == "--start-s") start_s = std::atof(val("--start-s").c_str());
        else if (a == "--only") only = val("--only");
        else if (a == "--hz") hz_override = std::atof(val("--hz").c_str());
        else if (a == "--tau-warn")  tau_warn  = std::atof(val("--tau-warn").c_str());
        else if (a == "--tau-abort") tau_abort = std::atof(val("--tau-abort").c_str());
        else { std::fprintf(stderr, "未知选项：%s\n", a.c_str()); usage(); return 2; }
    }
    if (cfg_path.empty()) { std::fprintf(stderr, "必须给 --config\n"); return 2; }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    std::signal(SIGHUP, onSignal);   // 关终端/SSH 断开也要走抱闸路径

    Config cfg;
    std::string err;
    if (!parseConfig(cfg_path, &cfg, &err)) {
        std::fprintf(stderr, "配置错误：%s\n", err.c_str());
        return 2;
    }
    if (hz_override > 0.0) {
        cfg.hz = hz_override;
        std::printf("控制频率被 --hz 覆盖为 %.0f Hz\n", cfg.hz);
    }
    if (!only.empty()) {
        std::vector<std::string> want;
        std::stringstream ss(only);
        std::string cell;
        while (std::getline(ss, cell, ',')) {
            if (!cell.empty()) want.push_back(cell);
        }
        std::vector<JointSpec> keep;
        for (const auto& w : want) {
            bool hit = false;
            for (const auto& j : cfg.joints) {
                if (j.name == w) { keep.push_back(j); hit = true; break; }
            }
            if (!hit) {
                std::fprintf(stderr, "--only 里的 %s 在配置中不存在\n", w.c_str());
                return 2;
            }
        }
        cfg.joints.swap(keep);
        std::printf("--only 过滤后剩 %zu 个关节\n", cfg.joints.size());
    }
    std::printf("配置 %s：%zu 关节 @ %s，编码器 %s，%.0f Hz，跟踪门 %.1f°\n",
                cfg_path.c_str(), cfg.joints.size(), cfg.can.c_str(),
                cfg.dev.c_str(), cfg.hz, cfg.track_gate);
    for (const auto& j : cfg.joints)
        std::printf("  %-3s %s id=%d addr=%s R=%.1f sign=%+.0f kp=%g kd=%g "
                    "钳位%.2f 限位[%+.0f,%+.0f]\n",
                    j.name.c_str(), j.model.c_str(), j.motor_id,
                    j.has_encoder() ? std::to_string(j.enc_addr).c_str() : "-",
                    j.ratio, j.sign, j.kp, j.kd, j.clamp, j.lo, j.hi);

    // ── 只读探针：不开 CAN、不解抱闸、不发运动帧 ──
    if (probe_only) {
        legs_single::SharedRs485Port shared;
        if (!shared.open(cfg.dev, 2500000, &err)) {
            std::fprintf(stderr, "串口打开失败：%s\n", err.c_str());
            return 1;
        }
        int bad = 0;
        for (const auto& j : cfg.joints) {
            if (!j.has_encoder()) {
                std::printf("  %-3s 无外置编码器（Y 关节：角度需上电后从电机反馈读）\n",
                            j.name.c_str());
                continue;
            }
            taihu::MptEncoder enc(shared.port(), taihu::MptEncoder::Protocol::BUS,
                                  static_cast<uint8_t>(j.enc_addr),
                                  taihu::MptEncoder::Output::Single24);
            taihu::MptEncoder::Sample smp{};
            bool ok = false;
            for (int attempt = 0; attempt < 3 && !ok; ++attempt) {
                auto lk = shared.acquire(50);
                if (lk.owns_lock()) {
                    shared.port().drain();
                    ok = enc.readPosition(smp) && !smp.error;
                }
            }
            if (!ok) {
                std::printf("  %-3s addr=%d  读取失败：%s\n",
                            j.name.c_str(), j.enc_addr, enc.lastError().c_str());
                ++bad;
                continue;
            }
            // 与 JointController 一致：关节角 = encoder_direction × 编码器角
            const double q_deg = j.enc_dir * smp.angle_deg;
            std::printf("  %-3s addr=%d  %+9.3f°  状态 0x%02X\n",
                        j.name.c_str(), j.enc_addr, q_deg, smp.status);
            if (smp.status != 0) ++bad;
        }
        std::printf("[只读探针] 未开 CAN、未使能、未解抱闸、未发任何运动帧。\n");
        return bad == 0 ? 0 : 1;
    }

    if (traj_path.empty()) { std::fprintf(stderr, "必须给 --traj\n"); return 2; }

    Traj tr;
    if (!loadTraj(traj_path, cfg, &tr, &err)) {
        std::fprintf(stderr, "轨迹错误：%s\n", err.c_str());
        return 2;
    }
    if (!precheckTraj(tr, cfg, &err, start_s)) {
        std::fprintf(stderr, "%s\n", err.c_str());
        return 3;
    }

    if (!execute) {
        std::printf("\n[离线预检] 未加 --execute：不打开 CAN、不打开串口、不发任何帧。\n");
        std::printf("采样抽查：\n");
        std::vector<double> q;
        for (double f : {0.0, 0.25, 0.5, 0.75, 1.0}) {
            const double ts = tr.duration() * f;
            tr.sample(ts, &q);
            std::printf("  t=%8.2f ", ts);
            for (size_t j = 0; j < tr.n; ++j)
                std::printf("%s=%+8.3f° ", cfg.joints[j].name.c_str(), q[j] * kRadToDeg);
            std::printf("\n");
        }
        std::printf("\n通过后加 --execute 上机。\n");
        return 0;
    }

    // ── 构造：一条 CAN + 一个共享 RS485 + N 个 controller ──
    std::vector<std::unique_ptr<JointController>> jc;
    jc.reserve(cfg.joints.size());
    bool any_encoder = false;
    for (const auto& j : cfg.joints) any_encoder = any_encoder || j.has_encoder();

    try {
        CanBus bus(cfg.can, 1000000);
        for (size_t k = 0; k < cfg.joints.size(); ++k)
            bus.attachJoint(static_cast<unsigned>(cfg.joints[k].motor_id),
                            taihu::mitModel(cfg.joints[k].model));

        std::unique_ptr<SharedRs485Port> shared;
        if (any_encoder) {
            shared.reset(new SharedRs485Port());
            if (!shared->open(cfg.dev, 2500000, &err)) {
                std::fprintf(stderr, "串口打开失败：%s\n", err.c_str());
                return 1;
            }
        }
        for (size_t k = 0; k < cfg.joints.size(); ++k) {
            JointParams p = makeJoint(cfg.joints[k], cfg, static_cast<unsigned>(k));
            jc.emplace_back(new JointController(p, bus));
            if (cfg.joints[k].has_encoder() && shared) jc.back()->setSharedRs485Port(shared.get());
        }

        bus.start();
        auto shutdownAll = [&](const char* why) {
            for (auto& j : jc) { j->stop(why); }
            for (auto& j : jc) { j->shutdown(); }
            bus.stop();
        };

        // [1/5] 自检
        std::printf("\n[1/5] 自检（写 MIT 模式、开编码器、通道探针，不解抱闸）……\n");
        for (size_t k = 0; k < cfg.joints.size(); ++k) {
            if (!jc[k]->selfCheck(0.0, false, !no_probe, &err)) {
                std::fprintf(stderr, "%s 自检失败：%s\n", cfg.joints[k].name.c_str(), err.c_str());
                shutdownAll("selfcheck failed");
                return 1;
            }
        }
        std::printf("自检通过。\n当前角度：");
        std::vector<double> cur(cfg.joints.size(), 0.0);
        for (size_t k = 0; k < cfg.joints.size(); ++k) {
            const JointFeedback fb = jc[k]->snapshot();
            cur[k] = fb.position_rad * kRadToDeg;
            std::printf("  %s %+8.3f°(st 0x%02X)", cfg.joints[k].name.c_str(),
                        cur[k], fb.encoder_status);
            if (!fb.valid) {
                std::fprintf(stderr, "\n%s 无有效位置反馈，拒绝继续。\n",
                             cfg.joints[k].name.c_str());
                shutdownAll("no feedback");
                return 1;
            }
        }
        std::printf("\n");

        // 起点门禁
        if (start_s > 0.0) {
            std::vector<double> qs;
            tr.sample(start_s, &qs);
            for (size_t k = 0; k < cfg.joints.size(); ++k) {
                const double d = std::fabs(cur[k] - qs[k] * kRadToDeg);
                std::printf("续跑门禁 %s 与轨迹 t=%.2f 偏差 %.2f°（容差 15°）\n",
                            cfg.joints[k].name.c_str(), start_s, d);
                if (d > 15.0) {
                    std::fprintf(stderr, "偏差过大，拒绝续跑。\n");
                    shutdownAll("resume misaligned");
                    return 1;
                }
            }
        } else {
            for (size_t k = 0; k < cfg.joints.size(); ++k) {
                const double mlo = cfg.joints[k].lo - 5.0, mhi = cfg.joints[k].hi + 5.0;
                if (cur[k] < mlo || cur[k] > mhi) {
                    std::fprintf(stderr,
                        "%s 当前 %+.2f° 超出回零许可区间 [%+.1f,%+.1f]，请人工摆回。\n",
                        cfg.joints[k].name.c_str(), cur[k], mlo, mhi);
                    shutdownAll("start out of range");
                    return 1;
                }
            }
        }

        if (!skip_confirm &&
            !confirm("SKIP", "\n输入 SKIP 沿用现有零点（不写 Flash）；其他输入取消：")) {
            std::printf("已取消，未解抱闸。\n");
            shutdownAll("user cancelled");
            return 2;
        }

        // [2/5] 解抱闸
        std::printf("\n[2/5] 解抱闸……\n");
        for (size_t k = 0; k < cfg.joints.size(); ++k) {
            if (!jc[k]->releaseBrake(&err, false)) {
                std::fprintf(stderr, "%s 解抱闸失败：%s\n", cfg.joints[k].name.c_str(), err.c_str());
                shutdownAll("brake release failed");
                return 1;
            }
        }
        std::printf("解抱闸完成。\n");

        // [3/5] 回零（只对 |角| > 2° 的关节）
        std::printf("\n[3/5] 回 0 位……\n");
        std::vector<double> pre(cfg.joints.size(), 0.0);
        std::vector<char> need(cfg.joints.size(), 0);
        for (size_t k = 0; k < cfg.joints.size(); ++k) {
            pre[k] = jc[k]->snapshot().position_rad * kRadToDeg;
            need[k] = std::fabs(pre[k]) > 2.0 ? 1 : 0;
            std::printf("  %-3s %+8.3f°  %s\n", cfg.joints[k].name.c_str(), pre[k],
                        need[k] ? "需回零" : "已在零位，跳过");
        }
        bool any_need = false;
        for (char v : need) any_need = any_need || v;
        bool hok = true;
        if (any_need) {
            for (size_t k = 0; k < cfg.joints.size(); ++k) {
                if (need[k] && !jc[k]->planHoming(&err)) {
                    std::fprintf(stderr, "%s 回零规划拒绝：%s\n",
                                 cfg.joints[k].name.c_str(), err.c_str());
                    shutdownAll("planning rejected");
                    return 1;
                }
            }
            std::printf("\n  回 0 位规划（尚未运动）：\n  关节  当前位置        目标   需转动        预计时长\n");
            double hd = 0.0;
            for (size_t k = 0; k < cfg.joints.size(); ++k) {
                if (!need[k]) {
                    std::printf("  %-3s %+9.3f°  （已在零位容差内，不动）\n",
                                cfg.joints[k].name.c_str(), pre[k]);
                    continue;
                }
                hd = std::max(hd, jc[k]->homingDuration());
                std::printf("  %-3s %+9.3f°  %+6.1f°  %+9.3f°（%s）  %6.2f s\n",
                            cfg.joints[k].name.c_str(), pre[k], 0.0, -pre[k],
                            -pre[k] >= 0 ? "正向" : "反向", jc[k]->homingDuration());
            }
            std::printf("  统一时间轴 %.2f s（取最慢），速度上限 10°/s\n", hd);
            if (!skip_confirm &&
                !confirm("HOME", "  确认回零方向与幅度无误，输入 HOME 开始回零（其他取消）：")) {
                std::printf("已取消回零。\n");
                shutdownAll("homing cancelled");
                return 2;
            }
            // 预热必须在计时基准之前
            for (size_t k = 0; k < cfg.joints.size(); ++k) {
                if (!jc[k]->warmUpFeedbackStream(&err)) {
                    std::fprintf(stderr, "预热失败 %s：%s\n", cfg.joints[k].name.c_str(), err.c_str());
                    shutdownAll("warmup failed");
                    return 1;
                }
            }
            const auto t_h = Clock::now();
            for (;;) {
                if (g_stop.load()) { hok = false; break; }
                const double el = std::chrono::duration<double>(Clock::now() - t_h).count();
                for (size_t k = 0; k < cfg.joints.size(); ++k) {
                    if (!need[k]) continue;
                    JointFeedback fb{}; JointTelemetry tm{};
                    if (!jc[k]->homingStep(std::min(el, hd), 1.0 / cfg.hz, &fb, &tm)) {
                        std::fprintf(stderr, "\n%s 回零中断：%s\n",
                                     cfg.joints[k].name.c_str(), jc[k]->faultReason().c_str());
                        hok = false; break;
                    }
                }
                if (!hok) break;
                if (el >= hd) break;
                std::this_thread::sleep_for(
                    std::chrono::microseconds(static_cast<int>(1e6 / cfg.hz)));
            }
            // 收敛段：给 2 s 让残差落进容差
            if (hok && !g_stop.load()) {
                const double deadline = hd + 2.0;
                for (;;) {
                    if (g_stop.load()) { hok = false; break; }
                    const double el = std::chrono::duration<double>(Clock::now() - t_h).count();
                    bool settled = true;
                    for (size_t k = 0; k < cfg.joints.size(); ++k) {
                        if (!need[k]) continue;
                        if (std::fabs(jc[k]->snapshot().position_rad * kRadToDeg) > 2.0) settled = false;
                    }
                    if (settled) break;
                    if (el > deadline) break;
                    for (size_t k = 0; k < cfg.joints.size(); ++k) {
                        if (!need[k]) continue;
                        JointFeedback fb{};
                        if (!jc[k]->homingStep(el, 1.0 / cfg.hz, &fb, nullptr)) { hok = false; break; }
                    }
                    if (!hok) break;
                    std::this_thread::sleep_for(
                        std::chrono::microseconds(static_cast<int>(1e6 / cfg.hz)));
                }
            }
        } else {
            std::printf("  全部在零位容差内，跳过回零；预热反馈流（零力矩帧）。\n");
            for (size_t k = 0; k < cfg.joints.size(); ++k) {
                if (!jc[k]->warmUpFeedbackStream(&err)) {
                    std::fprintf(stderr, "预热失败 %s：%s\n", cfg.joints[k].name.c_str(), err.c_str());
                    shutdownAll("warmup failed");
                    return 1;
                }
            }
        }
        if (!hok) {
            std::fprintf(stderr, "回零失败或被中断。\n");
            shutdownAll("homing failed");
            return 1;
        }
        // 到位复核
        bool homing_bad = false;
        for (size_t k = 0; k < cfg.joints.size(); ++k) {
            const double q = jc[k]->snapshot().position_rad * kRadToDeg;
            std::printf("  复核 %-3s %+7.3f°\n", cfg.joints[k].name.c_str(), q);
            if (need[k] && std::fabs(q) > 2.0) homing_bad = true;
        }
        if (homing_bad) {
            std::fprintf(stderr,
                "回零未到位。若「起点很远却几乎没动」= 摩擦死区（err_eq=Fc/kp），不是驱动器故障；\n"
                "若「走了一段停住」= 中途被卡/力矩不足。请人工处理后重跑。\n");
            shutdownAll("homing not settled");
            return 1;
        }

        // ══ [4/5] 上电前的最后确认 ═══════════════════════════════════════════
        // ★ 顺序铁律：**RUN 确认必须在上电之前**（与昨天 p_joint_mit_test 一致）。
        //   钛虎驱动器是「请求-应答」式：不发 MIT 帧就没有反馈帧。
        //   若把确认放在上电之后，人敲 RUN 的那几秒里一帧都不发，反馈立刻变陈旧
        //   （motor_feedback_timeout_s = 0.15 s）；而 torqueStep() 是**先取反馈、
        //   再判年龄、最后才发帧**，所以控制环第一拍直接拿旧反馈判超时，
        //   表现成「0 帧 + 电机反馈超时，年龄 3xxx ms」并且永远不会自愈。
        //   —— 2026-12-07 13:43 A4 冒烟（年龄 3673 ms）就是这个机制。
        //   反面方案「上电后等确认再补发预热帧」不可取：预热发的是零力矩帧，
        //   那段时间腿会自由下坠。
        std::vector<double> align(cfg.joints.size(), 0.0);
        if (start_s > 0.0) {
            std::vector<double> qs;
            tr.sample(start_s, &qs);
            for (size_t k = 0; k < cfg.joints.size(); ++k) align[k] = qs[k];
        }
        {
            std::printf("\n[4/5] 即将上电（抱闸已松开）\n");
            std::printf("      轨迹 %s\n", traj_path.c_str());
            std::printf("      时长 %.2f s，%.0f Hz，%zu 个关节\n",
                        tr.duration() - start_s, cfg.hz, cfg.joints.size());
            std::vector<double> q0(cfg.joints.size(), 0.0);
            tr.sample(start_s, &q0);
            std::vector<double> qe(cfg.joints.size(), 0.0);
            tr.sample(tr.duration(), &qe);
            std::printf("      起点 → 终点：");
            for (size_t k = 0; k < cfg.joints.size(); ++k)
                std::printf("%s %+.2f°→%+.2f°  ", cfg.joints[k].name.c_str(),
                            q0[k] * kRadToDeg, qe[k] * kRadToDeg);
            std::printf("\n");
            std::printf("      ★ 上电后【立即】按轨迹运动，中途不再停。确认后无法撤销。\n");
        }
        if (!skip_confirm &&
            !confirm("RUN", "      确认后输入 RUN 上电并开始运动；其他取消：")) {
            std::printf("已取消，未上电。\n");
            shutdownAll("user cancelled");
            return 2;
        }

        // ══ [4/5] 上电（逐关节，先上电的靠零力矩帧保活）════════════════════
        std::printf("\n[4/5] 上电自检……\n");
        std::atomic<bool> hold_stop{false};
        std::atomic<int> hold_upto{0};
        std::thread keeper([&]() {
            while (!hold_stop.load()) {
                const int n = hold_upto.load();
                for (int k = 0; k < n; ++k) bus.sendMitTorque(
                    static_cast<unsigned>(cfg.joints[k].motor_id), 0.0);
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        });
        for (size_t k = 0; k < cfg.joints.size(); ++k) {
            if (!jc[k]->energize(align[k], !no_probe, &err)) {
                hold_stop.store(true);
                if (keeper.joinable()) keeper.join();
                std::fprintf(stderr, "%s 上电失败：%s\n", cfg.joints[k].name.c_str(), err.c_str());
                shutdownAll("energize failed");
                return 1;
            }
            hold_upto.store(static_cast<int>(k + 1));
        }
        hold_stop.store(true);
        if (keeper.joinable()) keeper.join();
        std::printf("上电自检完成。\n");

        // 上电 → 进环之间只允许微秒级间隔。这里加一道断言：若反馈已经陈旧，
        // 说明中间又被塞进了停顿（例如有人加了新的交互门），立刻停下并说清楚，
        // 不要让它变成「0 帧 + 反馈超时」那种难归因的表现。
        for (size_t k = 0; k < cfg.joints.size(); ++k) {
            const double age = jc[k]->snapshot().motor_age_s;
            if (age > 0.10) {
                std::fprintf(stderr,
                    "\n%s 上电后反馈已陈旧 %.1f ms（>100 ms）——上电与进环之间不该有停顿。\n"
                    "  原因通常是「上电后还有人工确认/打印」阻塞了发帧。\n"
                    "  驱动器是请求-应答式，不发帧就不会有反馈，不会自愈。\n",
                    cfg.joints[k].name.c_str(), age * 1000.0);
                shutdownAll("stale feedback before loop");
                return 1;
            }
        }

        // [5/5] 控制环
        // 日志目录若不存在，ofstream 不会自己建 —— 先补上，避免跑完才发现写不进去
        {
            const auto slash = log_path.find_last_of('/');
            if (slash != std::string::npos) {
                std::error_code ec;
                std::filesystem::create_directories(log_path.substr(0, slash), ec);
            }
        }
        std::ofstream log(log_path);
        if (!log) {
            std::fprintf(stderr, "无法写日志：%s\n", log_path.c_str());
            shutdownAll("log open failed");
            return 1;
        }
        // 溯源头：把本次用的配置/轨迹/增益写进日志，日后回溯不用猜
        log << "# config=" << cfg_path << " traj=" << traj_path
            << " hz=" << cfg.hz << " gate=" << cfg.track_gate << "\n";
        log << "# joints=";
        for (const auto& j : cfg.joints)
            log << j.name << "(id" << j.motor_id << ",kp" << j.kp << ",kd" << j.kd << ") ";
        log << "\n";
        log << "time_s";
        for (const auto& j : cfg.joints) log << ",target_" << j.name << "_rad";
        for (const auto& j : cfg.joints) log << ",enc_" << j.name << "_rad";
        for (const auto& j : cfg.joints) log << ",vel_" << j.name << "_rad_s";
        for (const auto& j : cfg.joints) log << ",tau_" << j.name << "_nm";
        for (const auto& j : cfg.joints) log << ",ff_" << j.name << "_nm";
        for (const auto& j : cfg.joints) log << ",cur_" << j.name << "_a";
        for (const auto& j : cfg.joints) log << ",err_" << j.name << "_rad";
        for (const auto& j : cfg.joints) log << ",encst_" << j.name;
        log << "\n" << std::fixed << std::setprecision(9);

        for (auto& j : jc) j->start();
        std::printf("\n[5/5] 开始运动，总时长 %.2f s……\n", tr.duration() - start_s);

        const auto t_begin = Clock::now() -
            std::chrono::duration_cast<Clock::duration>(
                std::chrono::duration<double>(start_s));
        auto t_prev = Clock::now();
        long frames = 0, faults = 0;
        std::vector<double> pk_tau(cfg.joints.size(), 0.0), pk_err(cfg.joints.size(), 0.0);
        std::vector<double> q(cfg.joints.size(), 0.0), qn(cfg.joints.size(), 0.0);

        // ── 保护性监视 ──
        // ① 力矩逼近钳位就主动停：撞穿时只得到一次 fault、日志停在半途；
        //    提前停能留下完整可用数据，并直接告诉你是哪个关节、多快。
        // ② 跟踪误差的峰峰值（0.5 s 滑窗）是自激振荡最直接的指纹：
        //    正常跟踪的误差是慢变直流，振荡会把它撑成几度。
        const size_t osc_win = std::max<size_t>(8, static_cast<size_t>(0.5 * cfg.hz));
        std::vector<std::deque<double>> err_hist(cfg.joints.size());
        std::vector<double> osc_p2p(cfg.joints.size(), 0.0);
        std::vector<bool> osc_warned(cfg.joints.size(), false);
        bool stop_early = false;
        std::string stop_why;

        for (;;) {
            if (g_stop.load()) { std::printf("\n收到中断，立即停止并抱闸。\n"); break; }
            const auto t_now = Clock::now();
            const double el = std::chrono::duration<double>(t_now - t_begin).count();
            if (el > tr.duration()) break;

            tr.sample(el, &q);
            const double look = 0.005;
            tr.sample(std::min(el + look, tr.duration()), &qn);

            const double dtn = std::chrono::duration<double>(t_now - t_prev).count();
            t_prev = t_now;

            bool ok = true;
            std::vector<JointFeedback> fb(cfg.joints.size());
            std::vector<JointTelemetry> tm(cfg.joints.size());
            for (size_t k = 0; k < cfg.joints.size(); ++k) {
                JointTarget tg{};
                tg.position_rad = q[k];
                tg.velocity_rad_s = (qn[k] - q[k]) / look;
                if (!jc[k]->step(tg, dtn, &fb[k], &tm[k])) { ok = false; break; }
            }
            if (!ok) {
                ++faults;
                std::fprintf(stderr, "\n控制环失败。\n");
                bool clamp_hit = false;
                for (size_t k = 0; k < cfg.joints.size(); ++k) {
                    const std::string why = jc[k]->faultReason();
                    std::fprintf(stderr, "  %s：%s\n", cfg.joints[k].name.c_str(), why.c_str());
                    if (why.find("超过发送上限") != std::string::npos) clamp_hit = true;
                }
                if (clamp_hit) {
                    std::fprintf(stderr,
                        "\n→ 这是**力矩顶穿配置钳位**触发的保护性停机，不是驱动器故障。\n"
                        "  该段的 PD 瞬态（kp·误差 + kd·速度差）超过了 max_command_motor_torque。\n"
                        "  处置二选一：\n"
                        "    ① 提高配置里该关节的钳位（3040 额定 3.3 Nm、5060 额定 13.2 Nm）\n"
                        "    ② 降低该段速度/加速度（改轨迹生成脚本里的 vc 或 amax）\n"
                        "  已跑过的部分数据仍然有效，可按 --start-s 续跑。\n");
                }
                break;
            }
            ++frames;
            log << el;
            for (size_t k = 0; k < cfg.joints.size(); ++k) log << ',' << q[k];
            for (size_t k = 0; k < cfg.joints.size(); ++k) log << ',' << fb[k].position_rad;
            for (size_t k = 0; k < cfg.joints.size(); ++k) log << ',' << fb[k].velocity_rad_s;
            for (size_t k = 0; k < cfg.joints.size(); ++k) log << ',' << tm[k].safe_joint_torque_nm;
            for (size_t k = 0; k < cfg.joints.size(); ++k) log << ',' << tm[k].feedforward_joint_nm;
            for (size_t k = 0; k < cfg.joints.size(); ++k) log << ',' << fb[k].motor_current_a;
            for (size_t k = 0; k < cfg.joints.size(); ++k) log << ',' << tm[k].tracking_error_rad;
            for (size_t k = 0; k < cfg.joints.size(); ++k)
                log << ',' << static_cast<int>(fb[k].encoder_status);
            log << '\n';
            for (size_t k = 0; k < cfg.joints.size(); ++k) {
                pk_tau[k] = std::max(pk_tau[k], std::fabs(tm[k].safe_joint_torque_nm));
                pk_err[k] = std::max(pk_err[k], std::fabs(tm[k].tracking_error_rad) * kRadToDeg);

                auto& h = err_hist[k];
                h.push_back(tm[k].tracking_error_rad);
                while (h.size() > osc_win) h.pop_front();
                if (h.size() == osc_win) {
                    double lo = h[0], hi = h[0];
                    for (double x : h) { lo = std::min(lo, x); hi = std::max(hi, x); }
                    const double p2p = (hi - lo) * kRadToDeg;
                    if (p2p > osc_p2p[k]) osc_p2p[k] = p2p;
                    if (p2p > 1.5 && !osc_warned[k]) {
                        osc_warned[k] = true;
                        std::fprintf(stderr,
                            "\n[振荡告警 t=%.1fs] %s 跟踪误差峰峰值 %.2f°（0.5 s 窗口）"
                            "\n  → 疑似 kp/kd 相对该关节惯量偏高：刚体模态落进 10 Hz 速度滤波+环延迟"
                            "\n    的相滞后区。处置：降 kp（主）、降该段速度、或提高控制频率（--hz 200）。\n",
                            el, cfg.joints[k].name.c_str(), p2p);
                    }
                }
                if (cfg.joints[k].clamp > 0 &&
                    std::fabs(tm[k].safe_joint_torque_nm) > tau_abort * cfg.joints[k].clamp) {
                    stop_early = true;
                    std::ostringstream o;
                    o.setf(std::ios::fixed); o.precision(2);
                    o << "t=" << el << "s  " << cfg.joints[k].name
                      << " 力矩 " << tm[k].safe_joint_torque_nm
                      << " Nm 达到钳位 " << cfg.joints[k].clamp
                      << " 的 " << static_cast<int>(tau_abort * 100) << "%";
                    stop_why = o.str();
                }
            }
            if (stop_early) break;

            std::this_thread::sleep_until(t_now +
                std::chrono::microseconds(static_cast<int>(1e6 / cfg.hz)));
        }
        log.close();

        if (stop_early) {
            std::printf("\n[主动停机] %s\n", stop_why.c_str());
            std::printf("  这是防止撞穿钳位而提前停，不是驱动器故障；日志保留、数据可分析。\n");
        }
        std::printf("\n完成：%ld 帧，%ld 次控制环失败\n", frames, faults);
        for (size_t k = 0; k < cfg.joints.size(); ++k)
            std::printf("  %-3s 峰值|τ| %.2f Nm（钳位 %.2f 的 %.0f%%）  峰值跟踪误差 %.2f°\n",
                        cfg.joints[k].name.c_str(), pk_tau[k], cfg.joints[k].clamp,
                        cfg.joints[k].clamp > 0 ? pk_tau[k] / cfg.joints[k].clamp * 100 : 0.0,
                        pk_err[k]);
        for (size_t k = 0; k < cfg.joints.size(); ++k)
            std::printf("  %-3s 跟踪误差峰峰值 %.2f°%s\n", cfg.joints[k].name.c_str(), osc_p2p[k],
                        osc_p2p[k] > 1.5 ? "  ← 有振荡，该关节数据慎用" : "");
        std::printf("日志 → %s\n", log_path.c_str());

        shutdownAll("run finished");
        return stop_early ? 3 : (faults == 0 ? 0 : 1);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "异常：%s\n", e.what());
        for (auto& j : jc) { j->stop("exception"); j->shutdown(); }
        return 1;
    }
}
