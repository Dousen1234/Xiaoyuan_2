// =============================================================================
//  claw_quiet_test.cpp  ——  手爪「换向静默期」实测工具（验证 0.35s 可否省掉）
//
//  背景（为什么需要这个工具）
//  ─────────────────────────────────────────────────────────────────────────
//  固件 claws_control（Walking_System/src/hand/firmware）在 start_seek_open()
//  里对开机/换向设了两道门：
//      if (now - jog_stop_tick              < 300ms) return BUSY;   ← 自造门
//      if (now - motors[i].last_hall_tick   < 300ms) return BUSY;   ← 真·霍尔静止
//  而 stop_all() 里有一行：
//      if (jog_active||run_in_active||seek_active||grip_active) jog_stop_tick = now;
//  ⇒ 上位机 real_backend.cpp 在换向前主动发的 Stop 命令，会**把 jog_stop_tick
//    刷新成当前时刻**，于是紧接着的 Open/Grip 必然被 BUSY 挡回 300ms。
//    这就是 kDirectionSettleSeconds = 0.35s 的真正来源 —— 它等的是自己造的门。
//
//  本工具的用途
//  ─────────────────────────────────────────────────────────────────────────
//  用三种模式把上面的推断在实机上确认，且尽量少发帧：
//    --mode hall    纯只读。以 50Hz 采样诊断帧(base+3)与位置帧(base+1) N 秒，
//                   统计每路霍尔码变化次数、最长不变时长、角度峰峰值。
//                   用途：证明「夹着板静止时确实不产生霍尔边沿」。
//                   只发心跳（心跳是固件看门狗要求的，不算动作）。
//    --mode cycles  开合循环。可配置是否发 Stop、静默时长、保压时长、BUSY 重试。
//                   每一步记录：是否被 BUSY 拒、接受延迟、动作耗时、故障位。
//                   用途：证明「去掉 Stop 后 settle=0 也能全部被接受」。
//    --mode plan    默认。只打印将要发的帧序列与时序，不开 CAN、不发任何帧。
//
//  安全约定
//  ─────────────────────────────────────────────────────────────────────────
//  ★ 不加 --confirm 一律 dry-run（等价 --mode plan），绝不发帧。
//  ★ 本工具**不驱动任何关节**。若同总线的关节电机已上电且无人喂 PT 帧，
//    驱动器可能进 Faulted（安全态，但需事后清错）。需要保活时加 --keep-motors，
//    它每 5ms 给 4 个电机发零力矩帧（kp=kd=pos=spd=tau=0，不产生任何运动）。
//  ★ 任一动作出现 fault_mask 立即停手并打印，不自动清错。
//
//  用法
//  ─────────────────────────────────────────────────────────────────────────
//    ./claw_quiet_test --mode plan   --channel can0 --base 11
//    ./claw_quiet_test --mode hall   --channel can0 --base 11 --seconds 6 --confirm
//    ./claw_quiet_test --mode cycles --channel can0 --base 11 --cycles 10
//        --hold 1.5 --open-hold 1.0 --settle 0.0 --stop off --retry 3 --confirm
//
//  编译（不改 CMakeLists，直接编）：
//    g++ -O2 -std=c++17 -I src/drivers -I include
//        tools/hand/claw_quiet_test.cpp
//        src/drivers/can_bus.cpp src/drivers/socket_can.cpp
//        src/drivers/claw_codec.cpp src/drivers/mit_protocol.cpp
//        -lpthread -o /tmp/claw_quiet_test
// =============================================================================
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "can_bus.h"
#include "claw_codec.h"
#include "claw_protocol.h"

namespace {

using Clock = std::chrono::steady_clock;
using hands2can::Opcode;
using hands2can::Result;
using hands2can::State;

double nowS() {
    return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}

const char* stateName(State s) {
    switch (s) {
        case State::Idle:   return "Idle";
        case State::Moving: return "Moving";
        case State::Hold:   return "Hold";
        case State::Fault:  return "Fault";
    }
    return "?";
}

const char* resultName(Result r) {
    switch (r) {
        case Result::Ok:      return "OK";
        case Result::Busy:    return "BUSY";
        case Result::Fault:   return "FAULT";
        case Result::Range:   return "RANGE";
        case Result::Invalid: return "INVALID";
    }
    return "?";
}

struct Options {
    std::string mode      = "plan";
    std::string channel   = "can0";
    int         base_id   = 11;
    double      seconds   = 6.0;     // hall 模式采样时长
    int         cycles    = 10;      // cycles 模式循环次数
    double      hold      = 1.50;    // 闭合后保压（模拟支撑相夹持）
    double      open_hold = 1.00;    // 张开后停留（模拟摆动相）
    double      settle    = 0.00;    // 换向前静默（旧的 kDirectionSettleSeconds）
    bool        send_stop = false;   // 换向前是否发 Stop（旧的实现会发）
    int         retry     = 3;       // 遇到 BUSY 的重试次数
    bool        keep_motors = false;
    bool        supported = false;   // cycles 模式硬门：机器人必须已独立支撑
    bool        confirm   = false;
    std::string csv       = "logs/claw_quiet_test.csv";
};

void usage(const char* prog) {
    std::printf(
        "手爪换向静默期实测（不驱动关节）\n\n"
        "用法: %s [--mode plan|hall|cycles] [选项] [--confirm]\n\n"
        "  --mode plan     只打印计划（默认，不发任何帧）\n"
        "  --mode hall     纯只读采样霍尔/角度，证明静止时不产生边沿\n"
        "  --mode cycles   开合循环，测 BUSY 拒帧率与实际耗时\n\n"
        "  --channel NAME  CAN 通道（默认 can0；A 腿=can0、B 腿=can1）\n"
        "  --base ID       手爪固件基地址（默认 11）\n"
        "  --seconds N     hall 模式采样时长（默认 6.0）\n"
        "  --cycles N      循环次数（默认 10）\n"
        "  --hold S        闭合后保压秒数，模拟支撑相（默认 1.5）\n"
        "  --open-hold S   张开后停留秒数，模拟摆动相（默认 1.0）\n"
        "  --settle S      换向前静默秒数（默认 0.0；旧实现是 0.35）\n"
        "  --stop on|off   换向前是否发 Stop（默认 off；旧的实现是 on）\n"
        "  --retry N       遇到 BUSY 的重试次数（默认 3，每次间隔 60ms）\n"
        "  --keep-motors   每 5ms 给 4 个关节电机发零力矩帧保活\n"
        "  --supported     声明机器人已独立支撑（cycles 模式必填，否则拒跑）\n"
        "  --csv PATH      结果 CSV（默认 logs/claw_quiet_test.csv）\n"
        "  --confirm       真正发帧；缺省 dry-run\n",
        prog);
}

bool parseArgs(int argc, char** argv, Options* o) {
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&](const char* what) -> const char* {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "缺少 %s 的参数值\n", what);
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "--mode")            o->mode = next("--mode");
        else if (a == "--channel")    o->channel = next("--channel");
        else if (a == "--base")       o->base_id = std::atoi(next("--base"));
        else if (a == "--seconds")    o->seconds = std::atof(next("--seconds"));
        else if (a == "--cycles")     o->cycles = std::atoi(next("--cycles"));
        else if (a == "--hold")       o->hold = std::atof(next("--hold"));
        else if (a == "--open-hold")  o->open_hold = std::atof(next("--open-hold"));
        else if (a == "--settle")     o->settle = std::atof(next("--settle"));
        else if (a == "--stop") {
            const std::string v = next("--stop");
            o->send_stop = (v == "on" || v == "1" || v == "true");
        }
        else if (a == "--retry")      o->retry = std::atoi(next("--retry"));
        else if (a == "--keep-motors") o->keep_motors = true;
        else if (a == "--supported")   o->supported = true;
        else if (a == "--csv")        o->csv = next("--csv");
        else if (a == "--confirm")    o->confirm = true;
        else if (a == "-h" || a == "--help") { usage(argv[0]); std::exit(0); }
        else {
            std::fprintf(stderr, "未知参数: %s\n", a.c_str());
            usage(argv[0]);
            return false;
        }
    }
    if (o->mode != "plan" && o->mode != "hall" && o->mode != "cycles") {
        std::fprintf(stderr, "--mode 只能是 plan / hall / cycles\n");
        return false;
    }
    return true;
}

// ============================== 手爪会话 ==============================
class ClawSession {
public:
    ClawSession(const Options& o, ws::CanBus* bus) : opt_(o), bus_(bus) {}

    void beatIfDue() {
        if (nowS() >= next_beat_) {
            sendCmd(Opcode::Heartbeat);
            next_beat_ = nowS() + hands2can::kHeartbeatSeconds;
        }
    }

    /// 发一条命令（seq 自增）。返回本次用的 seq。
    uint8_t sendCmd(Opcode op, uint8_t byte6 = 0) {
        const uint8_t seq = seq_++;
        const auto f = hands2can::encode_command(seq, op, 0, 0, byte6);
        if (!bus_->sendClawFrame(static_cast<unsigned>(opt_.base_id), f.data())) {
            std::fprintf(stderr, "  !! 发帧失败（%s）\n", opt_.channel.c_str());
            send_fail_++;
        }
        return seq;
    }

    struct Status {
        bool    have = false;
        State   state = State::Idle;
        uint8_t fault = 0;
        Result  result = Result::Ok;
        bool    reached = false;
        double  t = 0.0;
    };

    /// 取最近一帧状态帧（base+2）。
    Status readStatus() const {
        Status s;
        uint8_t data[8]; uint8_t dlc; Clock::time_point stamp;
        if (!bus_->latestClawFrame(2, data, &dlc, &stamp)) return s;
        const auto fb = hands2can::decode_frame(
            data, dlc, static_cast<uint32_t>(opt_.base_id) + 2,
            static_cast<uint16_t>(opt_.base_id));
        if (fb.kind != hands2can::Feedback::Kind::Status &&
            fb.kind != hands2can::Feedback::Kind::Fault) return s;
        s.have    = true;
        s.state   = fb.status.state;
        s.fault   = fb.status.fault_mask;
        s.result  = fb.status.result;
        s.reached = fb.status.target_reached;
        s.t       = std::chrono::duration<double>(stamp.time_since_epoch()).count();
        return s;
    }

    bool readHall(uint8_t codes[3], double* t) const {
        uint8_t data[8]; uint8_t dlc; Clock::time_point stamp;
        if (!bus_->latestClawFrame(3, data, &dlc, &stamp)) return false;
        const auto fb = hands2can::decode_frame(
            data, dlc, static_cast<uint32_t>(opt_.base_id) + 3,
            static_cast<uint16_t>(opt_.base_id));
        if (fb.kind != hands2can::Feedback::Kind::Diagnostic) return false;
        for (int m = 0; m < 3; ++m) codes[m] = fb.diagnostic.hall_codes[m];
        if (t) *t = std::chrono::duration<double>(stamp.time_since_epoch()).count();
        return true;
    }

    bool readAngles(double deg[3]) const {
        uint8_t data[8]; uint8_t dlc;
        if (!bus_->latestClawFrame(1, data, &dlc, nullptr)) return false;
        const auto fb = hands2can::decode_frame(
            data, dlc, static_cast<uint32_t>(opt_.base_id) + 1,
            static_cast<uint16_t>(opt_.base_id));
        if (fb.kind != hands2can::Feedback::Kind::Position) return false;
        for (int m = 0; m < 3; ++m) deg[m] = fb.position.angles_deg[m];
        return true;
    }

    int sendFailures() const { return send_fail_; }

private:
    const Options& opt_;
    ws::CanBus* bus_;
    uint8_t seq_ = 1;
    double  next_beat_ = 0.0;
    int     send_fail_ = 0;
};

// ============================== hall 模式 ==============================
int runHall(const Options& o, ws::CanBus* bus) {
    ClawSession s(o, bus);
    s.beatIfDue();
    // 先等一帧诊断帧进来，否则第一拍会把「首次读到」误记成边沿
    const double t_wait = nowS() + 0.5;
    uint8_t first[3] = {0, 0, 0};
    while (nowS() < t_wait) {
        s.beatIfDue();
        if (s.readHall(first, nullptr)) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (!s.readHall(first, nullptr)) {
        std::fprintf(stderr, "读不到诊断帧(base+3)：检查 %s 是否 UP、base=%d 是否正确\n",
                     o.channel.c_str(), o.base_id);
        return 3;
    }

    uint8_t prev[3] = {first[0], first[1], first[2]};
    long    edges[3]  = {0, 0, 0};
    long    samples   = 0;
    double  last_edge[3] = {nowS(), nowS(), nowS()};
    double  max_gap[3]   = {0.0, 0.0, 0.0};
    double  ang_min[3] = {1e9, 1e9, 1e9}, ang_max[3] = {-1e9, -1e9, -1e9};
    long    invalid_samples = 0;

    const double t0 = nowS();
    const double t1 = t0 + o.seconds;
    while (nowS() < t1) {
        s.beatIfDue();
        uint8_t codes[3]; double ts;
        if (s.readHall(codes, &ts)) {
            ++samples;
            for (int m = 0; m < 3; ++m) {
                if (codes[m] == 0 || codes[m] == 7) ++invalid_samples;
                if (codes[m] != prev[m]) {
                    ++edges[m];
                    const double gap = nowS() - last_edge[m];
                    if (gap > max_gap[m]) max_gap[m] = gap;
                    last_edge[m] = nowS();
                    prev[m] = codes[m];
                }
            }
        }
        double deg[3];
        if (s.readAngles(deg)) {
            for (int m = 0; m < 3; ++m) {
                if (deg[m] < ang_min[m]) ang_min[m] = deg[m];
                if (deg[m] > ang_max[m]) ang_max[m] = deg[m];
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    for (int m = 0; m < 3; ++m) {
        const double gap = nowS() - last_edge[m];
        if (gap > max_gap[m]) max_gap[m] = gap;
    }

    std::printf("\n=== hall 采样 %.1fs，%ld 帧诊断 ===\n", o.seconds, samples);
    std::printf("  通道   霍尔边沿   最长无沿     角度峰峰    最终码\n");
    for (int m = 0; m < 3; ++m) {
        std::printf("  M%d     %5ld      %6.2fs     %7.3f°      %d\n",
                    m + 1, edges[m], max_gap[m], ang_max[m] - ang_min[m], prev[m]);
    }
    std::printf("  非法霍尔码样本: %ld（0 或 7 = 缺相，会被固件判故障）\n", invalid_samples);
    std::printf("  发帧失败: %d\n", s.sendFailures());
    std::printf("\n判定口径：\n");
    std::printf("  · 若「最长无沿」≥ 0.30s 且「角度峰峰」≈ 0（<0.05°），\n");
    std::printf("    则夹着板静止时 300ms 静默条件天然满足 → 上位机 0.35s 可省。\n");
    std::printf("  · 若保压期出现周期性边沿（固件每 1000ms 有 20ms 掉电脉冲），\n");
    std::printf("    则需改用「BUSY 重试」而不是固定等待。\n");
    return 0;
}

// ============================== cycles 模式 ==============================
struct Step {
    int    cycle = 0;
    char   act = '?';          // 'C'=close  'O'=open
    bool   stop_sent = false;
    double settle = 0.0;
    int    attempts = 0;
    bool   first_busy = false;
    double accept_ms = 0.0;    // 从首次发帧到被接受（state 进 Moving）
    double motion_ms = 0.0;    // 从接受到完成
    bool   ok = false;
    uint8_t fault = 0;
    Result result = Result::Ok;
};

/// 执行一次动作。返回是否成功。
bool doAction(const Options& o, ClawSession* s, Opcode op, char tag, int cycle,
              Step* out) {
    const bool is_open = (op == Opcode::SeekOpen);
    out->cycle = cycle;
    out->act = tag;
    out->settle = o.settle;

    // ── 可选：旧实现会在换向前发 Stop（这一步会刷新固件的 jog_stop_tick）──
    if (o.send_stop) {
        s->sendCmd(Opcode::Stop);
        out->stop_sent = true;
        const double until = nowS() + o.settle;
        while (nowS() < until) {
            s->beatIfDue();
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }

    const double t_first = nowS();
    double t_accept = 0.0;
    bool   accepted = false;
    bool   seen_moving = false;
    double t_last_send = 0.0;

    for (int attempt = 1; attempt <= (o.retry > 0 ? o.retry : 1); ++attempt) {
        if (attempt > 1) {
            // BUSY：等 60ms 再重发（必须用新的 seq，固件对重复 seq 返回缓存结果）
            const double until = nowS() + 0.060;
            while (nowS() < until) {
                s->beatIfDue();
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        }
        out->attempts = attempt;
        t_last_send = nowS();
        if (is_open) s->sendCmd(Opcode::SeekOpen, 0);
        else         s->sendCmd(Opcode::Grip);

        // 取「本次发帧之后」的第一帧状态作为命令应答
        bool   got_resp = false;
        Result resp = Result::Ok;
        State  resp_state = State::Idle;
        const double deadline = nowS() + 0.12;
        while (nowS() < deadline) {
            s->beatIfDue();
            const auto st = s->readStatus();
            if (st.have && st.t > t_last_send) {
                got_resp = true;
                resp = st.result;
                resp_state = st.state;
                out->fault = st.fault;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        // 互校：周期性状态帧可能带上一拍的 BUSY 回显；若此刻 state 已是 Moving，
        // 说明本命令其实已被受理 —— 不能当 BUSY 重发（重发会撞"MOVING→BUSY"死循环）。
        const bool really_busy = got_resp && resp == Result::Busy &&
                                 resp_state != State::Moving;
        if (attempt == 1) out->first_busy = really_busy;
        out->result = really_busy ? Result::Busy : Result::Ok;
        if (really_busy) continue;   // 真 BUSY → 重试

        // 未被拒 → 等动作完成
        accepted = true;
        t_accept  = nowS();
        out->accept_ms = (t_accept - t_first) * 1000.0;
        const double done_deadline = nowS() + (is_open ? 2.0 : 1.5);
        while (nowS() < done_deadline) {
            s->beatIfDue();
            const auto st = s->readStatus();
            if (!st.have) { std::this_thread::sleep_for(std::chrono::milliseconds(5)); continue; }
            if (st.state == State::Moving) seen_moving = true;
            const bool done = seen_moving &&
                (st.reached || st.state == State::Hold ||
                 (is_open && st.state == State::Idle));
            if (done) {
                out->ok = true;
                out->motion_ms = (nowS() - t_accept) * 1000.0;
                out->fault = st.fault;
                return true;
            }
            if (st.fault != 0) {
                out->fault = st.fault;
                out->ok = false;
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        out->ok = false;   // 超时
        return false;
    }
    (void)accepted;
    out->ok = false;
    return false;
}

int runCycles(const Options& o, ws::CanBus* bus) {
    ClawSession s(o, bus);
    s.beatIfDue();

    std::printf("\n=== 开合循环：%d 次，保压 %.2fs / 停留 %.2fs，"
                "Stop=%s，settle=%.2fs，BUSY 重试 %d ===\n",
                o.cycles, o.hold, o.open_hold,
                o.send_stop ? "on" : "off", o.settle, o.retry);
    std::printf("  流程：Grip → 保压 %.2fs → Open → 停留 %.2fs → ...\n\n", o.hold, o.open_hold);

    std::vector<Step> steps;
    std::string mkdir = std::string("mkdir -p `dirname ") + o.csv + "`";
    if (std::system(mkdir.c_str()) != 0) { /* 忽略 */ }

    for (int c = 1; c <= o.cycles; ++c) {
        Step st;
        // 闭合（抓板）
        const bool ok1 = doAction(o, &s, Opcode::Grip, 'C', c, &st);
        steps.push_back(st);
        std::printf("  #%02d C  try=%d busy=%s accept=%6.1fms motion=%6.1fms %-6s fault=0x%02X %s（末态 %s）\n",
                    c, st.attempts, st.first_busy ? "Y" : "N", st.accept_ms,
                    st.motion_ms, resultName(st.result), st.fault, ok1 ? "OK" : "失败",
                    stateName(s.readStatus().state));
        if (!ok1) {
            std::printf("\n  !! 闭合失败，立即停手（不自动清错）\n");
            break;
        }
        // 保压：模拟支撑相夹持
        const double t_end = nowS() + o.hold;
        while (nowS() < t_end) { s.beatIfDue(); std::this_thread::sleep_for(std::chrono::milliseconds(10)); }

        // 张开（松爪）
        Step st2;
        const bool ok2 = doAction(o, &s, Opcode::SeekOpen, 'O', c, &st2);
        steps.push_back(st2);
        std::printf("  #%02d O  try=%d busy=%s accept=%6.1fms motion=%6.1fms %-6s fault=0x%02X %s（末态 %s）\n",
                    c, st2.attempts, st2.first_busy ? "Y" : "N", st2.accept_ms,
                    st2.motion_ms, resultName(st2.result), st2.fault, ok2 ? "OK" : "失败",
                    stateName(s.readStatus().state));
        if (!ok2) {
            std::printf("\n  !! 张开失败，立即停手（不自动清错）\n");
            break;
        }
        const double t_end2 = nowS() + o.open_hold;
        while (nowS() < t_end2) { s.beatIfDue(); std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
    }

    // ── 写 CSV ──
    if (FILE* f = std::fopen(o.csv.c_str(), "w")) {
        std::fprintf(f, "cycle,act,stop_sent,settle_s,attempts,first_busy,"
                        "accept_ms,motion_ms,ok,fault_hex,result\n");
        for (const auto& x : steps) {
            std::fprintf(f, "%d,%c,%d,%.3f,%d,%d,%.1f,%.1f,%d,0x%02X,%s\n",
                         x.cycle, x.act, x.stop_sent ? 1 : 0, x.settle, x.attempts,
                         x.first_busy ? 1 : 0, x.accept_ms, x.motion_ms,
                         x.ok ? 1 : 0, x.fault, resultName(x.result));
        }
        std::fclose(f);
        std::printf("\n  CSV → %s\n", o.csv.c_str());
    } else {
        std::fprintf(stderr, "  写 CSV 失败: %s\n", o.csv.c_str());
    }

    // ── 汇总 ──
    int n_close = 0, n_open = 0, busy_first = 0, n_retry = 0;
    double sum_c = 0, sum_o = 0;
    for (const auto& x : steps) {
        if (x.act == 'C') { ++n_close; if (x.ok) sum_c += x.motion_ms; }
        else              { ++n_open;  if (x.ok) sum_o += x.motion_ms; }
        if (x.first_busy) ++busy_first;
        if (x.attempts > 1) ++n_retry;
    }
    std::printf("\n=== 汇总 ===\n");
    std::printf("  闭合 %d 次，平均动作 %.0f ms\n", n_close, n_close ? sum_c / n_close : 0.0);
    std::printf("  张开 %d 次，平均动作 %.0f ms\n", n_open, n_open ? sum_o / n_open : 0.0);
    std::printf("  首次即 BUSY：%d / %zu   需要重试：%d\n", busy_first, steps.size(), n_retry);
    std::printf("  ⇒ 单动作节拍 ≈ %.2f s；完整换向节拍(松+抓) ≈ %.2f s\n",
                (sum_c / (n_close ? n_close : 1) + sum_o / (n_open ? n_open : 1)) / 2000.0,
                (sum_c / (n_close ? n_close : 1) + sum_o / (n_open ? n_open : 1)) / 1000.0);
    return 0;
}

void printPlan(const Options& o) {
    const int frames_per_close = o.send_stop ? 2 : 1;
    const int frames_per_open  = o.send_stop ? 2 : 1;
    std::printf("=== DRY-RUN（不发任何帧）===\n");
    std::printf("  通道 %s   base id %d   模式 %s\n",
                o.channel.c_str(), o.base_id, o.mode.c_str());
    std::printf("  关节驱动: %s\n", o.keep_motors ? "零力矩保活 200Hz（id 1..4）" : "不碰（可能进 Faulted 安全态）");
    if (o.mode == "hall") {
        std::printf("  将发: 心跳 %zu 帧（每 200ms，%.1fs 共约 %d 帧）\n",
                    static_cast<size_t>(o.seconds / hands2can::kHeartbeatSeconds),
                    o.seconds,
                    static_cast<int>(o.seconds / hands2can::kHeartbeatSeconds) + 1);
        std::printf("  将读: 诊断帧 base+3（50Hz，霍尔码）、位置帧 base+1（50Hz，角度）\n");
        std::printf("  不写任何动作命令。风险：最低。\n");
    } else if (o.mode == "cycles") {
        std::printf("  将发: 每周期 Grip×%d + SeekOpen×%d 帧 + 心跳（每 200ms）\n",
                    frames_per_close, frames_per_open);
        std::printf("        Stop 命令: %s\n", o.send_stop ? "发（会刷新固件 jog_stop_tick）" : "不发（推荐）");
        std::printf("        换向前静默: %.2f s\n", o.settle);
        // 单动作理论下限 = 行程(~0.15) + 固件 500ms 无进展判定 = ~0.65
        const double act = o.send_stop ? (0.15 + o.settle + 0.50) : (0.15 + 0.50);
        std::printf("  单动作预计 ≈ %.2f s（行程0.15 + 判定0.50%s）\n",
                    act, o.send_stop ? " + 静默0.35" : "");
        std::printf("  每周期时长 ≈ %.2f(闭合) + %.2f(保压) + %.2f(张开) + %.2f(停留) = %.2f s\n",
                    act, o.hold, act, o.open_hold, 2 * act + o.hold + o.open_hold);
        std::printf("  总时长 ≈ %.1f s（%d 周期）\n",
                    o.cycles * (2 * act + o.hold + o.open_hold), o.cycles);
        std::printf("  风险：手指夹合，务必确认爪口内只有 25mm 板、无手指/线缆。\n");
        std::printf("  ★ 开爪会松开承重夹持：机器人必须已独立支撑（--supported 才能跑\n"
                    "    否则本工具拒绝执行 cycles 模式）\n");
    }
    std::printf("  CSV: %s\n", o.csv.c_str());
    std::printf("\n  加 --confirm 才会真正发送。\n");
}

}  // namespace

int main(int argc, char** argv) {
    Options o;
    if (!parseArgs(argc, argv, &o)) return 2;

    if (o.mode == "cycles" && o.confirm && !o.supported) {
        std::fprintf(stderr,
            "\n拒绝执行：cycles 模式会真的张开手指。若此刻手爪在承重（夹着板吊着机体），\n"
            "张开＝掉落。请先把机器人独立支撑好（吊挂/支架/另一腿着地），再加 --supported。\n\n");
        return 4;
    }
    if (!o.confirm || o.mode == "plan") {
        printPlan(o);
        return 0;
    }

    std::printf("打开 %s ...\n", o.channel.c_str());
    ws::CanBus bus(o.channel, 1000000);
    bus.attachClaw(static_cast<unsigned>(o.base_id));
    if (o.keep_motors) {
        const char* keys[4] = {"3040", "5060", "5060", "3040"};
        for (unsigned id = 1; id <= 4; ++id)
            bus.attachJoint(id, ws::mitModel(keys[id - 1]));
    }
    try {
        bus.start();
    } catch (const std::exception& e) {
        std::fprintf(stderr, "打开 %s 失败: %s\n", o.channel.c_str(), e.what());
        return 3;
    }
    if (o.keep_motors) {
        for (unsigned id = 1; id <= 4; ++id) bus.sendMitTorque(id, 0.0);
        std::printf("已发首帧零力矩保活（id 1..4）\n");
    }

    int rc = 0;
    if (o.mode == "hall")        rc = runHall(o, &bus);
    else if (o.mode == "cycles") rc = runCycles(o, &bus);

    bus.stop();
    return rc;
}
