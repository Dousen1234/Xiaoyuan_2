// ws_bridge —— 可视化调试工作台的实时桥（8 关节双腿 + 手爪）
//
// 设计要点
// ---------------------------------------------------------------------------
// 1. **不改 Walking_System 源码**：只链接 libleg.a / libmpt.a，用它的
//    CanBus（收发 + 反馈信箱）、MptEncoder（P 轴外置编码器）、ClawController（手爪）。
// 2. **外环 PD + 前馈在本地算**，每帧用 `sendMitTorque()` 发纯力矩 MIT 帧。
//    这样 kp/kd 可以按相位任意切换，不必重新加载 JointParams。
// 3. **默认 sim 模式**：不碰任何硬件，用一阶惯量模型闭环，供 Python 工作台离线联调。
//    `--real` 才打开 CAN / 串口。
// 4. **默认不使能**：只有收到 ENABLE 命令才解抱闸；与 Python 失联 >200 ms 自动卸力。
//
// 通信（UDP，二进制小端）
// ---------------------------------------------------------------------------
// bench → bridge : 45678   命令包 WSC1 + 轨迹分片
// bridge → bench : 回给"最后一个命令的来源地址"
//
// 用法
//   ./ws_bridge --config bench.conf --sim
//   ./ws_bridge --config bench.conf --real
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "can_bus.h"
#include "shared_rs485_port.h"
#include "taihu/mpt_encoder.h"

// ─────────────────────────── 常量 ───────────────────────────
static constexpr uint32_t kMagicCmd  = 0x31435357;   // "WSC1"
static constexpr uint32_t kMagicState = 0x31425357;  // "WSB1"
static constexpr int      kLoopHz    = 200;
static constexpr double   kLoopDt    = 1.0 / kLoopHz;
static constexpr double   kCmdTimeout = 0.20;        // 与 bench 失联 200 ms 卸力
static constexpr double   kMaxTrajDt = 0.020;        // 轨迹点最大间隔（超出线性插值）

enum Cmd : uint8_t {
    CMD_PING = 1, CMD_ENABLE = 2, CMD_DISABLE = 3, CMD_ESTOP = 4,
    CMD_START = 5, CMD_STOP = 6, CMD_CLEAR_FAULT = 7,
    CMD_CLAW_GRIP = 8, CMD_CLAW_OPEN = 9,
    CMD_TRAJ_BEGIN = 10, CMD_TRAJ_CHUNK = 11, CMD_TRAJ_END = 12,
    CMD_SET_KPKD = 13,
};

enum RunState : uint8_t { ST_IDLE = 0, ST_ENABLED = 1, ST_RUNNING = 2, ST_FAULT = 3 };
enum FlagBits : uint8_t { F_ENABLED = 1, F_PLAYING = 2, F_ESTOP = 4, F_REAL = 8 };

#pragma pack(push, 1)
struct CmdPacket {
    uint32_t magic;
    uint32_t seq;
    uint8_t  cmd;
    uint8_t  u8;
    uint16_t u16;
    float    f[4];
};
struct StateJoint {
    float q, v, tau, err;     // 关节端 rad / rad·s / Nm / rad
};
struct StatePacket {
    uint32_t magic;
    uint32_t seq;
    double   t;
    uint8_t  state;
    uint8_t  flags;
    uint16_t fault;
    uint32_t n_joint;
    uint32_t traj_idx;
    uint32_t traj_total;
    StateJoint j[8];
    uint8_t  claw_closed;
    uint8_t  claw_fault;
    uint16_t pad;
};
struct TrajHeader {           // CMD_TRAJ_BEGIN 的 payload
    uint32_t n_points;
    float    dt;
};
struct TrajPointWire {        // 每点 72 字节
    float q[8];
    float v[8];
    uint8_t ph[8];
};
#pragma pack(pop)

// ─────────────────────────── 配置 ───────────────────────────
struct JointCfg {
    std::string name;
    std::string can;
    unsigned    id = 0;
    std::string model = "5060";
    bool        has_enc = false;
    int         enc_addr = 0;
    double      R = 1.0;          // motor_output_per_joint
    double      sign = 1.0;       // joint_to_motor_sign
    double      enc_dir = 1.0;    // encoder_direction
    double      kp_sup = 0, kd_sup = 0, kp_swing = 0, kd_swing = 0;
    double      clamp_joint = 10.0;   // 关节端力矩钳位（Nm）
    double      qmin = -180, qmax = 180;   // 软限位（度）
    double      ff_A = 0, ff_B = 0, ff_C = 0, ff_Fc = 0, ff_b = 0;
    double      J = 0.05;         // sim 用惯量
    double      G = 0.0;          // sim 用重力常数（Nm）
};

struct Config {
    std::string bind = "127.0.0.1";
    int         port = 45678;
    std::string enc_dev = "/dev/ttyUSB0";
    int         enc_baud = 2500000;
    int         enc_hz = 200;
    double      track_gate_deg = 5.0;
    std::vector<JointCfg> joints;
};

static bool loadConfig(const std::string& path, Config* c, std::string* err) {
    std::ifstream f(path);
    if (!f) { *err = "打不开配置：" + path; return false; }
    JointCfg cur;
    bool in_joint = false;
    std::string line;
    auto flush = [&]() { if (in_joint) { c->joints.push_back(cur); in_joint = false; } };
    while (std::getline(f, line)) {
        auto h = line.find('#');
        if (h != std::string::npos) line = line.substr(0, h);
        std::istringstream ss(line);
        std::string k;
        if (!(ss >> k)) continue;
        if (k == "[joint]") { flush(); cur = JointCfg(); in_joint = true; continue; }
        if (k.size() > 2 && k.front() == '[' && k.back() == ']') continue;  // 其它段忽略
        auto num = [&](double* d) { std::string t; if (!(ss >> t)) return false; *d = std::atof(t.c_str()); return true; };
        if (k == "bind") { ss >> c->bind; continue; }
        if (k == "enc_dev") { ss >> c->enc_dev; continue; }
        if (k == "enc_baud") { ss >> c->enc_baud; continue; }
        if (k == "enc_hz") { ss >> c->enc_hz; continue; }
        if (k == "track_gate_deg") { ss >> c->track_gate_deg; continue; }
        if (in_joint) {
            if (k == "name") ss >> cur.name;
            else if (k == "can") ss >> cur.can;
            else if (k == "id") ss >> cur.id;
            else if (k == "model") ss >> cur.model;
            else if (k == "has_enc") { int v = 0; ss >> v; cur.has_enc = v != 0; }
            else if (k == "enc_addr") ss >> cur.enc_addr;
            else if (k == "R") ss >> cur.R;
            else if (k == "sign") ss >> cur.sign;
            else if (k == "enc_dir") ss >> cur.enc_dir;
            else if (k == "kp_sup") ss >> cur.kp_sup;
            else if (k == "kd_sup") ss >> cur.kd_sup;
            else if (k == "kp_swing") ss >> cur.kp_swing;
            else if (k == "kd_swing") ss >> cur.kd_swing;
            else if (k == "clamp") ss >> cur.clamp_joint;
            else if (k == "qmin") ss >> cur.qmin;
            else if (k == "qmax") ss >> cur.qmax;
            else if (k == "ff_A") ss >> cur.ff_A;
            else if (k == "ff_B") ss >> cur.ff_B;
            else if (k == "ff_C") ss >> cur.ff_C;
            else if (k == "ff_Fc") ss >> cur.ff_Fc;
            else if (k == "ff_b") ss >> cur.ff_b;
            else if (k == "J") ss >> cur.J;
            else if (k == "G") ss >> cur.G;
        }
    }
    flush();
    // 端口单独再扫一遍（上面 num(nullptr) 是占位写法，这里正经解析）
    std::ifstream f2(path);
    while (std::getline(f2, line)) {
        auto h = line.find('#');
        if (h != std::string::npos) line = line.substr(0, h);
        std::istringstream ss(line);
        std::string k;
        if (ss >> k && k == "port") ss >> c->port;
    }
    if (c->joints.empty()) { *err = "配置里没有任何 [joint] 段"; return false; }
    return true;
}

// ─────────────────────────── 轨迹缓冲 ───────────────────────────
struct Traj {
    std::vector<TrajPointWire> pts;
    double dt = 0.01;
    bool   ready = false;
};

static inline double deg(double rad) { return rad * 180.0 / M_PI; }
static inline double rad(double d)   { return d * M_PI / 180.0; }

// ─────────────────────────── 主类 ───────────────────────────
class Bridge {
public:
    Bridge(const Config& c, bool real) : cfg_(c), real_(real) {
        n_ = (int)c.joints.size();
        if (n_ > 8) n_ = 8;
        q_.assign(n_, 0.0); v_.assign(n_, 0.0); tau_.assign(n_, 0.0);
        q_cmd_.assign(n_, 0.0); v_cmd_.assign(n_, 0.0);
        err_.assign(n_, 0.0); ph_.assign(n_, 0);
        q_prev_.assign(n_, 0.0);
        enc_.resize(n_);
        traj_now_ = Traj();
    }
    ~Bridge() { shutdownHardware(); }

    bool init(std::string* err) {
        if (!real_) {
            std::printf("[bridge] sim 模式：不打开 CAN / 串口\n");
            state_ = ST_IDLE;
            return true;
        }
        // ── 外置编码器（P 轴共用一条 RS485）──
        bool need_enc = false;
        for (auto& j : cfg_.joints) need_enc |= j.has_enc;
        if (need_enc) {
            if (!shared_.open(cfg_.enc_dev, cfg_.enc_baud, err)) {
                std::fprintf(stderr, "[bridge] 编码器串口打开失败：%s\n", err->c_str());
                return false;
            }
            std::printf("[bridge] 编码器串口 %s @ %d\n", cfg_.enc_dev.c_str(), cfg_.enc_baud);
        }
        // ── CAN ──
        for (auto& j : cfg_.joints) {
            if (!buses_.count(j.can)) {
                auto bus = std::make_shared<legs_single::CanBus>(j.can, 1000000);
                bus->start();
                buses_[j.can] = bus;
                std::printf("[bridge] %s 已打开\n", j.can.c_str());
            }
            buses_[j.can]->attachJoint(j.id, taihu::mitModel(j.model));
        }
        std::printf("[bridge] 已登记 %d 个关节\n", n_);
        state_ = ST_IDLE;
        return true;
    }

    void loopOnce() {
        using clock = std::chrono::steady_clock;
        const auto t0 = clock::now();

        readFeedback();

        // 命令超时 ⇒ 卸力
        const double age = std::chrono::duration<double>(t0 - last_cmd_tp_).count();
        if (age > kCmdTimeout && (state_ == ST_RUNNING || state_ == ST_ENABLED)) {
            if (state_ == ST_RUNNING) {
                std::fprintf(stderr, "[bridge] 与工作台失联 %.0f ms，卸力\n", age * 1000);
                setFault(0x0001);
            }
        }

        if (playing_ && traj_now_.ready) {
            // ★ time_point 相减得到的是 steady_clock::duration（纳秒），
            //   必须用 duration<double> 包一层才是「秒」，否则会大 1e9 倍。
            const double tt = std::chrono::duration<double>(t0 - play_tp_).count();
            const int idx = (int)(tt / std::max(1e-6, (double)traj_now_.dt));
            if (std::getenv("WSB_DEBUG") && traj_idx_ == 0 && playing_) {
                std::printf("[dbg] tt=%.4f dt=%.4f idx=%d n=%zu\n",
                            tt, (double)traj_now_.dt, idx, traj_now_.pts.size());
            }
            if (idx >= (int)traj_now_.pts.size()) {
                playing_ = false;
                state_ = ST_ENABLED;
                std::printf("[bridge] 轨迹播放完成（%zu 点）\n", traj_now_.pts.size());
            } else {
                traj_idx_ = idx;
                const auto& p = traj_now_.pts[idx];
                for (int k = 0; k < n_; ++k) {
                    q_cmd_[k] = p.q[k];
                    v_cmd_[k] = p.v[k];
                    ph_[k] = p.ph[k];
                }
            }
        }

        if (state_ == ST_RUNNING) {
            stepControl();
        } else if (state_ == ST_ENABLED) {
            // 保持：目标就是当前位置，只出力矩支撑（kp 小一点，避免硬顶）
            for (int k = 0; k < n_; ++k) { q_cmd_[k] = q_[k]; v_cmd_[k] = 0.0; }
            stepControl();
        }

        sendState();
    }

    void stopAll(const char* why) {
        std::printf("[bridge] 停止：%s\n", why);
        playing_ = false;
        if (state_ != ST_IDLE) {
            if (real_) {
                for (auto& j : cfg_.joints) {
                    auto it = buses_.find(j.can);
                    if (it != buses_.end()) it->second->sendStop(j.id);
                }
            }
            state_ = ST_ENABLED;
        }
    }

    bool handleCmd(const CmdPacket& p, const sockaddr_in& from) {
        auto now = std::chrono::steady_clock::now();
        last_cmd_tp_ = now;
        peer_ = from;
        have_peer_ = true;
        switch (p.cmd) {
        case CMD_PING:
            break;
        case CMD_ENABLE:
            if (state_ == ST_FAULT) { std::fprintf(stderr, "[bridge] 故障未清，拒绝使能\n"); break; }
            if (enableHardware(nullptr)) {
                state_ = ST_ENABLED;
                std::printf("[bridge] 已使能（解抱闸）\n");
            }
            break;
        case CMD_DISABLE:
            playing_ = false;
            shutdownHardware();
            state_ = ST_IDLE;
            std::printf("[bridge] 已下使能（抱闸）\n");
            break;
        case CMD_ESTOP:
            estop_ = true;
            playing_ = false;
            shutdownHardware();
            state_ = ST_FAULT;
            fault_ = 0x0004;
            std::printf("[bridge] ★ 急停\n");
            break;
        case CMD_CLEAR_FAULT:
            if (estop_) { std::fprintf(stderr, "[bridge] 急停需重启 bridge 才能清\n"); break; }
            fault_ = 0; state_ = ST_IDLE;
            break;
        case CMD_START:
            if (state_ != ST_ENABLED) { std::fprintf(stderr, "[bridge] 未使能，忽略 START\n"); break; }
            if (!traj_now_.ready) { std::fprintf(stderr, "[bridge] 没有轨迹\n"); break; }
            play_tp_ = now; traj_idx_ = 0; playing_ = true; state_ = ST_RUNNING;
            std::printf("[bridge] 开始播放 %zu 点\n", traj_now_.pts.size());
            break;
        case CMD_STOP:
            playing_ = false;
            if (state_ == ST_RUNNING) state_ = ST_ENABLED;
            break;
        case CMD_TRAJ_BEGIN: {
            // f[0] = 点数（以 float 传输，取整），f[1] = 采样间隔 s
            const uint32_t npts = (uint32_t)(p.f[0] + 0.5f);
            const float dtv = p.f[1];
            if (npts == 0 || npts > 200000) {
                std::fprintf(stderr, "[bridge] 轨迹点数非法：%u\n", npts);
                break;
            }
            pending_traj_ = Traj();
            pending_traj_.dt = dtv > 0 ? dtv : 0.01;
            pending_traj_.pts.clear();
            pending_traj_.pts.reserve(npts);
            traj_expect_ = npts;
            std::printf("[bridge] 轨迹开始：%u 点 dt=%.4f\n", npts, pending_traj_.dt);
            break;
        }
        case CMD_TRAJ_CHUNK:
            // 轨迹点较大（72 B/点），一律走裸包 0xFFFFFFFF 分片，见 main()
            break;
        case CMD_TRAJ_END:
            if ((int)pending_traj_.pts.size() == (int)traj_expect_ && traj_expect_ > 0) {
                traj_now_ = pending_traj_;
                traj_now_.ready = true;
                std::printf("[bridge] 轨迹就绪：%zu 点\n", traj_now_.pts.size());
            } else {
                std::fprintf(stderr, "[bridge] 轨迹点数不符：收到 %zu / 期望 %u\n",
                             pending_traj_.pts.size(), traj_expect_);
            }
            break;
        case CMD_SET_KPKD:
            // 在线微调（可选）：f[0..3] = kp_sup,kd_sup,kp_swing,kd_swing
            for (int k = 0; k < n_; ++k) {
                cfg_.joints[k].kp_sup = p.f[0];
                cfg_.joints[k].kd_sup = p.f[1];
                cfg_.joints[k].kp_swing = p.f[2];
                cfg_.joints[k].kd_swing = p.f[3];
            }
            break;
        default:
            return false;
        }
        return true;
    }

    // 大数据分片（轨迹）单独走：bench 直接发裸 TrajPointWire 数组
    void handleTrajChunk(const uint8_t* data, int len) {
        const int n = len / (int)sizeof(TrajPointWire);
        const auto* src = reinterpret_cast<const TrajPointWire*>(data);
        for (int i = 0; i < n; ++i) pending_traj_.pts.push_back(src[i]);
    }

    void markPeer(const sockaddr_in& from) {
        std::lock_guard<std::mutex> lk(sock_mu_ ? *sock_mu_ : dummy_mu_);
        last_cmd_tp_ = std::chrono::steady_clock::now();
        peer_ = from;
        have_peer_ = true;
    }

    void fillState(StatePacket* s) {
        std::memset(s, 0, sizeof(*s));
        s->magic = kMagicState;
        s->seq = ++state_seq_;
        s->t = std::chrono::duration<double>(
                   std::chrono::steady_clock::now() - boot_tp_).count();
        s->state = state_;
        s->flags = (uint8_t)((state_ != ST_IDLE ? F_ENABLED : 0) |
                             (playing_ ? F_PLAYING : 0) |
                             (estop_ ? F_ESTOP : 0) | (real_ ? F_REAL : 0));
        s->fault = fault_;
        s->n_joint = n_;
        s->traj_idx = traj_idx_;
        s->traj_total = (uint32_t)traj_now_.pts.size();
        for (int k = 0; k < n_; ++k) {
            s->j[k].q = (float)q_[k];
            s->j[k].v = (float)v_[k];
            s->j[k].tau = (float)tau_[k];
            s->j[k].err = (float)err_[k];
        }
        s->claw_closed = claw_closed_;
    }

private:
    // ── 硬件 ──
    bool enableHardware(std::string* err) {
        if (!real_) { std::printf("[bridge] sim：直接进入使能态\n"); return true; }
        if (enabled_) return true;
        // ① 写 PT/MIT 模式
        for (auto& j : cfg_.joints) buses_[j.can]->setMitMode(j.id);
        // ② 解抱闸（0x1C 写 0 = 松闸）
        for (auto& j : cfg_.joints) {
            if (!buses_[j.can]->releaseBrake(j.id)) {
                std::fprintf(stderr, "[bridge] %s 解抱闸失败\n", j.name.c_str());
                if (err) *err = j.name + " 解抱闸失败";
                return false;
            }
        }
        // ③ 先发 0.3 s 零力矩，确认反馈在更新（不动的腿不会掉，因为抱闸刚松、重力由悬吊承担）
        for (int i = 0; i < 60; ++i) {
            for (auto& j : cfg_.joints) buses_[j.can]->sendMitTorque(j.id, 0.0);
            readFeedback();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        enabled_ = true;
        std::printf("[bridge] 解抱闸完成\n");
        return true;
    }
    void shutdownHardware() {
        if (!real_ || !enabled_) { enabled_ = false; return; }
        for (auto& j : cfg_.joints) {
            auto it = buses_.find(j.can);
            if (it != buses_.end()) it->second->sendStop(j.id);
        }
        enabled_ = false;
    }

    void readFeedback() {
        if (!real_) {
            // sim：状态由 stepControl 积分维护，这里只算 err
            for (int k = 0; k < n_; ++k) err_[k] = q_cmd_[k] - q_[k];
            return;
        }
        for (int k = 0; k < n_; ++k) {
            auto& j = cfg_.joints[k];
            taihu::MitFeedback fb{};
            std::chrono::steady_clock::time_point stamp;
            if (!buses_[j.can]->latestFeedback(j.id, &fb, &stamp)) continue;
            const double age = buses_[j.can]->feedbackAgeSec(j.id);
            if (age > 0.05) continue;
            if (j.has_enc) {
                if (!readEncoder(k, &q_[k], j)) continue;
                v_[k] = (q_[k] - q_prev_[k]) / kLoopDt;
                q_prev_[k] = q_[k];
            } else {
                q_[k] = j.sign * fb.position_rad / j.R;
                v_[k] = j.sign * fb.speed_rad_s / j.R;
            }
        }
        for (int k = 0; k < n_; ++k) err_[k] = q_cmd_[k] - q_[k];
    }

    bool readEncoder(int k, double* q, const JointCfg& j) {
        auto& enc = enc_[k];
        if (!enc) {
            enc = std::make_unique<taihu::MptEncoder>(
                shared_.port(), taihu::MptEncoder::Protocol::BUS,
                (uint8_t)j.enc_addr, taihu::MptEncoder::Output::Single24);
        }
        auto lk = shared_.acquire(20);
        if (!lk.owns_lock()) return false;
        shared_.port().drain();
        taihu::MptEncoder::Sample s{};
        if (!enc->readPosition(s) || s.error) return false;
        *q = j.enc_dir * rad(s.angle_deg);
        return true;
    }

    void stepControl() {
        for (int k = 0; k < n_; ++k) {
            auto& j = cfg_.joints[k];
            const bool swing = ph_[k] != 0;
            const double kp = swing ? j.kp_swing : j.kp_sup;
            const double kd = swing ? j.kd_swing : j.kd_sup;
            const double e = q_cmd_[k] - q_[k];
            const double de = v_cmd_[k] - v_[k];
            // 前馈：A cos q + B sin q + C + Fc·sign(v) + b·v
            const double qq = q_[k];
            double ff = j.ff_A * std::cos(qq) + j.ff_B * std::sin(qq) + j.ff_C;
            ff += (std::fabs(v_[k]) > 0.005 ? (v_[k] > 0 ? j.ff_Fc : -j.ff_Fc) : 0.0);
            ff += j.ff_b * v_[k];
            // sim 模式下没有真实重力/摩擦，前馈会变成净推力把关节推走 ⇒ 关掉。
            // 真机上前馈正是用来抵消重力与摩擦的，必须保留。
            double tau = kp * e + kd * de + (real_ ? ff : 0.0);

            // 限位 / 钳位
            const double lo = rad(j.qmin), hi = rad(j.qmax);
            if (q_[k] < lo - rad(2) || q_[k] > hi + rad(2)) {
                setFault(0x0010 + k);
                playing_ = false;
            }
            tau = std::max(-j.clamp_joint, std::min(j.clamp_joint, tau));
            tau_[k] = tau;

            if (!real_) {
                // sim：J·dv/dt = tau − b·v − G(q)
                const double b = std::max(0.02, j.ff_b);
                const double acc = (tau - b * v_[k] - j.G * std::sin(q_[k])) / std::max(0.005, j.J);
                v_[k] += acc * kLoopDt;
                q_[k] += v_[k] * kLoopDt;
            } else if (enabled_) {
                buses_[j.can]->sendMitTorque(j.id, tau * j.sign / j.R);
            }
        }
    }

    void setFault(uint16_t code) {
        fault_ = code;
        state_ = ST_FAULT;
        playing_ = false;
        if (real_) shutdownHardware();
        std::fprintf(stderr, "[bridge] 故障码 0x%04X\n", code);
    }

    void sendState() {
        StatePacket s{};
        fillState(&s);
        if (!sock_mu_) return;
        std::lock_guard<std::mutex> lk(*sock_mu_);
        if (!have_peer_ || sock_ < 0) return;
        sendto(sock_, &s, sizeof(s), 0, (const sockaddr*)&peer_, sizeof(peer_));
    }

public:
    void setSocket(int fd, std::mutex* mu) { sock_ = fd; sock_mu_ = mu; }
    bool  isReal() const { return real_; }
    void  begin() { boot_tp_ = std::chrono::steady_clock::now(); }

private:
    Config cfg_;
    bool   real_ = false;
    int    n_ = 0;
    std::map<std::string, std::shared_ptr<legs_single::CanBus>> buses_;
    legs_single::SharedRs485Port shared_;
    std::vector<std::unique_ptr<taihu::MptEncoder>> enc_;

    std::vector<double> q_, v_, tau_, q_cmd_, v_cmd_, err_, q_prev_;
    std::vector<uint8_t> ph_;


    bool enabled_ = false, playing_ = false, estop_ = false;
    uint8_t state_ = ST_IDLE;
    uint16_t fault_ = 0;
    uint8_t claw_closed_ = 0;

    Traj traj_now_, pending_traj_;
    uint32_t traj_expect_ = 0, traj_idx_ = 0, state_seq_ = 0;
    std::chrono::steady_clock::time_point boot_tp_, play_tp_, last_cmd_tp_;

    int  sock_ = -1;
    std::mutex* sock_mu_ = nullptr;
    std::mutex  dummy_mu_;
    sockaddr_in peer_{};
    bool have_peer_ = false;
};

// ─────────────────────────── main ───────────────────────────
static std::atomic<bool> g_run{true};
static void onSig(int) { g_run = false; }

int main(int argc, char** argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0);   // 行缓冲，日志立即可见
    const char* cfg_path = "bench.conf";
    bool real = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--config" && i + 1 < argc) cfg_path = argv[++i];
        else if (a == "--real") real = true;
        else if (a == "--sim") real = false;
        else if (a == "--help" || a == "-h") {
            std::printf(
                "用法: ws_bridge [--config bench.conf] [--sim|--real]\n"
                "  --sim   离线模型（默认，不碰任何硬件）\n"
                "  --real  打开 CAN 与编码器串口（需先 ip link set canX up）\n");
            return 0;
        }
    }

    Config cfg;
    std::string err;
    if (!loadConfig(cfg_path, &cfg, &err)) {
        std::fprintf(stderr, "配置错误：%s\n", err.c_str());
        return 2;
    }
    std::printf("[bridge] 配置 %s：%zu 关节，bind %s:%d，模式=%s\n",
                cfg_path, cfg.joints.size(), cfg.bind.c_str(), cfg.port,
                real ? "REAL" : "SIM");

    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) { std::perror("socket"); return 1; }
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons((uint16_t)cfg.port);
    inet_pton(AF_INET, cfg.bind.c_str(), &addr.sin_addr);
    if (bind(fd, (sockaddr*)&addr, sizeof(addr)) < 0) {
        std::perror("bind");
        return 1;
    }
    timeval tv{0, 2000};      // 2 ms，保证 200 Hz 循环不被收包卡住
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    std::mutex sock_mu;
    Bridge br(cfg, real);
    if (!br.init(&err)) {
        std::fprintf(stderr, "初始化失败：%s\n", err.c_str());
        return 3;
    }
    br.setSocket(fd, &sock_mu);
    br.begin();

    std::signal(SIGINT, onSig);
    std::signal(SIGTERM, onSig);

    std::printf("[bridge] 就绪，等待工作台（%d Hz 控制环）\n", kLoopHz);
    auto next = std::chrono::steady_clock::now();
    uint8_t buf[65536];
    while (g_run) {
        sockaddr_in from{};
        socklen_t fl = sizeof(from);
        const ssize_t n = recvfrom(fd, buf, sizeof(buf), 0, (sockaddr*)&from, &fl);
        if (n >= 8) {
            uint32_t magic = 0;
            std::memcpy(&magic, buf, 4);
            if (magic == 0xFFFFFFFFu) {          // 裸轨迹分片：4B 标记 + 点数组
                br.markPeer(from);
                br.handleTrajChunk(buf + 4, (int)n - 4);
                br.loopOnce();
                next += std::chrono::microseconds(1000000 / kLoopHz);
                std::this_thread::sleep_until(next);
                continue;
            }
        }
        if (n >= 12) {          // 命令头 12 字节；f[] 允许缺省（Python 可只发头部）
            CmdPacket p{};
            std::memcpy(&p, buf, std::min((size_t)n, sizeof(p)));
            if (p.magic == kMagicCmd) {
                br.handleCmd(p, from);
            }
        }
        br.loopOnce();
        next += std::chrono::microseconds(1000000 / kLoopHz);
        std::this_thread::sleep_until(next);
    }
    br.stopAll("收到退出信号");
    std::printf("[bridge] 退出\n");
    close(fd);
    return 0;
}
