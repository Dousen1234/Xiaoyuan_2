/**
 * @file encoder_load_probe.cpp
 * @brief 带载 RS485 读取链探针 —— 复现主程序读取路径并检测「陈旧帧/时间倒退」。
 *
 * 背景：legs_two_claw 故障运行中 A2 出现单帧位置倒退（Δqa<0 而电机端前进），
 * 怀疑是 sendReadRequest()/receiveSample() 失败后迟到应答被下一轮当新帧
 * （CRC 合法但数据陈旧）。本工具用与 JointController::encoderLoop 完全相同的
 * 代码路径（drain → sendReadRequest → receiveSample(6ms)）+ 共享总线锁
 * （timeout×2）复现 4 台 200Hz 轮询，逐帧记录：
 *   - RTT（请求→接收完成）、等锁耗时、dt（相邻样本 stamp 差）
 *   - 失败分类：等锁超时 / 发送失败 / 接收超时 / CRC 错
 *   - 角度倒退事件（相对上一成功帧，带 0.03° 死区排除静止噪声）
 *
 * 两种模式：
 *   独立模式（默认）：本进程自己开串口、起 4 个轮询线程。
 *     ⚠ 与主控制程序互斥！主程序运行时严禁使用独立模式（会互相偷字节）。
 *   --load-only 模式：不开串口、不发请求，只产生 CPU/USB 负载，
 *     用于配合「主程序内探针」做带载对照（主程序侧统计由 DataLogger 输出）。
 *
 * 安全边界：只发 BUS op=00（读位置），绝不写 Flash、绝不碰 CAN。
 *
 * 用法：
 *   ./build/bin/encoder_load_probe [--dev /dev/ttyUSB0] [--baud 2500000]
 *       [--addrs 1,2,3,4] [--hz 200] [--seconds 30] [--timeout-ms 6]
 *       [--out probe.csv]
 *   ./build/bin/encoder_load_probe --load-only [--threads 4] [--seconds 60]
 */

#include "taihu/mpt_encoder.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using Clock = std::chrono::steady_clock;
using taihu::MptEncoder;

namespace {

double wrapDeg(double d) {
    while (d > 180.0) d -= 360.0;
    while (d <= -180.0) d += 360.0;
    return d;
}

struct Stats {
    std::vector<double> v;
    void add(double x) { v.push_back(x); }
    void fin() { std::sort(v.begin(), v.end()); }
    double pct(double p) const {
        if (v.empty()) return 0.0;
        size_t i = static_cast<size_t>(std::llround(p / 100.0 * (v.size() - 1)));
        return v[std::min(i, v.size() - 1)];
    }
    double mx() const { return v.empty() ? 0.0 : v.back(); }
    void print(const char* tag) const {
        std::printf("  %-14s n=%-6zu p50=%7.3f p90=%7.3f p99=%7.3f max=%8.3f (ms)\n",
                    tag, v.size(), pct(50), pct(90), pct(99), mx());
    }
};

struct Options {
    std::string dev = "/dev/ttyUSB0";
    int baud = 2500000;
    std::vector<int> addrs{1, 2, 3, 4};
    double hz = 200.0;
    double seconds = 30.0;
    int timeout_ms = 6;
    std::string out = "encoder_load_probe.csv";
    bool load_only = false;
    int load_threads = 4;
};

Options parseArgs(int argc, char** argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&](const char* name) -> std::string {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "%s 缺参数\n", name);
                std::exit(1);
            }
            return argv[++i];
        };
        if (a == "--dev") o.dev = next("--dev");
        else if (a == "--baud") o.baud = std::atoi(next("--baud").c_str());
        else if (a == "--addrs") {
            o.addrs.clear();
            std::string s = next("--addrs");
            size_t pos = 0;
            while (pos < s.size()) {
                size_t comma = s.find(',', pos);
                o.addrs.push_back(std::atoi(s.substr(pos, comma - pos).c_str()));
                if (comma == std::string::npos) break;
                pos = comma + 1;
            }
        }
        else if (a == "--hz") o.hz = std::atof(next("--hz").c_str());
        else if (a == "--seconds") o.seconds = std::atof(next("--seconds").c_str());
        else if (a == "--timeout-ms") o.timeout_ms = std::atoi(next("--timeout-ms").c_str());
        else if (a == "--out") o.out = next("--out");
        else if (a == "--load-only") o.load_only = true;
        else if (a == "--threads") o.load_threads = std::atoi(next("--threads").c_str());
        else if (a == "--help" || a == "-h") {
            std::printf("用法见文件头注释。独立模式与主控制程序互斥！\n");
            std::exit(0);
        }
        else {
            std::fprintf(stderr, "未知参数 %s\n", a.c_str());
            std::exit(1);
        }
    }
    return o;
}

// ---------------------------------------------------------------- 负载模式
int runLoadOnly(const Options& o) {
    std::printf("==== 负载模式：%d 线程 CPU 自旋 %.0f s（不开串口，不发请求）====\n",
                o.load_threads, o.seconds);
    std::atomic<bool> stop{false};
    std::vector<std::thread> workers;
    for (int k = 0; k < o.load_threads; ++k) {
        workers.emplace_back([&stop] {
            volatile double x = 1.000001;
            while (!stop.load(std::memory_order_relaxed)) {
                for (int i = 0; i < 100000; ++i) x = x * 1.000001 + 1e-9;
            }
            (void)x;
        });
    }
    std::this_thread::sleep_for(std::chrono::duration<double>(o.seconds));
    stop.store(true);
    for (auto& t : workers) t.join();
    std::printf("负载结束。\n");
    return 0;
}

// ---------------------------------------------------------------- 探针主体
struct PerAddr {
    Stats rtt, lock_wait, dt;
    long attempts = 0, ok = 0;
    long fail_lock = 0, fail_send = 0, fail_recv = 0;
    long backward = 0;
    double worst_backward_deg = 0.0;
    double max_abs_speed_dps = 0.0;
};

int runProbe(const Options& o) {
    std::printf("==== 带载读取链探针（只读 BUS op=00）====\n");
    std::printf("dev=%s baud=%d addrs=", o.dev.c_str(), o.baud);
    for (int a : o.addrs) std::printf("%d ", a);
    std::printf(" hz=%.0f seconds=%.0f timeout=%dms\n", o.hz, o.seconds, o.timeout_ms);
    std::printf("⚠ 确认主控制程序（demo/键盘工具等）没有在跑！两个进程读同一总线会互相偷字节。\n\n");

    taihu::Rs485Port port;
    std::string err;
    if (!port.open(o.dev, o.baud, &err)) {
        std::fprintf(stderr, "打开 %s 失败：%s\n", o.dev.c_str(), err.c_str());
        return 1;
    }
    std::timed_mutex bus_mutex;

    const size_t n = o.addrs.size();
    std::vector<std::unique_ptr<MptEncoder>> encs;
    for (int a : o.addrs)
        encs.push_back(std::make_unique<MptEncoder>(
            port, MptEncoder::Protocol::BUS, static_cast<uint8_t>(a),
            MptEncoder::Output::Single24));

    // 连通性预检：每台读 1 次，失败直接报错（避免整段统计全是超时）。
    for (size_t k = 0; k < n; ++k) {
        auto lock = std::unique_lock<std::timed_mutex>(bus_mutex);
        MptEncoder::Sample s{};
        const bool ok = encs[k]->readPosition(s);
        lock.unlock();
        std::printf("  addr %d 预检：%s%s\n", o.addrs[k], ok ? "OK" : "FAIL ",
                    ok ? "" : encs[k]->lastError().c_str());
        if (!ok) {
            std::fprintf(stderr, "addr %d 不通，中止。检查供电/接线/地址。\n", o.addrs[k]);
            port.close();
            return 2;
        }
    }
    std::printf("\n");

    std::ofstream csv(o.out);
    if (!csv) {
        std::fprintf(stderr, "无法写 %s\n", o.out.c_str());
        port.close();
        return 1;
    }
    csv << "addr,t_s,seq,status,rtt_ms,lock_ms,dt_ms,angle_deg,delta_deg,err\n";
    std::mutex csv_mutex;

    std::vector<PerAddr> stats(n);
    std::atomic<bool> stop{false};
    const auto t_start = Clock::now();
    const auto period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / o.hz));

    std::vector<std::thread> threads;
    for (size_t k = 0; k < n; ++k) {
        threads.emplace_back([&, k] {
            auto& enc = *encs[k];
            auto& st = stats[k];
            const int addr = o.addrs[k];
            bool have_prev = false;
            double prev_angle = 0.0;
            Clock::time_point prev_stamp{};
            long seq = 0;
            auto tick = Clock::now();
            while (!stop.load(std::memory_order_relaxed)) {
                ++st.attempts;
                ++seq;
                const auto t_req = Clock::now();
                const double t_s =
                    std::chrono::duration<double>(t_req - t_start).count();

                // —— 与 encoderLoop 相同：锁 timeout×2，整对原子 ——
                const auto t_lock0 = Clock::now();
                std::unique_lock<std::timed_mutex> lock(
                    bus_mutex, std::defer_lock);
                const bool got = lock.try_lock_for(
                    std::chrono::milliseconds(o.timeout_ms * 2));
                const double lock_ms =
                    std::chrono::duration<double, std::milli>(
                        Clock::now() - t_lock0).count();
                if (!got) {
                    ++st.fail_lock;
                    std::lock_guard<std::mutex> g(csv_mutex);
                    csv << addr << ',' << t_s << ',' << seq
                        << ",lock_fail,,,,,,\n";
                    tick += period;
                    if (tick < Clock::now()) tick = Clock::now() + period;
                    std::this_thread::sleep_until(tick);
                    continue;
                }
                st.lock_wait.add(lock_ms);

                const bool sent = enc.sendReadRequest();
                MptEncoder::Sample s{};
                const bool received =
                    sent && enc.receiveSample(s, o.timeout_ms);
                lock.unlock();

                if (!sent) {
                    ++st.fail_send;
                    std::lock_guard<std::mutex> g(csv_mutex);
                    csv << addr << ',' << t_s << ',' << seq
                        << ",send_fail,,,,,," << enc.lastError() << '\n';
                } else if (!received) {
                    ++st.fail_recv;
                    std::lock_guard<std::mutex> g(csv_mutex);
                    csv << addr << ',' << t_s << ',' << seq
                        << ",recv_fail,,,,,," << enc.lastError() << '\n';
                } else {
                    ++st.ok;
                    const double rtt_ms =
                        std::chrono::duration<double, std::milli>(
                            s.stamp - t_req).count();
                    st.rtt.add(rtt_ms);
                    double dt_ms = 0.0, delta = 0.0;
                    if (have_prev) {
                        dt_ms = std::chrono::duration<double, std::milli>(
                                    s.stamp - prev_stamp).count();
                        st.dt.add(dt_ms);
                        delta = wrapDeg(s.angle_deg - prev_angle);
                        if (dt_ms > 0.1) {
                            const double dps = std::abs(delta) / (dt_ms / 1000.0);
                            st.max_abs_speed_dps =
                                std::max(st.max_abs_speed_dps, dps);
                        }
                        // 倒退检测：0.03° 死区 ≈ 静止噪声量级（24bit 分辨率
                        // 0.00002°，实测静止 rms 远小于 0.03°）。
                        if (delta < -0.03) {
                            ++st.backward;
                            st.worst_backward_deg =
                                std::min(st.worst_backward_deg, delta);
                            std::printf(
                                "[倒退] addr=%d t=%.3fs Δ=%+.4f° dt=%.2fms "
                                "rtt=%.3fms angle=%.4f°\n",
                                addr, t_s, delta, dt_ms, rtt_ms, s.angle_deg);
                        }
                    }
                    have_prev = true;
                    prev_angle = s.angle_deg;
                    prev_stamp = s.stamp;
                    std::lock_guard<std::mutex> g(csv_mutex);
                    csv << addr << ',' << t_s << ',' << seq << ",ok," << rtt_ms
                        << ',' << lock_ms << ',' << dt_ms << ',' << s.angle_deg
                        << ',' << delta << ",\n";
                }
                tick += period;
                if (tick < Clock::now()) tick = Clock::now() + period;
                std::this_thread::sleep_until(tick);
            }
        });
    }

    std::this_thread::sleep_for(std::chrono::duration<double>(o.seconds));
    stop.store(true);
    for (auto& t : threads) t.join();
    csv.close();
    port.close();

    std::printf("\n==== 统计（%.0f s）====\n", o.seconds);
    for (size_t k = 0; k < n; ++k) {
        auto& st = stats[k];
        st.rtt.fin(); st.lock_wait.fin(); st.dt.fin();
        std::printf("\naddr %d：尝试 %ld 成功 %ld（%.2f%%）\n", o.addrs[k],
                    st.attempts, st.ok, 100.0 * st.ok / std::max(1L, st.attempts));
        std::printf("  失败：等锁 %ld  发送 %ld  接收(超时/CRC) %ld\n",
                    st.fail_lock, st.fail_send, st.fail_recv);
        st.rtt.print("RTT");
        st.lock_wait.print("等锁");
        st.dt.print("样本间隔dt");
        std::printf("  倒退帧：%ld（最坏 %+.4f°）  最大|角速度| %.1f °/s\n",
                    st.backward, st.worst_backward_deg, st.max_abs_speed_dps);
        const double p99 = st.rtt.pct(99);
        if (p99 > o.timeout_ms * 0.7)
            std::printf("  ⚠ RTT p99=%.3fms 已逼近接收超时 %dms 的 70%%——"
                        "陈旧帧竞争窗口存在\n", p99, o.timeout_ms);
    }
    std::printf("\n明细已写入 %s（含失败行与倒退事件）\n", o.out.c_str());
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    const Options o = parseArgs(argc, argv);
    return o.load_only ? runLoadOnly(o) : runProbe(o);
}