/**
 * @file encoder_rtt_bench.cpp
 * @brief MPT 编码器 BUS(D) 协议 —— 只读往返时延（RTT）与可达频率基准。
 *
 * 安全边界（严格遵守项目硬件禁动令）：
 *   - 只发送 BUS 协议的「获取信息」操作（op = 0b00），纯读，不改变任何设备状态
 *   - 绝不发送 op 0b01 / 0b10 / 0b11（设零位 / 改地址 / 无返回操作，均写 Flash）
 *   - 不打开、不监听、不发送任何 CAN 帧
 *
 * 用法：
 *   ./build/encoder_rtt_bench [device] [baud] [addr] [n]
 *   ./build/encoder_rtt_bench --diag          # 仅做硬件连通性诊断
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "taihu/mpt_encoder.h"

#include <asm/termbits.h>
#include <fcntl.h>
#include <linux/serial.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <numeric>
#include <string>
#include <thread>
#include <vector>

using Clock = std::chrono::steady_clock;
using taihu::MptEncoder;

namespace {

constexpr int kTciflush  = 0;
constexpr int kTcioflush = 2;

struct Stats {
    std::vector<double> v;
    void add(double ms) { v.push_back(ms); }
    void fin() { std::sort(v.begin(), v.end()); }
    double pct(double p) const {
        if (v.empty()) return 0.0;
        size_t i = static_cast<size_t>(std::llround(p / 100.0 * (v.size() - 1)));
        return v[std::min(i, v.size() - 1)];
    }
    double mean() const {
        return v.empty() ? 0.0 : std::accumulate(v.begin(), v.end(), 0.0) / v.size();
    }
    double mn() const { return v.empty() ? 0.0 : v.front(); }
    double mx() const { return v.empty() ? 0.0 : v.back(); }
    void print(const char* tag) const {
        std::printf("  %-22s n=%-5zu min=%6.3f p50=%6.3f p90=%6.3f p99=%6.3f max=%8.3f mean=%6.3f (ms)\n",
                    tag, v.size(), mn(), pct(50), pct(90), pct(99), mx(), mean());
    }
};

/// 裸串口：自己控制 termios2 + poll，绕开 Rs485Port::drain() 的 TCFLUSH。
class RawPort {
public:
    ~RawPort() { close(); }

    bool open(const std::string& dev, int baud, std::string* err) {
        close();
        fd_ = ::open(dev.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) { if (err) *err = std::strerror(errno); return false; }

        int flags = ::fcntl(fd_, F_GETFL);
        if (flags >= 0) ::fcntl(fd_, F_SETFL, flags & ~O_NONBLOCK);

        termios2 t2 {};
        if (::ioctl(fd_, TCGETS2, &t2) != 0) { if (err) *err = std::strerror(errno); close(); return false; }
        t2.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON | IXOFF | IXANY | INPCK);
        t2.c_oflag &= ~OPOST;
        t2.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
        t2.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS | CBAUD);
        t2.c_cflag |= (CS8 | CLOCAL | CREAD | BOTHER);
        t2.c_ispeed = static_cast<unsigned>(baud);
        t2.c_ospeed = static_cast<unsigned>(baud);
        t2.c_cc[VMIN]  = 0;
        t2.c_cc[VTIME] = 0;
        if (::ioctl(fd_, TCSETS2, &t2) != 0) { if (err) *err = std::strerror(errno); close(); return false; }

        ::ioctl(fd_, TCFLSH, kTcioflush);
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        drainResidual();
        return true;
    }
    void close() { if (fd_ >= 0) { ::close(fd_); fd_ = -1; } }
    int fd() const { return fd_; }

    bool writeByte(uint8_t b) {
        if (fd_ < 0) return false;
        ssize_t r;
        do { r = ::write(fd_, &b, 1); } while (r < 0 && errno == EINTR);
        return r == 1;
    }

    int readN(uint8_t* buf, int n, int timeout_ms) {
        if (fd_ < 0 || n <= 0) return 0;
        int total = 0;
        auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
        while (total < n) {
            auto left = std::chrono::duration_cast<std::chrono::microseconds>(
                            deadline - Clock::now()).count();
            if (left <= 0) break;
            struct pollfd pfd { fd_, POLLIN, 0 };
            int r = ::poll(&pfd, 1, static_cast<int>((left + 999) / 1000));
            if (r < 0 && errno == EINTR) continue;
            if (r <= 0) break;
            ssize_t got = ::read(fd_, buf + total, n - total);
            if (got < 0 && errno == EINTR) continue;
            if (got <= 0) break;
            total += static_cast<int>(got);
        }
        return total;
    }

    /// 非阻塞吸干残留字节。刻意用 read 循环而不是 TCFLSH：这样本工具测到的
    /// RTT 纯粹反映线路+适配器时延，不受 flush 语义干扰。
    /// 注：早前"TCFLUSH 引入 ~50ms 惩罚"的判断已被证伪（见阶段 1B 实测 ≈1.0 倍）。
    int drainResidual() {
        if (fd_ < 0) return 0;
        uint8_t junk[64];
        int n = 0;
        ssize_t got;
        while ((got = ::read(fd_, junk, sizeof(junk))) > 0) n += static_cast<int>(got);
        return n;
    }

    bool setLowLatency(bool on, std::string* msg) {
        struct serial_struct ss {};
        if (::ioctl(fd_, TIOCGSERIAL, &ss) != 0) { if (msg) *msg = std::strerror(errno); return false; }
        if (on) ss.flags |= ASYNC_LOW_LATENCY; else ss.flags &= ~ASYNC_LOW_LATENCY;
        if (::ioctl(fd_, TIOCSSERIAL, &ss) != 0) { if (msg) *msg = std::strerror(errno); return false; }
        return true;
    }

private:
    int fd_ = -1;
};

// ================================================================ 事务
struct Tx {
    bool ok = false;
    int  bytes = 0;
    double rtt_ms = 0.0;
    int residual = 0;
};

Tx transact(RawPort& port, MptEncoder& enc, uint8_t* r, int need, int timeout_ms) {
    Tx t;
    port.drainResidual();
    auto t0 = Clock::now();
    if (!port.writeByte(enc.readRequest())) return t;
    const int n = port.readN(r, need, timeout_ms);
    t.rtt_ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
    t.bytes = n;
    if (n == need) {
        MptEncoder::Sample s;
        t.ok = enc.decodeFrame(r, need, s);
    }
    t.residual = port.drainResidual();
    return t;
}

// ================================================================ 诊断
int runDiagnostics(const std::string& dev) {
    std::printf("######## 硬件连通性诊断 ########\n");
    std::printf("（纯只读：仅发 BUS op=00，绝不写 Flash、绝不发 CAN）\n\n");

    // 1) 其他进程是否占用
    std::printf("[1] 串口占用检查\n");
    {
        char cmd[256];
        std::snprintf(cmd, sizeof(cmd),
                      "ls -l /proc/*/fd/* 2>/dev/null | grep '%s' | grep -v self", dev.c_str());
        FILE* p = ::popen(cmd, "r");
        int cnt = 0;
        if (p) {
            char line[512];
            while (std::fgets(line, sizeof(line), p)) { std::printf("    %s", line); ++cnt; }
            ::pclose(p);
        }
        std::printf(cnt == 0 ? "    ✓ 无其他进程占用\n"
                             : "    ✗ 发现占用（会让应答被抢走，测试失真）\n");
    }

    RawPort port;
    std::string err;
    if (!port.open(dev, 2500000, &err)) {
        std::printf("[✗] 无法打开 %s：%s\n", dev.c_str(), err.c_str());
        return 1;
    }

    // 2) 驱动视图
    std::printf("\n[2] 驱动视图\n");
    {
        struct serial_struct ss {};
        if (::ioctl(port.fd(), TIOCGSERIAL, &ss) == 0)
            std::printf("    type=%d baud_base=%d flags=0x%X\n", ss.type, ss.baud_base, ss.flags);
        else
            std::printf("    TIOCGSERIAL 不支持（USB 串口常见）：%s\n", std::strerror(errno));
    }

    // 3) 被动监听（完全不发字节）
    std::printf("\n[3] 被动监听 1 秒（不发送任何字节）\n");
    {
        auto t0 = Clock::now();
        long total = 0;
        uint8_t b[256];
        while (Clock::now() - t0 < std::chrono::seconds(1)) {
            struct pollfd pfd { port.fd(), POLLIN, 0 };
            if (::poll(&pfd, 1, 50) > 0) {
                ssize_t n = ::read(port.fd(), b, sizeof(b));
                if (n > 0) total += n;
            }
        }
        std::printf("    收到 %ld 字节 —— %s\n", total,
                    total ? "设备在主动发送" : "静默（符合请求-应答模式）");
    }

    // 4) 全地址扫描
    std::printf("\n[4] BUS op=00 扫描地址 0..31（每地址 300 ms）\n");
    int hits = 0;
    for (int a = 0; a < 32; ++a) {
        MptEncoder e(*(new taihu::Rs485Port()), MptEncoder::Protocol::BUS,
                     static_cast<uint8_t>(a), MptEncoder::Output::Single24);
        port.drainResidual();
        port.writeByte(e.readRequest());
        uint8_t r[16] {};
        int n = port.readN(r, 6, 300);
        if (n > 0) {
            std::printf("    ★ addr=%2d (0x%02X) n=%d :", a, e.readRequest(), n);
            for (int i = 0; i < n; ++i) std::printf(" %02X", r[i]);
            std::printf("\n");
            ++hits;
        }
    }
    std::printf("    命中 %d/32\n", hits);

    // 5) 不同波特率
    if (hits == 0) {
        std::printf("\n[5] addr=31 换波特率重试\n");
        for (int baud : {5000000, 1000000, 500000, 115200, 9600}) {
            port.close();
            std::string e2;
            if (!port.open(dev, baud, &e2)) { std::printf("    baud=%-8d 打开失败\n", baud); continue; }
            MptEncoder e(*(new taihu::Rs485Port()), MptEncoder::Protocol::BUS,
                         31, MptEncoder::Output::Single24);
            port.drainResidual();
            port.writeByte(e.readRequest());
            uint8_t r[16] {};
            int n = port.readN(r, 6, 300);
            std::printf("    baud=%-8d n=%d\n", baud, n);
            if (n > 0) { ++hits; break; }
        }
    }

    // 6) 持续 ping
    if (hits == 0) {
        std::printf("\n[6] 持续 ping 0x1F 共 2 秒（每 10 ms 一次）\n");
        port.close();
        std::string e2;
        if (port.open(dev, 2500000, &e2)) {
            int sent = 0, got_total = 0;
            auto t0 = Clock::now();
            while (Clock::now() - t0 < std::chrono::seconds(2)) {
                port.writeByte(0x1F);
                ++sent;
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                uint8_t r[16] {};
                int n = port.readN(r, 6, 0);
                got_total += n;
            }
            std::printf("    发送 %d 次，收到 %d 字节\n", sent, got_total);
        }
    }

    std::printf("\n######## 诊断结论 ########\n");
    if (hits > 0) {
        std::printf("✓ 编码器在线，可以运行 RTT 基准。\n");
        port.close();
        return 0;
    }
    std::printf(
        "✗ 主机写入正常（URB 有增长），但总线上零应答字节到达。\n"
        "  说明问题在适配器之后：\n"
        "   1. 编码器 5V/24V 供电 —— 最常见\n"
        "   2. A/B 差分线松动或接反\n"
        "   3. 适配器 A/B 端子与编码器不对应\n"
        "   4. 总线缺少 120 Ω 终端电阻（2.5 Mbps 下影响很大）\n"
        "   5. 编码器刚被设过零位/改过地址，仍处于 50 ms 静默或新地址\n"
        "   6. USB-485 适配器被热插拔打坏（换一个试）\n");
    port.close();
    return 2;
}

}  // namespace

int encoder_rtt_bench_main(int argc, char** argv) {
    std::setvbuf(stdout, nullptr, _IOLBF, 0);

    std::string dev = "/dev/ttyUSB0";
    if (argc > 1 && std::strcmp(argv[1], "--diag") != 0) dev = argv[1];

    if (argc > 1 && std::strcmp(argv[1], "--diag") == 0) return runDiagnostics(dev);
    if (argc > 2 && std::strcmp(argv[2], "diag") == 0) return runDiagnostics(dev);

    const int baud = (argc > 2) ? std::atoi(argv[2]) : 2500000;
    const int addr = (argc > 3) ? std::atoi(argv[3]) : 31;
    const int n    = (argc > 4) ? std::atoi(argv[4]) : 3000;
    const double soak_hz = (argc > 5) ? std::atof(argv[5]) : 500.0;

    std::printf("============ MPT 编码器 RTT 基准（只读，仅 BUS op=00）============\n");
    std::printf("device=%s  baud=%d  BUS addr=%d(0x%02X)  样本=%d\n\n",
                dev.c_str(), baud, addr, addr, n);

    RawPort port;
    std::string err;
    if (!port.open(dev, baud, &err)) {
        std::printf("[错误] 打开 %s 失败：%s\n", dev.c_str(), err.c_str());
        return 1;
    }

    // 借用 MptEncoder 的纯协议函数（readRequest / replyLength / decodeFrame），不做 I/O
    static taihu::Rs485Port unused;
    MptEncoder enc(unused, MptEncoder::Protocol::BUS,
                   static_cast<uint8_t>(addr), MptEncoder::Output::Single24);
    const int need = enc.replyLength();
    std::printf("请求字节=0x%02X  应答长度=%d 字节\n\n", enc.readRequest(), need);

    uint8_t r[32] {};

    // ------------------------------------------------ 阶段0：连通性
    std::printf("---- 阶段0：连通性 ----\n");
    {
        Tx t = transact(port, enc, r, need, 200);
        std::printf("  收到 %d 字节  %.3f ms  解码=%s\n", t.bytes, t.rtt_ms, t.ok ? "OK" : "FAIL");
        if (t.bytes) {
            std::printf("  原始：");
            for (int i = 0; i < t.bytes; ++i) std::printf("%02X ", r[i]);
            std::printf("\n");
        }
        if (!t.ok) {
            std::printf("\n[中止] 无法与编码器通信。请先运行：\n  ./build/encoder_rtt_bench --diag\n");
            return 2;
        }
    }
    std::printf("\n");

    // ------------------------------------------------ 阶段1：背靠背 RTT
    std::printf("---- 阶段1A：背靠背连续事务 RTT（不做 TCFLUSH）----\n");
    Stats s_free;
    int ok_free = 0;
    {
        auto w0 = Clock::now();
        for (int i = 0; i < n; ++i) {
            Tx t = transact(port, enc, r, need, 20);
            if (t.ok) { s_free.add(t.rtt_ms); ++ok_free; }
        }
        double wall = std::chrono::duration<double, std::milli>(Clock::now() - w0).count();
        std::printf("  成功 %d/%d (%.1f%%)  总耗时 %.1f ms  平均周期 %.4f ms  → %.0f Hz\n",
                    ok_free, n, 100.0 * ok_free / n, wall, wall / n, 1000.0 * n / wall);
        s_free.fin();
        s_free.print("RTT(仅成功帧)");
    }
    std::printf("\n");

    // ------------------------------------------------ 阶段1B：复现主程序 drain
    std::printf("---- 阶段1B：复现主程序 sendReadRequest() 的 TCFLUSH ----\n");
    {
        Stats s_flush;
        int okc = 0;
        for (int i = 0; i < 200; ++i) {
            ::ioctl(port.fd(), TCFLSH, kTciflush);
            auto t0 = Clock::now();
            port.writeByte(enc.readRequest());
            int got = port.readN(r, need, 50);
            double ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
            MptEncoder::Sample s;
            if (got == need && enc.decodeFrame(r, need, s)) { s_flush.add(ms); ++okc; }
        }
        s_flush.fin();
        std::printf("  成功 %d/200 (%.1f%%)\n", okc, okc / 2.0);
        s_flush.print("含 TCFLUSH");
        if (!s_free.v.empty() && !s_flush.v.empty())
            std::printf("  → TCFLUSH 使 p50 恶化 %.1f 倍\n",
                        s_flush.pct(50) / s_free.pct(50));
    }
    std::printf("\n");

    // ------------------------------------------------ 阶段2：达成率
    std::printf("---- 阶段2：设定频率 vs 实际达成率（每档 2 秒，悬崖节拍）----\n");
    std::printf("  %8s | %10s | %8s | %10s | %10s\n",
                "设定Hz", "实际Hz", "达成率", "成功帧p50", "成功率");
    struct Row { double set_hz, act_hz, rate, rtt, succ; };
    std::vector<Row> rows;
    const double test_hz[] = {100, 150, 200, 300, 400, 500, 600, 700, 800, 1000};
    for (double hz : test_hz) {
        const auto period = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(1.0 / hz));
        Stats sp;
        int okc = 0, tot = 0;
        auto w0 = Clock::now();
        auto tick = w0;
        auto stop = w0 + std::chrono::seconds(2);
        while (Clock::now() < stop) {
            Tx t = transact(port, enc, r, need, 20);
            ++tot;
            if (t.ok) { ++okc; sp.add(t.rtt_ms); }
            tick += period;
            auto now = Clock::now();
            if (tick < now) tick = now + period;
            std::this_thread::sleep_until(tick);
        }
        double wall = std::chrono::duration<double, std::milli>(Clock::now() - w0).count();
        double act = 1000.0 * tot / wall;
        sp.fin();
        rows.push_back({hz, act, 100.0 * act / hz, sp.pct(50), 100.0 * okc / tot});
        std::printf("  %8.0f | %10.1f | %7.1f%% | %10.3f | %9.1f%%\n",
                    hz, act, 100.0 * act / hz, sp.pct(50), 100.0 * okc / tot);
    }
    std::printf("\n");

    // ------------------------------------------------ 阶段3：low latency
    std::printf("---- 阶段3：ASYNC_LOW_LATENCY 对比（各 500 次）----\n");
    Stats s_before;
    for (int i = 0; i < 500; ++i) {
        Tx t = transact(port, enc, r, need, 20);
        if (t.ok) s_before.add(t.rtt_ms);
    }
    s_before.fin();
    s_before.print("关闭 low_latency");
    std::string msg;
    if (port.setLowLatency(true, &msg)) {
        Stats s_after;
        for (int i = 0; i < 500; ++i) {
            Tx t = transact(port, enc, r, need, 20);
            if (t.ok) s_after.add(t.rtt_ms);
        }
        s_after.fin();
        s_after.print("开启 low_latency");
        if (!s_before.v.empty())
            std::printf("  → p50 变化 %+.1f%%\n",
                        (s_after.pct(50) - s_before.pct(50)) / s_before.pct(50) * 100.0);
        port.setLowLatency(false, nullptr);
    } else {
        std::printf("  不支持：%s\n", msg.c_str());
    }
    std::printf("\n");

    // ------------------------------------------------ 阶段4：模拟 N 台轮询
    // 只有 1 台在线时无法真的轮询 8 个地址（其余 7 个会各自等超时），
    // 但同一条 485 总线上"1B 请求 + 6B 应答 + 半双工换向"的时序特征
    // 与地址无关，因此连发 8 次事务即可等价复现"8 台轮询一轮"的真实总线开销。
    std::printf("---- 阶段4：模拟 8 台同总线轮询 ----\n");
    std::printf("  每轮连发 8 次事务，测轮询周期；周期上限 = 1.0/目标每台Hz\n\n");

    constexpr int kDev = 8;
    double round_b2b_ms = 0.0;   // 无 sleep 背靠背一轮的下限耗时
    {
        int tot = 0, okc = 0, rnds = 0;
        auto w0 = Clock::now();
        auto stop = w0 + std::chrono::milliseconds(800);
        while (Clock::now() < stop) {
            for (int k = 0; k < kDev; ++k) {
                Tx t = transact(port, enc, r, need, 20);
                ++tot;
                if (t.ok) ++okc;
            }
            ++rnds;
        }
        const double wall = std::chrono::duration<double, std::milli>(Clock::now() - w0).count();
        round_b2b_ms = wall / rnds;
        std::printf("  背靠背极限（不等节拍）：一轮 %.4f ms → 每台 %.0f Hz   成功率 %.1f%%\n\n",
                    round_b2b_ms, 1000.0 * rnds / wall, 100.0 * okc / tot);
    }

    std::printf("  %10s | %11s | %11s | %9s\n",
                "目标每台Hz", "实测每台Hz", "轮询周期ms", "成功率");
    struct RoundRow { double want_hz, act_hz, round_ms, succ; };
    std::vector<RoundRow> rounds;
    const double dev_hz[] = {100, 200, 300, 400, 500, 700, 1000, 1300};
    for (double hz : dev_hz) {
        const auto period = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(1.0 / hz));
        int tot = 0, okc = 0, rnds = 0;
        auto w0 = Clock::now();
        auto tick = w0;
        auto stop = w0 + std::chrono::seconds(2);
        while (Clock::now() < stop) {
            for (int k = 0; k < kDev; ++k) {
                Tx t = transact(port, enc, r, need, 20);
                ++tot;
                if (t.ok) ++okc;
            }
            ++rnds;
            tick += period;
            auto now = Clock::now();
            if (tick < now) tick = now + period;
            std::this_thread::sleep_until(tick);
        }
        const double wall = std::chrono::duration<double, std::milli>(Clock::now() - w0).count();
        rounds.push_back({hz, 1000.0 * rnds / wall, wall / rnds, 100.0 * okc / tot});
        std::printf("  %10.0f | %11.1f | %11.4f | %8.1f%%\n",
                    hz, 1000.0 * rnds / wall, wall / rnds, 100.0 * okc / tot);
    }
    std::printf("\n");

    // ------------------------------------------------ 阶段5：长跑压测
    // 平均值达标不代表可靠：控制环更怕"某一拍突然变慢"。
    // 这里统计每轮 8 次事务的整体耗时分布，暴露抖动尾巴。
    std::printf("---- 阶段5：10 秒长跑压测（每台 %.0f Hz）----\n", soak_hz);
    {
        const double kSoakHz = soak_hz;
        const auto period = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(1.0 / kSoakHz));
        Stats s_round, s_single;
        int tot = 0, okc = 0, rnds = 0;
        auto w0 = Clock::now();
        auto tick = w0;
        auto stop = w0 + std::chrono::seconds(10);
        while (Clock::now() < stop) {
            auto r0 = Clock::now();
            for (int k = 0; k < kDev; ++k) {
                Tx t = transact(port, enc, r, need, 20);
                ++tot;
                if (t.ok) { ++okc; s_single.add(t.rtt_ms); }
            }
            s_round.add(std::chrono::duration<double, std::milli>(Clock::now() - r0).count());
            ++rnds;
            tick += period;
            auto now = Clock::now();
            if (tick < now) tick = now + period;
            std::this_thread::sleep_until(tick);
        }
        const double wall = std::chrono::duration<double, std::milli>(Clock::now() - w0).count();
        s_round.fin();
        s_single.fin();
        std::printf("  实测每台 %.1f Hz  事务成功率 %.2f%%  共 %d 轮 / %d 次事务\n",
                    1000.0 * rnds / wall, 100.0 * okc / tot, rnds, tot);
        s_round.print("  每轮耗时(ms)");
        s_single.print("  单次RTT(ms)");
        std::printf("  → 单轮最坏 %.3f ms 占 200Hz 控制周期(5ms) 的 %.1f%%\n\n",
                    s_round.mx(), s_round.mx() / 5.0 * 100.0);
    }

    // ------------------------------------------------ 阶段6：控制环干扰
    // 真实架构是"控制线程 200Hz" + "编码器线程"双线程。
    // 编码器线程提频后是否会打乱控制环节拍，比编码器自身能跑多快更重要。
    // 这里在控制线程只做 sleep_until、不碰串口，纯粹测"被抢占"的程度。
    std::printf("---- 阶段6：编码器线程对 200Hz 控制环的干扰 ----\n");
    std::printf("  控制线程仅 sleep_until 不碰串口，测其节拍被编码器线程扰动的程度\n\n");
    std::printf("  %12s | %10s | %10s | %10s | %8s\n",
                "编码器每台Hz", "控制p50ms", "控制p99ms", "控制maxms", ">5.5ms%");
    struct CtrlRow { double enc_hz, p50, p99, mx, over; };
    std::vector<CtrlRow> ctrl_rows;
    const double ctrl_enc_hz[] = {0, 100, 200, 500, 1000};
    for (double ehz : ctrl_enc_hz) {
        std::atomic<bool> stop_flag{false};
        Stats s_ctrl;
        std::thread enc_thread([&] {
            if (ehz <= 0) {                       // 空转基线
                while (!stop_flag.load(std::memory_order_relaxed))
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
                return;
            }
            const auto ep = std::chrono::duration_cast<Clock::duration>(
                std::chrono::duration<double>(1.0 / ehz));
            auto etick = Clock::now();
            while (!stop_flag.load(std::memory_order_relaxed)) {
                for (int k = 0; k < kDev; ++k) transact(port, enc, r, need, 20);
                etick += ep;
                auto en = Clock::now();
                if (etick < en) etick = en + ep;
                std::this_thread::sleep_until(etick);
            }
        });

        {   // 控制线程跑 3 秒
            const auto cp = std::chrono::duration_cast<Clock::duration>(
                std::chrono::duration<double>(1.0 / 200.0));
            auto ctick = Clock::now() + cp;
            auto cstop = Clock::now() + std::chrono::seconds(3);
            while (Clock::now() < cstop) {
                std::this_thread::sleep_until(ctick);
                auto after = Clock::now();
                double lag = std::chrono::duration<double, std::milli>(after - ctick).count();
                s_ctrl.add(lag);
                ctick += cp;
                if (ctick < after) ctick = after + cp;
            }
        }
        stop_flag.store(true);
        enc_thread.join();
        s_ctrl.fin();
        double over = 0;
        for (double v : s_ctrl.v) if (v > 0.5) ++over;
        over = s_ctrl.v.empty() ? 0 : 100.0 * over / s_ctrl.v.size();
        ctrl_rows.push_back({ehz, s_ctrl.pct(50), s_ctrl.pct(99), s_ctrl.mx(), over});
        std::printf("  %12.0f | %10.3f | %10.3f | %10.3f | %7.1f%%\n",
                    ehz, s_ctrl.pct(50), s_ctrl.pct(99), s_ctrl.mx(), over);
    }
    std::printf("\n");

    // ------------------------------------------------ 结论
    std::printf("================ 结论 ================\n");
    if (s_free.v.empty()) { std::printf("无有效样本。\n"); return 3; }
    const double p50 = s_free.pct(50), p90 = s_free.pct(90), pmax = s_free.mx();
    std::printf("单次事务 RTT：p50=%.3f ms  p90=%.3f ms  max=%.3f ms\n\n", p50, p90, pmax);

    std::printf("【1 台设备】\n");
    std::printf("  理论天花板（period > p90）  : %7.0f Hz\n", 1000.0 / p90);
    std::printf("  最保守（period > max）      : %7.0f Hz\n", 1000.0 / pmax);
    double best = 0;
    for (auto& rw : rows) if (rw.succ > 99.0 && rw.rate > 90.0) best = rw.set_hz;
    std::printf("  实测稳定达成（成功>99%%且达成>90%%）: %7.0f Hz  ★推荐\n\n", best);

    std::printf("【8 台 · 同一条总线串行】\n");
    std::printf("  实测背靠背一轮(8次事务) = %.4f ms  → 轮询极限每台 %.0f Hz\n",
                round_b2b_ms, 1000.0 / round_b2b_ms);
    std::printf("  %10s | %10s\n", "RTT基准", "每台Hz");
    struct { const char* nm; double v; } base[] = {{"p50", p50}, {"p90", p90}, {"max", pmax}};
    for (auto& b : base) std::printf("  %10s | %10.1f\n", b.nm, 1000.0 / (8 * b.v + 0.42));
    double best8 = 0;
    for (auto& rw : rounds) if (rw.succ > 99.0 && rw.act_hz > rw.want_hz * 0.9) best8 = rw.want_hz;
    std::printf("  实测稳定达成（成功率>99%%且达成>90%%）: %6.0f Hz/台  ★推荐\n\n", best8);

    std::printf("【8 台 · 8 个独立适配器并行】每台 ≈ 单台上限 × 0.9\n");
    for (auto& b : base) std::printf("  %10s | %10.1f\n", b.nm, 1000.0 / b.v * 0.9);
    std::printf("\n");

    return 0;
}
