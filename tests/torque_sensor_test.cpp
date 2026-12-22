/**
 * @file torque_sensor_test.cpp
 * @brief 坤维 HIT 扭矩传感器分步自检 demo（协议：CAN-2Frames-Torque and Voltage-HIT-V2.0）。
 *
 * 复用 src/torque 的 TorqueSensor 封装（已按协议核对：0x49 单次 / 0x48 连续 /
 * 0x43 停止 / 0x50 改波特率 / 0xDE 改 ID；回复 2 帧 × 7 字节按同步数配对，
 * float 小端，扭矩 Nm + 桥压 mV/V）。
 *
 * 测试项：
 *   1. 单次查询 0x49    —— 在线检测 + 解码合理性
 *   2. 连续输出 0x48    —— 实测采样率是否达标（默认 100 Hz，--rate 可选）
 *   3. 零偏校准         —— 空载静止采 N 个样本取平均，验证输出归零
 *   4. 停止输出 0x43    —— 停止后样本流应枯竭
 *   5. 改波特率 0x50    —— 危险项：写传感器持久配置，需 --allow-config 且逐项 y 确认
 *   6. 改 ID 0xDE       —— 危险项：同上，且总线上只能接这一个传感器
 *
 * 运行方式：
 *   ./build/bin/torque_sensor_test                    # 自动跑测试 1~4（约 15 s）
 *   ./build/bin/torque_sensor_test --menu             # 交互菜单，逐项手动跑
 *   ./build/bin/torque_sensor_test --rate 400         # 连续段用 400 Hz
 *   ./build/bin/torque_sensor_test --can can0 --rx-id 0x10 --tx-id 0x15
 *   ./build/bin/torque_sensor_test --menu --allow-config   # 菜单里解锁 5/6
 *
 * 前置条件：CAN 接口已 up 且波特率与传感器一致（出厂 1 Mbps）：
 *   sudo ./build/bin/kcanctl up can0 1000000
 *
 * 日志：连续采集段自动写 CSV（data_logger/logs/torque/torque_test_<时间>.csv），
 *       --no-log 关闭。Ctrl+C 随时安全退出（先 0x43 停输出再关总线）。
 */

#include <atomic>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "taihu/log_paths.h"
#include "taihu/socket_can.h"
#include "taihu/torque_sensor.h"
#include "tools/time_util.h"

namespace {

using taihu::CanFrame;
using taihu::SocketCanInterface;
using taihu::TorqueSensor;
using Clock = std::chrono::steady_clock;

// =====================================================================
//  命令行选项
// =====================================================================
struct Options
{
    std::string can = "can0";
    uint32_t rx_id = 0x10;
    uint32_t tx_id = 0x15;
    int bitrate = 1000000;
    TorqueSensor::OutputRate rate = TorqueSensor::OutputRate::Hz100;
    bool menu = false;
    bool logging = true;
    bool allow_config = false; ///< 解锁改波特率 / 改 ID 两个危险项
    int continuous_seconds = 5;
    int calib_samples = 100;
};

int rateHz(TorqueSensor::OutputRate r)
{
    switch (r)
    {
    case TorqueSensor::OutputRate::Hz100: return 100;
    case TorqueSensor::OutputRate::Hz200: return 200;
    case TorqueSensor::OutputRate::Hz250: return 250;
    case TorqueSensor::OutputRate::Hz400: return 400;
    }
    return 100;
}

void printUsage()
{
    std::printf("用法：torque_sensor_test [选项]\n");
    std::printf("  --can <name>       CAN 接口（默认 can0，需已 up 且波特率匹配）\n");
    std::printf("  --rx-id <hex>      传感器命令 ID（默认 0x10）\n");
    std::printf("  --tx-id <hex>      传感器回复 ID（默认 0x15）\n");
    std::printf("  --bitrate <bps>    本端 CAN 波特率（默认 1000000）\n");
    std::printf("  --rate <hz>        连续输出频率 100/200/250/400（默认 100）\n");
    std::printf("  --seconds <n>      连续采集时长秒数（默认 5）\n");
    std::printf("  --calib <n>        零偏校准样本数（默认 100）\n");
    std::printf("  --menu             交互菜单模式（默认自动顺序跑测试 1~4）\n");
    std::printf("  --no-log           不写 CSV 日志\n");
    std::printf("  --allow-config     解锁危险项：改波特率 0x50 / 改 ID 0xDE\n");
    std::printf("                     （写传感器持久配置，逐项 y 确认后才执行）\n");
    std::printf("  --help             本说明\n");
}

bool parseOptions(int argc, char **argv, Options *opt)
{
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        auto take = [&](const char *name) -> const char *
        {
            if (i + 1 >= argc)
            {
                std::fprintf(stderr, "%s 缺少参数值\n", name);
                return nullptr;
            }
            return argv[++i];
        };
        if (arg == "--help" || arg == "-h")
        {
            printUsage();
            std::exit(0);
        }
        else if (arg == "--can")
        {
            const char *v = take("--can");
            if (!v) return false;
            opt->can = v;
        }
        else if (arg == "--rx-id")
        {
            const char *v = take("--rx-id");
            if (!v) return false;
            opt->rx_id = static_cast<uint32_t>(std::strtoul(v, nullptr, 0));
        }
        else if (arg == "--tx-id")
        {
            const char *v = take("--tx-id");
            if (!v) return false;
            opt->tx_id = static_cast<uint32_t>(std::strtoul(v, nullptr, 0));
        }
        else if (arg == "--bitrate")
        {
            const char *v = take("--bitrate");
            if (!v) return false;
            opt->bitrate = std::atoi(v);
            if (opt->bitrate != 250000 && opt->bitrate != 500000 && opt->bitrate != 1000000)
            {
                std::fprintf(stderr, "--bitrate 只能是 250000/500000/1000000\n");
                return false;
            }
        }
        else if (arg == "--rate")
        {
            const char *v = take("--rate");
            if (!v) return false;
            const int hz = std::atoi(v);
            switch (hz)
            {
            case 100: opt->rate = TorqueSensor::OutputRate::Hz100; break;
            case 200: opt->rate = TorqueSensor::OutputRate::Hz200; break;
            case 250: opt->rate = TorqueSensor::OutputRate::Hz250; break;
            case 400: opt->rate = TorqueSensor::OutputRate::Hz400; break;
            default:
                std::fprintf(stderr, "--rate 只能是 100/200/250/400\n");
                return false;
            }
        }
        else if (arg == "--seconds")
        {
            const char *v = take("--seconds");
            if (!v) return false;
            opt->continuous_seconds = std::atoi(v);
            if (opt->continuous_seconds < 1 || opt->continuous_seconds > 120)
            {
                std::fprintf(stderr, "--seconds 必须在 1..120 之间\n");
                return false;
            }
        }
        else if (arg == "--calib")
        {
            const char *v = take("--calib");
            if (!v) return false;
            opt->calib_samples = std::atoi(v);
            if (opt->calib_samples < 10 || opt->calib_samples > 2000)
            {
                std::fprintf(stderr, "--calib 必须在 10..2000 之间\n");
                return false;
            }
        }
        else if (arg == "--menu")
            opt->menu = true;
        else if (arg == "--no-log")
            opt->logging = false;
        else if (arg == "--allow-config")
            opt->allow_config = true;
        else
        {
            std::fprintf(stderr, "未知选项：%s（--help 看用法）\n", arg.c_str());
            return false;
        }
    }
    if (opt->rx_id > 0x7FF || opt->tx_id > 0x7FF || opt->rx_id == opt->tx_id)
    {
        std::fprintf(stderr, "ID 必须在 0..0x7FF 且 Rx/Tx 不能相同\n");
        return false;
    }
    return true;
}

// =====================================================================
//  CSV 日志（连续采集段逐样本写入；文件名带时间戳，不覆盖旧数据）
// =====================================================================
class CsvLogger
{
public:
    bool open()
    {
        char stamp[32];
        const std::time_t t = std::time(nullptr);
        std::strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", std::localtime(&t));
        path_ = taihu::log_paths::torqueLogFile(std::string("torque_test_") + stamp + ".csv");
        file_ = std::fopen(path_.c_str(), "w");
        if (file_)
            std::fprintf(file_, "timestamp_s,sync,torque_nm,torque_raw_nm,bridge_mv_per_v\n");
        return file_ != nullptr;
    }
    void log(double t, const TorqueSensor::Sample &s)
    {
        if (file_)
            std::fprintf(file_, "%.6f,%u,%.6f,%.6f,%.6f\n", t,
                         static_cast<unsigned>(s.sync), s.torque_nm, s.torque_raw_nm,
                         s.bridge_mv_per_v);
    }
    void close()
    {
        if (file_)
        {
            std::fclose(file_);
            file_ = nullptr;
        }
    }
    ~CsvLogger() { close(); }
    const std::string &path() const { return path_; }

private:
    std::FILE *file_ = nullptr;
    std::string path_;
};

// =====================================================================
//  测试结果汇总
// =====================================================================
struct TestResult
{
    std::string name;
    bool ran = false;
    bool pass = false;
    std::string detail;
};

void printSummary(const std::vector<TestResult> &results)
{
    std::printf("\n================ 测试汇总 ================\n");
    int pass = 0, fail = 0;
    for (const TestResult &r : results)
    {
        if (!r.ran)
            continue;
        std::printf("  [%s] %-24s %s\n", r.pass ? "PASS" : "FAIL", r.name.c_str(),
                    r.detail.c_str());
        r.pass ? ++pass : ++fail;
    }
    std::printf("==========================================\n");
    std::printf("  通过 %d，失败 %d\n", pass, fail);
}

/// 逐行读 stdin（阻塞；demo 是独立调试进程，无电机需要喂帧）
bool askLine(const char *prompt, std::string *line)
{
    std::printf("%s", prompt);
    std::fflush(stdout);
    char buf[256];
    if (!std::fgets(buf, sizeof buf, stdin))
        return false;
    *line = buf;
    while (!line->empty() && (line->back() == '\n' || line->back() == '\r'))
        line->pop_back();
    return true;
}

bool confirm(const char *prompt)
{
    std::string line;
    if (!askLine(prompt, &line))
        return false;
    return line == "y" || line == "Y" || line == "yes";
}

// =====================================================================
//  测试器：持有 CAN + 封装，逐项测试
// =====================================================================
class SensorTester
{
public:
    SensorTester(const Options &opt, SocketCanInterface &can)
        : opt_(opt), can_(can), sensor_(can, opt.rx_id, opt.tx_id) {}

    /// 等待新鲜样本（max_wait_ms 内轮询 latest）
    bool waitSample(TorqueSensor::Sample *out, int max_wait_ms, int max_age_ms = 200)
    {
        const Clock::time_point deadline = Clock::now() + std::chrono::milliseconds(max_wait_ms);
        while (Clock::now() < deadline && !hands::interrupted())
        {
            if (sensor_.latest(*out, max_age_ms))
                return true;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return false;
    }

    /// 合理性：float 解码出 NaN/Inf 或离谱大数说明帧错位/协议不符
    static bool saneSample(const TorqueSensor::Sample &s)
    {
        return std::isfinite(s.torque_raw_nm) && std::abs(s.torque_raw_nm) < 1000.0 &&
               std::isfinite(s.bridge_mv_per_v) && std::abs(s.bridge_mv_per_v) < 100.0;
    }

    // ── 测试 1：单次查询 0x49 ────────────────────────────────────
    TestResult testSingle()
    {
        TestResult r{"1 单次查询 0x49", true, false, ""};
        can_.drain();
        // 重试 3 次：刚上电的传感器首帧可能慢
        for (int attempt = 0; attempt < 3 && !hands::interrupted(); ++attempt)
        {
            if (!sensor_.requestSingle())
            {
                r.detail = "命令帧发送失败（CAN 接口异常）";
                return r;
            }
            TorqueSensor::Sample s;
            if (waitSample(&s, 300))
            {
                if (!saneSample(s))
                {
                    char buf[160];
                    std::snprintf(buf, sizeof buf, "解码异常：扭矩 %.4g Nm 桥压 %.4g mV/V",
                                  s.torque_raw_nm, s.bridge_mv_per_v);
                    r.detail = buf;
                    return r;
                }
                char buf[160];
                std::snprintf(buf, sizeof buf, "原始扭矩 %+.4f Nm，桥压 %.6f mV/V",
                              s.torque_raw_nm, s.bridge_mv_per_v);
                r.pass = true;
                r.detail = buf;
                return r;
            }
        }
        r.detail = "3 次查询均无回复（查供电 9~30V / 接线 / ID / 波特率 / 终端电阻）";
        return r;
    }

    // ── 测试 2：连续输出 0x48 + 实测采样率（可选写 CSV）─────────
    TestResult testContinuous()
    {
        const int hz = rateHz(opt_.rate);
        char name[64];
        std::snprintf(name, sizeof name, "2 连续输出 %d Hz", hz);
        TestResult r{name, true, false, ""};

        std::unique_ptr<CsvLogger> logger;
        if (opt_.logging)
        {
            logger = std::make_unique<CsvLogger>();
            if (logger->open())
                std::printf("  日志：%s\n", logger->path().c_str());
            else
            {
                std::printf("  [警告] 日志文件打开失败，本段不记录\n");
                logger.reset();
            }
        }

        if (!sensor_.startContinuous(opt_.rate))
        {
            r.detail = "0x48 命令发送失败";
            return r;
        }

        // 样本统计用封装的 sync 配对计数（接收线程里逐样本累加，不丢帧）。
        // 主线程只做两件事：把新鲜样本写 CSV（100/200Hz 基本全量，400Hz
        // 下打印/日志线程可能并帧，CSV 是抽查曲线不是计量口径）+ 节流打印。
        const auto t0 = Clock::now();
        TorqueSensor::Sample s;
        bool have_prev = false;
        uint8_t prev_sync = 0;
        long logged = 0, insane = 0;
        double last_print = 0.0;
        int sps_min = INT32_MAX, sps_max = 0;
        bool sps_seen = false;
        while (!hands::interrupted())
        {
            const double t = std::chrono::duration<double>(Clock::now() - t0).count();
            if (t >= opt_.continuous_seconds)
                break;
            // 每秒窗口稳定后记录 sps 范围（跳过第 1 秒的爬坡窗口）
            if (t >= 1.5)
            {
                const int sps = sensor_.samplesPerSecond();
                if (sps > 0)
                {
                    sps_seen = true;
                    sps_min = std::min(sps_min, sps);
                    sps_max = std::max(sps_max, sps);
                }
            }
            if (sensor_.latest(s, 100) && (!have_prev || s.sync != prev_sync))
            {
                have_prev = true;
                prev_sync = s.sync;
                if (!saneSample(s))
                    ++insane;
                if (logger)
                {
                    logger->log(t, s);
                    ++logged;
                }
            }
            if (t - last_print >= 0.5)
            {
                last_print = t;
                std::printf("\r  采集中 %.1f s：扭矩 %+.4f Nm  桥压 %.6f mV/V  %d 样本/s   ",
                            t, s.torque_nm, s.bridge_mv_per_v, sensor_.samplesPerSecond());
                std::fflush(stdout);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        std::printf("\n");
        if (logger)
            logger->close();

        char buf[200];
        std::snprintf(buf, sizeof buf,
                      "实测 %d~%d 样本/s（目标 %d），解码异常 %ld，日志 %ld 行",
                      sps_seen ? sps_min : 0, sps_max, hz, insane, logged);
        r.detail = buf;
        // 达标口径：稳定窗口内每秒配对样本数 ≥ 目标的 90%（调度抖动裕量），
        // 且无解码异常。统计在接收线程完成，不受主线程轮询快慢影响。
        r.pass = sps_seen && sps_min >= hz * 0.9 && insane == 0;
        return r;
    }

    // ── 测试 3：零偏校准（要求空载静止）─────────────────────────
    TestResult testZeroCalib()
    {
        TestResult r{"3 零偏校准", true, false, ""};
        std::printf("  ⚠ 请保持传感器空载、静止（采 %d 个样本取平均）...\n", opt_.calib_samples);

        // 保证有数据流：先看是否已在连续输出
        TorqueSensor::Sample s;
        if (!sensor_.latest(s, 100))
        {
            if (!sensor_.startContinuous(opt_.rate))
            {
                r.detail = "启动连续输出失败";
                return r;
            }
            if (!waitSample(&s, 500))
            {
                r.detail = "启动后 500 ms 无样本";
                return r;
            }
        }

        sensor_.startZeroCalib(opt_.calib_samples);
        // 等校准完成：封装没有完成回调，用「零偏从 0 变非 0 / 超时」判断。
        // 更可靠：按采样率估算所需时间 + 裕量，然后核对 latest 的扭矩≈0。
        const double need_s = opt_.calib_samples / double(rateHz(opt_.rate)) + 2.0;
        const Clock::time_point deadline =
            Clock::now() + std::chrono::milliseconds(static_cast<int>(need_s * 1000));
        bool done = false;
        while (Clock::now() < deadline && !hands::interrupted())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            if (sensor_.latest(s, 200) && std::abs(s.torque_nm) < 1e-9 &&
                s.torque_raw_nm != 0.0)
            {
                // torque_nm 恰好为 0 且原始非 0 → 零偏已生效的那一拍
                done = true;
                break;
            }
        }
        if (!done)
        {
            // 再等一小段：恰好错过零偏生效那一拍时，用「输出接近 0」验收
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
        }

        // 验收：连续 20 个新鲜样本 |torque_nm| 均 < 0.05 Nm（空载噪声带）
        int checked = 0;
        double max_abs = 0.0;
        uint8_t last = 0;
        bool have = false;
        const Clock::time_point vdeadline = Clock::now() + std::chrono::seconds(3);
        while (checked < 20 && Clock::now() < vdeadline && !hands::interrupted())
        {
            if (sensor_.latest(s, 100) && (!have || s.sync != last))
            {
                have = true;
                last = s.sync;
                ++checked;
                max_abs = std::max(max_abs, std::abs(s.torque_nm));
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        char buf[200];
        std::snprintf(buf, sizeof buf, "零偏 %+.4f Nm，校准后 %d 样本最大残余 %.4f Nm",
                      sensor_.zeroOffsetNm(), checked, max_abs);
        r.detail = buf;
        r.pass = checked >= 10 && max_abs < 0.05;
        return r;
    }

    // ── 测试 4：停止输出 0x43 ───────────────────────────────────
    TestResult testStop()
    {
        TestResult r{"4 停止输出 0x43", true, false, ""};
        if (!sensor_.stopOutput())
        {
            r.detail = "0x43 命令发送失败";
            return r;
        }
        // 停止命令后在途帧最多再流 ~1 个周期；等 300 ms 让样本彻底超龄
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        TorqueSensor::Sample s;
        const bool still_fresh = sensor_.latest(s, 100);
        if (still_fresh)
        {
            r.detail = "停止 300 ms 后仍有新鲜样本（传感器未停？）";
            return r;
        }
        r.pass = true;
        r.detail = "停止后样本流已枯竭";
        return r;
    }

    // ── 测试 5：改波特率 0x50（危险，需 --allow-config + y 确认）─
    TestResult testSetBaud()
    {
        TestResult r{"5 改波特率 0x50", true, false, ""};
        std::printf("  ⚠ 危险项：写入传感器持久配置。改完必须用新波特率重启 CAN 口，\n"
                    "    否则再也连不上传感器（要改回来就得知道当前波特率）。\n");
        std::string line;
        if (!askLine("  目标波特率（250000/500000/1000000，其它输入取消）: ", &line))
        {
            r.detail = "输入流结束，跳过";
            return r;
        }
        const int bps = std::atoi(line.c_str());
        TorqueSensor::BaudRate code;
        switch (bps)
        {
        case 250000: code = TorqueSensor::BaudRate::Bps250k; break;
        case 500000: code = TorqueSensor::BaudRate::Bps500k; break;
        case 1000000: code = TorqueSensor::BaudRate::Bps1000k; break;
        default:
            r.detail = "已取消";
            return r;
        }
        if (bps == opt_.bitrate)
        {
            r.detail = "目标与当前一致，无需修改（视为通过）";
            r.pass = true;
            return r;
        }
        char prompt[200];
        std::snprintf(prompt, sizeof prompt,
                      "  确认把传感器波特率 %d → %d？此操作可能掉电保持，输入 y 执行: ",
                      opt_.bitrate, bps);
        if (!confirm(prompt))
        {
            r.detail = "已取消";
            return r;
        }
        if (!sensor_.setBaudRate(code))
        {
            r.detail = "0x50 命令发送失败";
            return r;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        // 传感器已切新波特率，本端旧波特率下链路必断——这是预期行为
        r.pass = true;
        char buf[200];
        std::snprintf(buf, sizeof buf,
                      "命令已发出。请立即重启 CAN 口：sudo ./build/bin/kcanctl up %s %d，"
                      "再用 --bitrate %d 重跑本 demo 验证",
                      opt_.can.c_str(), bps, bps);
        r.detail = buf;
        baud_changed_ = true;
        return r;
    }

    // ── 测试 6：改 ID 0xDE（危险，需 --allow-config + y 确认）───
    TestResult testSetId()
    {
        TestResult r{"6 改 ID 0xDE", true, false, ""};
        std::printf("  ⚠ 危险项：总线上必须只接这一个传感器；新 ID 写入后请用\n"
                    "    --rx-id/--tx-id 指定新值重新运行。\n");
        std::string line;
        if (!askLine("  新 Rx_ID Tx_ID（十六进制，如 0x410 0x430；其它输入取消）: ", &line))
        {
            r.detail = "输入流结束，跳过";
            return r;
        }
        unsigned long rx = 0, tx = 0;
        if (std::sscanf(line.c_str(), "%li %li", &rx, &tx) != 2 || rx > 0x7FF ||
            tx > 0x7FF || rx == tx)
        {
            r.detail = "输入无效或已取消";
            return r;
        }
        char prompt[220];
        std::snprintf(prompt, sizeof prompt,
                      "  确认把 ID Rx=0x%02X/Tx=0x%02X → Rx=0x%lX/Tx=0x%lX？输入 y 执行: ",
                      opt_.rx_id, opt_.tx_id, rx, tx);
        if (!confirm(prompt))
        {
            r.detail = "已取消";
            return r;
        }
        if (!sensor_.setId(static_cast<uint16_t>(rx), static_cast<uint16_t>(tx)))
        {
            r.detail = "0xDE 命令发送失败";
            return r;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        r.pass = true;
        char buf[200];
        std::snprintf(buf, sizeof buf,
                      "命令已发出。请用 --rx-id 0x%lX --tx-id 0x%lX 重跑本 demo 验证",
                      rx, tx);
        r.detail = buf;
        id_changed_ = true;
        return r;
    }

    /// 配置项执行后链路已断，后续测试无意义
    bool linkBroken() const { return baud_changed_ || id_changed_; }

    void shutdown()
    {
        sensor_.stopOutput();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        sensor_.stopRxThread();
    }

    TorqueSensor &sensor() { return sensor_; }

private:
    const Options &opt_;
    SocketCanInterface &can_;
    TorqueSensor sensor_;
    bool baud_changed_ = false;
    bool id_changed_ = false;
};

// =====================================================================
//  交互菜单
// =====================================================================
void runMenu(SensorTester &tester, const Options &opt)
{
    std::vector<TestResult> results;
    while (!hands::interrupted())
    {
        std::printf("\n---- 菜单 ------------------------------------\n");
        std::printf("  1 单次查询   2 连续输出   3 零偏校准   4 停止输出\n");
        if (opt.allow_config)
            std::printf("  5 改波特率(危险)   6 改 ID(危险)\n");
        std::printf("  q 退出\n");
        std::string line;
        if (!askLine("选择: ", &line))
            break;
        if (line == "q" || line == "Q")
            break;
        if (tester.linkBroken())
        {
            std::printf("配置已修改，链路已断——请按提示重启 CAN/换 ID 后重跑。\n");
            break;
        }
        TestResult r;
        if (line == "1") r = tester.testSingle();
        else if (line == "2") r = tester.testContinuous();
        else if (line == "3") r = tester.testZeroCalib();
        else if (line == "4") r = tester.testStop();
        else if (line == "5" && opt.allow_config) r = tester.testSetBaud();
        else if (line == "6" && opt.allow_config) r = tester.testSetId();
        else
        {
            std::printf("无效选择\n");
            continue;
        }
        std::printf("  → [%s] %s：%s\n", r.pass ? "PASS" : "FAIL", r.name.c_str(),
                    r.detail.c_str());
        results.push_back(r);
        if (tester.linkBroken())
            break;
    }
    printSummary(results);
}

} // namespace

int main(int argc, char **argv)
{
    hands::install_interrupt_handler();

    Options opt;
    if (!parseOptions(argc, argv, &opt))
        return 1;

    std::printf("==============================================\n");
    std::printf("  坤维 HIT 扭矩传感器测试 demo (HIT-V2.0)\n");
    std::printf("==============================================\n");
    std::printf("  接口 %s @ %d bps   Rx_ID=0x%02X  Tx_ID=0x%02X\n", opt.can.c_str(),
                opt.bitrate, opt.rx_id, opt.tx_id);
    std::printf("  模式：%s   连续 %d Hz × %d s   零偏 %d 样本   日志：%s\n",
                opt.menu ? "交互菜单" : "自动自检 1~4", rateHz(opt.rate),
                opt.continuous_seconds, opt.calib_samples, opt.logging ? "开" : "关");
    if (opt.allow_config)
        std::printf("  ⚠ 已解锁危险项（改波特率/改 ID），仅菜单模式可选\n");
    std::printf("----------------------------------------------\n");

    SocketCanInterface can;
    if (!can.open(opt.can.c_str(), opt.bitrate))
    {
        std::fprintf(stderr, "[错误] 打开 %s 失败（先 sudo ./build/bin/kcanctl up %s %d）\n",
                     opt.can.c_str(), opt.can.c_str(), opt.bitrate);
        return 1;
    }

    SensorTester tester(opt, can);
    tester.sensor().startRxThread();

    std::vector<TestResult> results;
    if (opt.menu)
    {
        runMenu(tester, opt);
    }
    else
    {
        // 自动模式：1 → 2 → 3 → 4 顺序执行；单项失败不中断后续
        //（停止项仍要跑，保证退出前传感器已停）。
        results.push_back(tester.testSingle());
        std::printf("  → [%s] %s\n", results.back().pass ? "PASS" : "FAIL",
                    results.back().detail.c_str());
        if (!hands::interrupted() && results.back().pass)
        {
            results.push_back(tester.testContinuous());
            std::printf("  → [%s] %s\n", results.back().pass ? "PASS" : "FAIL",
                        results.back().detail.c_str());
        }
        if (!hands::interrupted() && results.size() >= 2 && results[1].pass)
        {
            results.push_back(tester.testZeroCalib());
            std::printf("  → [%s] %s\n", results.back().pass ? "PASS" : "FAIL",
                        results.back().detail.c_str());
        }
        if (!hands::interrupted())
        {
            results.push_back(tester.testStop());
            std::printf("  → [%s] %s\n", results.back().pass ? "PASS" : "FAIL",
                        results.back().detail.c_str());
        }
        printSummary(results);
    }

    // 收尾：先停传感器输出，再停接收线程，最后关总线
    tester.shutdown();
    can.close();

    int fail = 0;
    for (const TestResult &r : results)
        if (r.ran && !r.pass)
            ++fail;
    if (hands::interrupted())
    {
        std::printf("\n[中断] Ctrl+C 退出（传感器已停止输出）\n");
        return 2;
    }
    std::printf("\n[完成] 传感器已停止输出，CAN 已关闭\n");
    return fail == 0 ? 0 : 1;
}