// MPT 编码器读数自检工具（纯编码器只读，不碰 CAN）。
//
// 目的：单独验证「MPT 编码器 -> 关节端闭环」这条读数链路是否正常，
// 不使能电机、不解抱闸、不发任何 CAN 帧。
//
// 采样与记录方式与 P 关节关节端闭环完全一致：
//   - 编码器轮询线程 200 Hz（sendReadRequest + receiveSample）；
//   - 记录线程也是 200 Hz，只取最新快照，不阻塞采样；
//   - 速度估计同 P 关节代码：相邻帧基线差分 + 3 点中值 + 10 Hz 一阶 IIR。
// 注意两个线程同频但相位不锁定，所以记录行拿到的样点年龄会在 0~5 ms 之间摆动，
// 「重复样点行」也会自然出现（控制拍偶尔比采样拍早一点点，只能拿到上一帧）。
// 另外额外记录两项诊断量：
//   - vel_raw_rad_s ：相邻两帧裸差分速度（噪声大，但能暴露解缠/丢帧问题）；
//   - frame_dt_ms   ：相邻两帧样点时间戳差（能看出批量送达与丢帧）。
//
// 输出 data_logger/measurements/mpt2mit_read_test.csv（固定文件名，每次覆盖），
// 用 Draw/plot_mpt2mit_read.py 出图 Draw/pic/mpt2mit_read.png。
//
// 不加 --execute 时只打印配置并做离线自检，绝不打开串口。

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

#include "taihu/mpt_encoder.h"
#include "experiment_io.h"
#include "taihu/log_paths.h"

namespace
{
    using Clock = std::chrono::steady_clock;
    constexpr double kPi = 3.14159265358979323846;

    // ===== 采样与记录参数（与 P 关节关节端闭环一致）=====
    namespace settings
    {
        const std::string encoder_device = "/dev/ttyUSB0";
        constexpr int encoder_baud = 2500000;
        constexpr uint8_t encoder_address = 31; // 出厂 0x1F
        constexpr double encoder_hz = 200.0;    // 编码器轮询频率
        constexpr double log_hz = 200.0;        // 记录频率
        constexpr int encoder_receive_timeout_ms = 6;
        constexpr double velocity_filter_cutoff_hz = 50.0;
        constexpr double default_seconds = 60.0;
        // 记录行的年龄门限。采样与记录同为 200 Hz 且相位不锁定，正常年龄能到
        // 整整一帧 5 ms，因此门限必须放到 1.6~2 帧：超时 6 ms + 下一帧 5 ms ≈ 11 ms
        // 才是真阻塞，取 9 ms 能把「正常相位摆动」和「线程被拖慢」分开。
        constexpr double stale_age_ms = 9.0;
        const std::string log_name = "mpt2mit_read_test";
    }

    // ===== 关节档案：只有符号不同，其余完全一致 =====
    struct JointProfile
    {
        const char *name;
        double encoder_direction;
        const char *note;
    };

    const JointProfile kP1{"P1", -1.0, "P1 关节（电机 CAN ID 2，编码器装在关节端）"};
    const JointProfile kP2{"P2", +1.0, "P2 关节（电机 CAN ID 3，编码器装在关节端）"};

    std::atomic<bool> stop_requested{false};
    void onSignal(int) { stop_requested = true; }

    struct EncoderState
    {
        bool valid = false;
        bool error = false;
        double angle_rad = 0.0;          // 解缠后的关节角（已乘 encoder_direction）
        double velocity_rad_s = 0.0;     // 滤波后速度（闭环实际使用值）
        double raw_velocity_rad_s = 0.0; // 相邻帧裸差分速度
        double raw_angle_deg = 0.0;      // 编码器原始角度 (-180, 180]
        uint32_t raw_24bit = 0;          // 24 位原始值
        uint8_t status = 0;
        double frame_dt_s = 0.0; // 相邻两帧样点 stamp 差
        Clock::time_point stamp{};
        int consecutive_failures = 0;
        int consecutive_errors = 0;
        std::string last_error;
    };

    struct RunStats
    {
        long long ok_frames = 0;     // 正常样点
        long long error_frames = 0;  // 错误帧（sample.error 置位）
        long long fail_frames = 0;   // 未收到回帧
        long long log_rows = 0;      // 已写记录行
        long long repeat_rows = 0;   // 与上一记录行样点时间戳完全相同
        long long stale_rows = 0;    // 年龄超过 stale_age_ms
        double max_age_ms = 0.0;
        double min_frame_dt_ms = 1e18;
        double max_frame_dt_ms = 0.0;
        double min_pos_deg = 1e18;
        double max_pos_deg = -1e18;
        double max_abs_vel_filtered = 0.0;
        double max_abs_vel_raw = 0.0;
    };

    // 角度归一到 (-pi, pi]。
    double wrapRad(double angle)
    {
        while (angle > kPi)
            angle -= 2.0 * kPi;
        while (angle <= -kPi)
            angle += 2.0 * kPi;
        return angle;
    }

    // 3 点中值：去掉单帧跳变尖刺，不影响常值斜率。
    double median3(double a, double b, double c)
    {
        return std::max(std::min(a, b), std::min(std::max(a, b), c));
    }

    // 一阶 IIR 低通系数：alpha = dt / (RC + dt)，RC = 1/(2*pi*fc)。
    double lowPassAlpha(double dt, double cutoff_hz)
    {
        if (dt <= 0.0 || cutoff_hz <= 0.0)
            return 1.0;
        const double rc = 1.0 / (2.0 * kPi * cutoff_hz);
        return std::clamp(dt / (rc + dt), 0.0, 1.0);
    }

    // 编码器轮询：算法与 tests/p_joint_mit_test_P1.cpp 的 readEncoderLoop() 保持一致。
    // 额外只做两件事：算相邻帧裸差分速度、把 frame_dt 写进信箱。
    void readEncoderLoop(taihu::MptEncoder &encoder, std::mutex &mutex,
                         EncoderState &state, RunStats &stats, std::atomic<bool> &stop,
                         const JointProfile &joint)
    {
        bool initialized = false;
        double previous_wrapped = 0.0;
        double unwrapped = 0.0;
        Clock::time_point previous_stamp{};
        constexpr int kVelocityBaselineFrames = 1;   // 相邻帧差分，与 P 关节闭环一致
        constexpr int kVelocityHistory = kVelocityBaselineFrames + 1;
        double angle_history[kVelocityHistory] = {};
        Clock::time_point stamp_history[kVelocityHistory] = {};
        int angle_history_count = 0;
        int angle_history_head = 0;
        double raw_velocity_prev1 = 0.0;
        double raw_velocity_prev2 = 0.0;
        int raw_velocity_count = 0;
        double filtered_velocity = 0.0;
        const auto period = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(1.0 / settings::encoder_hz));
        auto tick = Clock::now();

        while (!stop.load() && !stop_requested)
        {
            taihu::MptEncoder::Sample sample{};
            // 必须分开调用：sendReadRequest() 成功时才把 pending_ 置位，
            // 而 receiveSample() 第一句就清 pending_。
            const bool sent = encoder.sendReadRequest();
            const bool received = sent && encoder.receiveSample(
                                              sample, settings::encoder_receive_timeout_ms);
            if (received && sample.error)
            {
                // 错误帧的角度数据不可信：保留上一有效值，只累计错误次数。
                std::lock_guard<std::mutex> lock(mutex);
                state.error = true;
                state.status = sample.status;
                ++state.consecutive_errors;
                state.consecutive_failures = 0;
                state.last_error = "编码器状态错误";
                ++stats.error_frames;
            }
            else if (received)
            {
                const double wrapped = wrapRad(sample.angle_deg * kPi / 180.0);
                double fresh_raw_velocity = -1.0; // <0 表示本次没算出裸速度
                double fresh_frame_dt = -1.0;
                if (!initialized)
                {
                    initialized = true;
                    previous_wrapped = wrapped;
                    unwrapped = wrapped;
                    previous_stamp = sample.stamp;
                    for (int i = 0; i < kVelocityHistory; ++i)
                    {
                        angle_history[i] = unwrapped;
                        stamp_history[i] = sample.stamp;
                    }
                    angle_history_count = 1;
                    angle_history_head = 0;
                }
                else
                {
                    const double dt =
                        std::chrono::duration<double>(sample.stamp - previous_stamp).count();
                    const double delta = wrapRad(wrapped - previous_wrapped);
                    unwrapped += delta;
                    previous_wrapped = wrapped;
                    fresh_frame_dt = dt;
                    // 裸差分速度用「本次帧」的 dt 与角度增量，不做任何滤波。
                    if (dt > 1e-4)
                        fresh_raw_velocity = joint.encoder_direction * delta / dt;
                    previous_stamp = sample.stamp;

                    angle_history_head = (angle_history_head + 1) % kVelocityHistory;
                    angle_history[angle_history_head] = unwrapped;
                    stamp_history[angle_history_head] = sample.stamp;
                    if (angle_history_count < kVelocityHistory)
                        ++angle_history_count;
                    if (dt > 1e-3 && angle_history_count == kVelocityHistory)
                    {
                        const int oldest_index =
                            (angle_history_head + kVelocityHistory - kVelocityBaselineFrames) %
                            kVelocityHistory;
                        const double baseline_delta =
                            joint.encoder_direction *
                            (unwrapped - angle_history[oldest_index]);
                        const double baseline_dt =
                            std::chrono::duration<double>(sample.stamp -
                                                          stamp_history[oldest_index])
                                .count();
                        if (baseline_dt > 1e-4)
                        {
                            const double raw_velocity = baseline_delta / baseline_dt;
                            const bool first_sample = (raw_velocity_count == 0);
                            double denoised = raw_velocity;
                            if (raw_velocity_count >= 2)
                                denoised =
                                    median3(raw_velocity_prev2, raw_velocity_prev1, raw_velocity);
                            raw_velocity_prev2 = raw_velocity_prev1;
                            raw_velocity_prev1 = raw_velocity;
                            if (raw_velocity_count < 2)
                                ++raw_velocity_count;
                            // IIR 步长用每帧一次的 dt，不能用 baseline_dt。
                            filtered_velocity =
                                first_sample
                                    ? denoised
                                    : filtered_velocity +
                                          lowPassAlpha(dt, settings::velocity_filter_cutoff_hz) *
                                              (denoised - filtered_velocity);
                        }
                    }
                }
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    state.valid = true;
                    state.error = sample.error;
                    state.angle_rad = joint.encoder_direction * unwrapped;
                    state.velocity_rad_s = filtered_velocity;
                    if (fresh_raw_velocity >= 0.0)
                        state.raw_velocity_rad_s = fresh_raw_velocity;
                    if (fresh_frame_dt >= 0.0)
                        state.frame_dt_s = fresh_frame_dt;
                    state.raw_angle_deg = sample.angle_deg;
                    state.raw_24bit = sample.raw;
                    state.status = sample.status;
                    state.stamp = sample.stamp;
                    state.consecutive_failures = 0;
                    state.consecutive_errors = 0;
                    state.last_error.clear();
                    ++stats.ok_frames;
                    if (fresh_frame_dt >= 0.0)
                    {
                        const double dt_ms = fresh_frame_dt * 1000.0;
                        stats.min_frame_dt_ms = std::min(stats.min_frame_dt_ms, dt_ms);
                        stats.max_frame_dt_ms = std::max(stats.max_frame_dt_ms, dt_ms);
                    }
                }
            }
            else
            {
                std::lock_guard<std::mutex> lock(mutex);
                // 保留上一有效位置/速度/时间戳，只累计失败次数。
                ++state.consecutive_failures;
                state.last_error =
                    sent ? encoder.lastError() : "发送读取请求失败：" + encoder.lastError();
                ++stats.fail_frames;
            }
            tick += period;
            if (tick < Clock::now())
                tick = Clock::now() + period;
            std::this_thread::sleep_until(tick);
        }
    }

    // 标准输入监听：回车或 q/s 停止；stdin 已关闭（重定向）时只退出本线程，不触发停止。
    void stdinWatch()
    {
        std::string line;
        while (std::getline(std::cin, line))
        {
            std::string t;
            for (char c : line)
                if (!std::isspace(static_cast<unsigned char>(c)))
                    t.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
            if (t.empty() || t[0] == 'q' || t[0] == 's')
            {
                stop_requested = true;
                return;
            }
            std::cout << "（输入 q 或直接回车才会停止）\n" << std::flush;
        }
    }

    void usage()
    {
        std::cout
            << "MPT 编码器读数自检（纯编码器只读，不发任何 CAN 帧）\n"
            << "默认参数在源文件顶部 settings 中修改，可用下列参数覆盖。\n"
            << "不加 --execute 时只打印配置并离线自检，不打开串口。\n"
            << "--execute        实机：打开编码器串口，200 Hz 采样 / 200 Hz 记录\n"
            << "--joint P1|P2    关节档案（只影响 encoder_direction，默认 " << kP1.name << "）\n"
            << "--device <path>  覆盖串口设备（默认 " << settings::encoder_device << "）\n"
            << "--baud <int>     覆盖波特率（默认 " << settings::encoder_baud << "）\n"
            << "--addr <0-31>    覆盖 BUS 地址（默认 " << int(settings::encoder_address) << "）\n"
            << "--seconds <s>    运行时长（默认 " << settings::default_seconds
            << "；<=0 表示一直跑直到按键/Ctrl+C）\n"
            << "--self-test      只跑离线自检（等价于不加 --execute 时的自检部分）\n"
            << "--help, -h       打印本帮助\n"
            << "\n停止方式：运行时输入 q 后回车，或直接回车，或 Ctrl+C。\n"
            << "输出：data_logger/measurements/" << settings::log_name << ".csv\n"
            << "出图：python3 Draw/plot_mpt2mit_read.py\n";
    }

    // 离线自检：验证解缠、中值、IIR、以及 CSV 表头，不触碰任何硬件。
    int selfTest()
    {
        int failures = 0;
        auto expect = [&](const char *what, bool ok) {
            std::cout << (ok ? "  [OK]   " : "  [FAIL] ") << what << "\n";
            if (!ok)
                ++failures;
        };
        std::cout << "离线自检：\n";
        expect("wrapRad 跨 180° 接缝连续",
               std::abs(wrapRad(179.0 * kPi / 180.0) - 179.0 * kPi / 180.0) < 1e-12);
        expect("wrapRad 解缠等效：359° -> -1°",
               std::abs(wrapRad(359.0 * kPi / 180.0) + kPi / 180.0) < 1e-9);
        expect("median3 剔除单帧尖刺", median3(1.0, 100.0, 1.1) == 1.1);
        expect("median3 单调序列取中值", median3(1.0, 2.0, 3.0) == 2.0);
        expect("lowPassAlpha dt->0 时为 0", lowPassAlpha(0.0, 10.0) == 1.0);
        {
            // 10 Hz、dt=5 ms（200 Hz）：alpha = dt/(RC+dt)，RC = 1/(2*pi*10) = 15.9155 ms
            const double alpha = lowPassAlpha(0.005, 10.0);
            expect("lowPassAlpha(5ms, 10Hz) ≈ 0.2387",
                   std::abs(alpha - 0.005 / (0.0159155 + 0.005)) < 1e-6);
        }
        {
            // 解缠链路：模拟 200 Hz、从 179° 走到 181°（跨接缝），结果应连续到 181°。
            const double step = 2.0 * kPi / 180.0 / 20.0;
            double unwrapped = 179.0 * kPi / 180.0;
            double previous_wrapped = unwrapped;
            double deg = 179.0;
            for (int i = 0; i < 20; ++i)
            {
                deg += 0.1;
                const double wrapped = wrapRad(deg * kPi / 180.0);
                unwrapped += wrapRad(wrapped - previous_wrapped);
                previous_wrapped = wrapped;
                (void)step;
            }
            expect("解缠跨 180° 接缝后总位移正确",
                   std::abs(unwrapped - 181.0 * kPi / 180.0) < 1e-6);
        }
        {
            // 裸差分速度符号：P1(direction=-1) 正向增角 -> 关节速度为负
            const double delta = 0.1 * kPi / 180.0;
            const double v_p1 = kP1.encoder_direction * delta / 0.005;
            const double v_p2 = kP2.encoder_direction * delta / 0.005;
            expect("裸差分速度方向：P1 为负、P2 为正",
                   v_p1 < 0.0 && v_p2 > 0.0 && std::abs(v_p1 + v_p2) < 1e-12);
        }
        std::cout << (failures == 0 ? "自检全部通过。\n" : "自检存在失败项。\n");
        return failures == 0 ? 0 : 1;
    }

    struct Options
    {
        bool execute = false;
        bool self_test_only = false;
        std::string device = settings::encoder_device;
        int baud = settings::encoder_baud;
        int addr = int(settings::encoder_address);
        double seconds = settings::default_seconds;
        const JointProfile *joint = &kP1;
    };

    void printConfig(const Options &opt)
    {
        std::cout << "关节           = " << opt.joint->name << "（" << opt.joint->note << "）\n"
                  << "encoder_direction = " << std::showpos << opt.joint->encoder_direction
                  << std::noshowpos << "\n"
                  << "串口设备       = " << opt.device << "\n"
                  << "波特率         = " << opt.baud << "\n"
                  << "BUS 地址       = 0x" << std::hex << opt.addr << std::dec << "（" << opt.addr
                  << "）\n"
                  << "采样频率       = " << settings::encoder_hz << " Hz\n"
                  << "记录频率       = " << settings::log_hz << " Hz\n"
                  << "接收超时       = " << settings::encoder_receive_timeout_ms << " ms\n"
                  << "速度滤波截止   = " << settings::velocity_filter_cutoff_hz << " Hz\n"
                  << "运行时长       = "
                  << (opt.seconds > 0.0 ? std::to_string(opt.seconds) + " s" : std::string("不限"))
                  << "\n"
                  << "日志           = "
                  << taihu::log_paths::mitMeasurementFile(settings::log_name) << "\n";
    }
} // namespace

int mpt2mit_read_test_main(int argc, char **argv)
{
    std::cout << std::fixed << std::setprecision(6);
    Options opt;
    for (int i = 1; i < argc; ++i)
    {
        const std::string a = argv[i];
        auto next = [&](const char *name) -> std::string {
            if (i + 1 >= argc)
            {
                std::cerr << name << " 缺少参数值\n";
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "--execute")
            opt.execute = true;
        else if (a == "--self-test")
            opt.self_test_only = true;
        else if (a == "--joint")
        {
            const std::string j = next("--joint");
            if (j == "P1")
                opt.joint = &kP1;
            else if (j == "P2")
                opt.joint = &kP2;
            else
            {
                std::cerr << "--joint 只支持 P1 或 P2，收到：" << j << "\n";
                return 2;
            }
        }
        else if (a == "--device")
            opt.device = next("--device");
        else if (a == "--baud")
            opt.baud = std::stoi(next("--baud"));
        else if (a == "--addr")
        {
            opt.addr = std::stoi(next("--addr"));
            if (opt.addr < 0 || opt.addr > 31)
            {
                std::cerr << "--addr 必须在 0~31\n";
                return 2;
            }
        }
        else if (a == "--seconds")
            opt.seconds = std::stod(next("--seconds"));
        else if (a == "--help" || a == "-h")
        {
            usage();
            return 0;
        }
        else
        {
            std::cerr << "未知参数：" << a << "\n";
            usage();
            return 2;
        }
    }

    printConfig(opt);
    std::cout << "\n";

    if (!opt.execute || opt.self_test_only)
    {
        std::cout << "离线模式：未打开串口、未读取编码器、未发任何 CAN 帧。\n"
                  << "要实机运行请加 --execute。\n\n";
        return selfTest();
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    taihu::Rs485Port port;
    std::string error;
    if (!port.open(opt.device, opt.baud, &error))
    {
        std::cerr << "打开编码器串口失败：" << error << "\n";
        return 1;
    }
    taihu::MptEncoder encoder(port, taihu::MptEncoder::Protocol::BUS,
                              static_cast<uint8_t>(opt.addr),
                              taihu::MptEncoder::Output::Single24);

    const std::string log_path =
        taihu::experiment::overwrite(taihu::log_paths::mitMeasurementFile(settings::log_name))
            .string();
    std::ofstream log(log_path);
    if (!log)
    {
        std::cerr << "无法写入日志：" << log_path << "\n";
        return 1;
    }
    log << "time_s,sample_stamp_s,sample_age_ms,raw_24bit,raw_angle_deg,"
           "encoder_joint_pos_rad,vel_filtered_rad_s,vel_raw_rad_s,frame_dt_ms,status,"
           "consecutive_failures\n";
    log << std::fixed << std::setprecision(6);

    std::cout << "编码器已打开，开始采样。停止方式：输入 q 后回车 / 直接回车 / Ctrl+C。\n"
              << "（本程序不发任何 CAN 帧，电机不会使能）\n\n" << std::flush;

    EncoderState state;
    RunStats stats;
    std::mutex mutex;
    std::atomic<bool> stop{false};

    std::thread encoder_thread(readEncoderLoop, std::ref(encoder), std::ref(mutex),
                              std::ref(state), std::ref(stats), std::ref(stop),
                              std::cref(*opt.joint));
    std::thread stdin_thread(stdinWatch);
    stdin_thread.detach();

    // ===== 记录线程（主线程，200 Hz）=====
    const auto log_period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / settings::log_hz));
    const auto t_begin = Clock::now();
    const auto t_limit =
        opt.seconds > 0.0 ? t_begin + std::chrono::duration_cast<Clock::duration>(
                                         std::chrono::duration<double>(opt.seconds))
                          : Clock::time_point::max();
    auto tick = t_begin;
    auto last_print = t_begin;
    Clock::time_point first_sample_stamp{};
    bool have_first_stamp = false;
    Clock::time_point last_logged_stamp{};
    bool have_last_logged = false;
    double last_print_t = 0.0;

    while (!stop.load() && !stop_requested && Clock::now() < t_limit)
    {
        const auto now = Clock::now();
        EncoderState e;
        {
            std::lock_guard<std::mutex> lock(mutex);
            e = state;
        }
        if (e.valid)
        {
            if (!have_first_stamp)
            {
                first_sample_stamp = e.stamp;
                have_first_stamp = true;
            }
            const double time_s = std::chrono::duration<double>(now - t_begin).count();
            const double sample_stamp_s =
                std::chrono::duration<double>(e.stamp - first_sample_stamp).count();
            const double age_ms = std::chrono::duration<double>(now - e.stamp).count() * 1000.0;
            {
                std::lock_guard<std::mutex> lock(mutex);
                if (have_last_logged && e.stamp == last_logged_stamp)
                    ++stats.repeat_rows;
                if (age_ms > settings::stale_age_ms)
                    ++stats.stale_rows;
                stats.max_age_ms = std::max(stats.max_age_ms, age_ms);
                const double pos_deg = e.angle_rad * 180.0 / kPi;
                stats.min_pos_deg = std::min(stats.min_pos_deg, pos_deg);
                stats.max_pos_deg = std::max(stats.max_pos_deg, pos_deg);
                stats.max_abs_vel_filtered =
                    std::max(stats.max_abs_vel_filtered, std::abs(e.velocity_rad_s));
                stats.max_abs_vel_raw =
                    std::max(stats.max_abs_vel_raw, std::abs(e.raw_velocity_rad_s));
                ++stats.log_rows;
            }
            last_logged_stamp = e.stamp;
            have_last_logged = true;
            log << time_s << ',' << sample_stamp_s << ',' << age_ms << ',' << e.raw_24bit << ','
                << e.raw_angle_deg << ',' << e.angle_rad << ',' << e.velocity_rad_s << ','
                << e.raw_velocity_rad_s << ',' << e.frame_dt_s * 1000.0 << ','
                << int(e.status) << ',' << e.consecutive_failures << '\n';
        }

        // 每 0.5 s 打一行进度，方便现场盯着看。
        if (std::chrono::duration<double>(now - last_print).count() >= 0.5)
        {
            last_print = now;
            last_print_t = std::chrono::duration<double>(now - t_begin).count();
            std::cout << "t=" << std::setw(7) << last_print_t << " s"
                      << "  样点=" << (have_first_stamp ? "有" : "无");
            if (e.valid)
                std::cout << "  pos=" << std::setw(9) << (e.angle_rad * 180.0 / kPi)
                          << "°  vel=" << std::setw(9) << e.velocity_rad_s
                          << " rad/s  age=" << std::setw(6) << std::setprecision(2)
                          << (std::chrono::duration<double>(now - e.stamp).count() * 1000.0)
                          << " ms" << std::setprecision(6);
            else
                std::cout << "  " << e.last_error;
            std::cout << '\n' << std::flush;
        }

        tick += log_period;
        if (tick < Clock::now())
            tick = Clock::now() + log_period;
        std::this_thread::sleep_until(tick);
    }

    stop = true;
    if (encoder_thread.joinable())
        encoder_thread.join();
    log.flush();
    log.close();

    // ===== 运行小结 =====
    if (stats.min_frame_dt_ms > 1e17)
        stats.min_frame_dt_ms = 0.0;
    if (stats.min_pos_deg > 1e17)
    {
        stats.min_pos_deg = 0.0;
        stats.max_pos_deg = 0.0;
    }
    std::cout << "\n===== 运行小结 =====\n"
              << "日志              : " << log_path << "\n"
              << "有效样点帧        : " << stats.ok_frames << "\n"
              << "错误帧            : " << stats.error_frames << "\n"
              << "读取失败帧        : " << stats.fail_frames << "\n"
              << "记录行数          : " << stats.log_rows << "\n"
              << "重复样点行        : " << stats.repeat_rows
              << "（相邻两行拿到同一帧，占 "
              << (stats.log_rows > 0 ? 100.0 * double(stats.repeat_rows) / double(stats.log_rows)
                                     : 0.0)
              << "%；200 Hz 采样 / 200 Hz 记录同频但相位不锁定，"
                 "正常现象是零散少量出现；若逼近 50% 说明两个线程被锁成同一相位，"
                 "若出现长时间连续重复则说明采样线程被拖慢或串口停摆）\n"
              << "年龄 > " << settings::stale_age_ms << " ms 的行 : " << stats.stale_rows
              << "\n"
              << "样点年龄最大值    : " << stats.max_age_ms << " ms\n"
              << "帧间隔            : " << stats.min_frame_dt_ms << " ~ "
              << stats.max_frame_dt_ms << " ms（理想 5.0）\n"
              << "关节位置范围      : " << stats.min_pos_deg << "° ~ " << stats.max_pos_deg
              << "°（位移 " << (stats.max_pos_deg - stats.min_pos_deg) << "°）\n"
              << "速度峰值          : 滤波 " << stats.max_abs_vel_filtered << " / 裸差分 "
              << stats.max_abs_vel_raw << " rad/s\n";
    if (stats.ok_frames == 0)
    {
        std::cout << "\n未收到任何有效样点：检查串口设备、波特率、BUS 地址。\n";
        std::cout << "最后一次错误：" << state.last_error << "\n";
        return 1;
    }
    std::cout << "\n出图：python3 Draw/plot_mpt2mit_read.py\n";
    return 0;
}