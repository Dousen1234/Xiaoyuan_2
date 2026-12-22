// Y 关节（直驱）关节端闭环 MIT 联调测试 —— Y2 专用。
//
// 与 P 关节（tests/p_joint_mit_test_P1.cpp）的唯一结构差异：
//   P 关节的关节角来自外挂 MPT 磁编码器（独立串口 + 独立轮询线程）；
//   Y 关节是直驱（CRA-RI30-40，减速比 101，无锥齿轮副），
//   motor_output_per_joint = 1.0，电机减速箱输出端转角与关节端转角是同一个量，
//   因此关节端闭环「就是电机内部 MIT 闭环 + 本程序的外环 PD」，
//   位置/速度反馈全部取电机自身的 MIT 反馈帧（0x0000.. 之外的 8 字节反馈），
//   不再需要串口、不再需要标零、不再需要编码器线程。
//
// 流程（步骤与 P 轴完全一致，只是第 1~2 步的编码器部分整体删除）：
//   1. 打开 SocketCAN，选择并校验 PT/MIT 模式 0x71=0；
//   2. 输入 RUN 确认后创建日志，读母线电压、清错误位、读原生位置；
//   3. 通道自检（解抱闸前）：零力矩基线窗 + 0.20 Nm 探针窗，比较电流均值差；
//   4. 0x1C 电流=0 解抱闸，复核 0x71=0；
//   5. 通道自检（解抱闸后），不通过则抱闸退出；
//   6. 等电机反馈首个有效帧 → 启动对齐校验（|实际关节角 − 轨迹首点| ≤ 15°）；
//   7. 200 Hz 控制环：外环 PD（关节端单位）→ 力矩换算到电机端 → MIT 力矩帧；
//   8. 收尾：抱闸、打印位移范围与峰值误差。
//
// 参数测定步骤（与 P 轴一致）：
//   a) python3 tools/gen_friction_traj_Y2.py 生成辨识轨迹到
//      data_logger/trajectories/y_joint_trajectory_Y2.csv；
//      本程序把 ff_A/ff_B/ff_C/ff_Fc/ff_b 全部保持 0.0，跑它得到 A 组基线；
//   b) python3 tools/compute_feedforward.py <日志> --kp 40 --kd 2 拟合出前馈常数；
//   c) 把拟合结果填回下面的 ff_* 常数并重编译；
//   d) python3 tools/gen_p2p_traj_Y2.py 生成对照轨迹（覆盖同一个文件，
//      沿用项目「固定文件名、每次覆盖」的约定），跑出 B 组；
//   e) 对比两份日志的峰值跟踪误差与力矩纹波。

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>

#include "experiment_io.h"
#include "taihu/motor_controller.h"
#include "taihu/mit_protocol.h"
#include "taihu/log_paths.h"
#include "taihu/socket_can.h"

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

namespace settings
{
    // ===== 现场实验参数：修改后重新编译 =====
    // CAN 接口可用 --can 覆盖（默认 can0）
    const std::string can_interface = "can0";
    // 固定轨迹：data_logger/trajectories/y_joint_trajectory_Y2.csv（由
    // tools/gen_friction_traj_Y2.py 生成，第 1 轮辨识；对照轨迹换成
    // tools/gen_p2p_traj_Y2.py 的输出，改这里重编译）。
    // 注意轨迹名/日志名是编译期常量，Y1 与 Y2 必须用不同名，否则互相覆盖。
    const std::string trajectory_name = "y_joint_trajectory_Y2";
    // 固定日志：data_logger/measurements/y_joint_mit_test_log_Y2.csv（每次覆盖）
    const std::string log_name = "y_joint_mit_test_log_Y2";
    constexpr unsigned motor_id = 4; // Y2：电机 CAN ID 4

    // ===== Y 关节几何 =====
    // 电机型号：CRA-RI30-40-PRO，电机自身减速比 101，Kt = 0.024 Nm/A，
    // 力矩 ±3.3 Nm（电机端），电流 ±2.0 A。
    const std::string motor_model = "3040";
    // Y 关节是直驱：电机减速箱输出端就是这个关节，没有额外的锥齿轮副。
    // 因此「关节端 / 电机端」的角度比与力矩比都是 1，P 关节这里才是 2.0。
    constexpr double motor_output_per_joint = 1.0;
    // 电机输出端正方向与「程序内关节正方向」的符号关系。
    //
    // 现场实测（taihu_single_motorctl_xCAN 位置模式）：给电机发正指令，
    // 机械上关节实际往负方向走。即 theta_joint = -phi_motor，
    // 由虚功原理 tau_motor * dphi = tau_joint * dtheta 得
    // tau_motor = -tau_joint，负号是物理必然，不是标定选择。
    //
    // 这样定义之后：程序里让关节从 0° 走到 -90°，发出去的电机力矩、以及
    // 电机反馈回来的位置都自洽，和真实机械轨迹完全一致（P2 是同一套做法）。
    // 改这个常数必须同步核对：joint_to_motor_sign 同时用在「位置读回」和
    // 「力矩换算」两处，任何一处漏改都会形成正反馈、一解抱闸就飞车。
    constexpr double joint_to_motor_sign = -1.0;

    // ===== 启动对齐校验 =====
    // 控制环第一拍直接把轨迹首点当作目标发出去（见下方控制循环的
    // rows.front().pos），没有 ramp 也没有软启动。若当前位置与轨迹首点
    // 不一致，第一拍跟踪误差就等于这段偏差，而 max_tracking_error_deg
    // 从第一拍就生效，结果是刚解抱闸就立刻保护停机。
    // 因此进入控制环之前必须先核对「实际关节角」与「轨迹首点」：
    // 超差就直接拒绝运动（此时尚未解抱闸，机器不会被推动）。
    //
    // ★ 注意容差与力矩钳位的关系：实际可用容差 = 钳位 / kp。
    //   kp=40、钳位 2.64 Nm → 只有 3.78°，远小于这里的 15°。
    //   也就是说 15° 是「硬拒绝线」，真正的第一拍容差由力矩钳位决定，
    //   运行时会在 dry-run 打印里显式给出这个换算，避免误导。
    constexpr double startup_align_tolerance_deg = 15.0;

    // ===== 外环 PD（关节端单位）=====
    // Y 关节是直驱，没有 P 关节那套锥齿轮 + 81:1 减速箱的摩擦链：
    //   P 关节实测静摩擦 Tf = 2.31 Nm（关节端），
    //   Y 直驱预计只有 0.1~0.3 Nm（关节端），静差 = Tf / kp 因此小得多。
    //   取 kp=40 → 静差约 0.14~0.43°；且 3040 力矩上限只有 ±3.3 Nm，
    //   kp 再大很容易撞 2.64 Nm 的 80% 钳位（40 → 3.78° 就撞）。
    // 起始点按现场约定取 40 / 2.0，辨识完成后按实测再调。
    constexpr double kp_joint = 40.0; // 关节端外环 Kp (Nm/rad)
    constexpr double kd_joint = 2.0;  // 关节端外环 Kd (Nm·s/rad)

    // ===== 关节端摩擦/重力前馈模型 =====
    // 形式与 P 关节完全一致（同一份 tools/compute_feedforward.py 的模型）：
    //   tau_ff(q, v) = G(q) + Fc0 * sgn(v) + b * v
    //   G(q)         = ff_A*cos(q) + ff_B*sin(q) + ff_C
    // Y 关节竖直安装（转轴与重力方向一致），重力在行程内近乎恒定，
    // 会被 ff_C 完整吸收；保留完整三项是为了兼容可能的非竖直安装。
    //
    // >>> 第 1 轮（A 组基线）前，这五项必须全部为 0.0 <<<
    // 辨识完成后把 tools/compute_feedforward.py 的输出填回来，再跑 B 组。
    constexpr double ff_A = 0.0;   // 重力 cos 分量 (Nm)
    constexpr double ff_B = 0.0;   // 重力 sin 分量 (Nm)
    constexpr double ff_C = 0.0;   // 重力常数分量 (Nm)
    constexpr double ff_Fc = 0.0;  // 库仑摩擦 (Nm)
    constexpr double ff_b = 0.0;   // 粘滞阻尼 (Nm·s/rad)
    // 速度死区 + 到向锁存（latch），与 P1/P2 实现逐字一致。
    // 轨迹速度 |vd| >= 该值时用它决定库仑项符号；进入死区后不再把库仑项
    // 置零（那会让换向点失去摩擦补偿、误差反而变大），而是保持上一次的
    // 运动方向，只有当跟踪误差大到超过 ff_latch_realign_deg 时才按误差符号重对齐。
    constexpr double ff_velocity_deadband = 0.005;  // rad/s
    constexpr double ff_latch_realign_deg = 0.5;    // deg
    // 额外的经验偏置，正常应保持 0.0；只在有明确依据时手填。
    constexpr double feedforward_joint_nm = 0.0;

    // ===== 安全门限 =====
    // 全局系数，乘在「电机端指令力矩」上。1.0 表示不改写外环输出。
    // 调参时可用它整体缩放有效刚度（kp_eff = kp_joint * safety_scale）。
    constexpr double safety_scale = 1.00;
    // 3040 电机端力矩额定 ±3.3 Nm，80% = 2.64 Nm。
    // 注意 P 关节是 5060 的 ±13.2 Nm 的 80% = 10.56 Nm，两者相差 4 倍；
    // Y 直驱没有锥齿轮放大，关节端力矩就等于电机端力矩，不做 /2 换算。
    constexpr double max_command_motor_torque_nm = 2.64;
    // 电流兜底：必须让「力矩钳位先生效、电流门限后生效」，否则钳位形同虚设。
    // 3040 额定 3.3 Nm 对应电流 3.3/(101*0.024) = 1.36 A，取 1.36 A 作门限：
    //   力矩钳位 2.64 Nm 需 1.089 A < 1.36 A  → 钳位先生效 ✅
    //   门限等效 1.36 × 2.424 = 3.30 Nm = 额定 100%，与 P 关节的
    //   1.80 A ≈ 额定 13.2 Nm（98.3%）完全同款语义，余量 1.25 倍。
    // 若按 ±2.0 A 的 20% 取 0.40 A，门限只等效 0.97 Nm = 额定的 29%，
    // 会在跟踪误差 1.39° 时先于钳位（3.78°）触发并抱闸停机，
    // 用户要求的 80% 力矩根本用不上。
    constexpr double max_feedback_current_a = 1.36;
    // 回馈力矩门限必须与发送门限同步：motor_feedback.torque_nm 由实测电流
    // 反算（current_a × 101 × 0.024 = current_a × 2.424），
    // 只要它超限就 sendStop 抱闸。
    constexpr double max_feedback_motor_torque_nm = 2.64;
    // MIT 速度字段 ±18 rad/s（减速箱输出端）的 50% = 9.00 rad/s = 515 °/s。
    constexpr double max_feedback_motor_speed_rad_s = 9.00;
    // 关节端位置软限位（外环保护），越界即触发抱闸。
    // 2026-12-06 用户统一口径：Y2 机械 ±180°，软限位 ±130°（机械内收 50°）。
    // 旧值 ±100°（旧注释机械 ±90° 外扩 10°）作废——软限位必须在机械之内。
    constexpr double joint_position_min_deg = -130.0;
    constexpr double joint_position_max_deg = +130.0;
    constexpr double control_hz = 200.0;
    constexpr double print_hz = 20.0;

    // ===== 速度估计：电机反馈直读 + 一阶 IIR =====
    // 直驱省掉了编码器差分，MIT 反馈帧自带 speed_rad_s（12 bit，±18 rad/s，
    // 分辨率 0.0088 rad/s = 0.5 °/s）。分辨率带来的量化噪声在 40 rad/s²
    // 量级的加加速度上足够小，但仍会经 kd 放大成力矩纹波，因此加一级
    // 一阶 IIR 低通。截止频率按采样率无关的方式计算
    // （alpha = lowPassAlpha(dt, fc)，dt 用控制环实测周期）。
    constexpr double velocity_filter_cutoff_hz = 10.0;

    // 保护的是轨迹跟踪误差 |期望关节位置 − 实际关节位置|，不是相对零位的绝对值。
    // 与力矩钳位谁先触发：手拨误差 e 时关节力矩 = kp * e，
    // 撞 2.64 Nm 所需误差 = 2.64 / 40 = 0.066 rad = 3.78°，
    // 远小于 10°，因此在当前增益下力矩钳位永远先触发，
    // 本门禁实际保护的是「轨迹丢失 / 反馈假值」这类会让误差瞬间跑到几十度的故障。
    constexpr double max_tracking_error_deg = 10.0;
    // 电机反馈走 CAN 且与控制同频，几乎每帧都能收到，保持严格阈值。
    // 200 Hz 下 0.15 s = 30 个控制周期。
    constexpr double motor_feedback_timeout_s = 0.15;
    // 等电机反馈首个有效帧的上限。
    constexpr double startup_timeout_s = 1.0;

    // ===== 通道自检探针（与 safety_scale 解耦）=====
    // 探针只用来确认「给力矩能不能测到电流」，它是诊断而不是控制指令，
    // 因此不乘 safety_scale。
    //
    // 0.20 Nm 电机端 = 0.20 Nm 关节端（直驱无放大），远低于直驱起动摩擦，
    // 自检期间关节不会动。预期电流 = 0.20 / (101 × 0.024) = 0.0825 A
    // （P 关节同探针力矩只有 0.0277 A，Y 的减速比更大力矩常数更小，
    // 同样的力矩需要更大电流，因此 Y 的信噪比反而比 P 更好）。
    // 判定用均值差分：先零力矩空采基线窗，再施加探针力矩，比较两窗均值差，
    // 噪声按 1/sqrt(N) 收敛，不受单点峰值噪声影响。
    constexpr double probe_motor_torque_nm = 0.20;
    constexpr double probe_window_s = 0.6;      // 基线窗与探针窗各 0.6 s
    constexpr double probe_snr_threshold = 6.0; // 判据：均值差 > 6 × 均值标准误
}

namespace
{
    volatile std::sig_atomic_t stop_requested = 0;
    void onSignal(int) { stop_requested = 1; }

    constexpr double kPi = 3.14159265358979323846;

    // 关节端摩擦/重力前馈的实时计算。逐拍用轨迹的位置与速度算，因此换任何
    // 轨迹都自动适配，不需要重新辨识（这是「辨识机构物理量」的意义所在）。
    // 库仑项符号用到向锁存：速度在死区外时用速度定号，进入死区后保持上一次
    // 的运动方向不变（静止时库仑摩擦仍然存在，符号由来向决定），只有当跟踪
    // 误差大到超过 ff_latch_realign_deg 时才按误差符号重新对齐。
    double jointFeedforwardTorque(double target_pos, double target_vel,
                                  double error_rad = 0.0)
    {
        static double latch_sign = +1.0;
        if (target_vel >= settings::ff_velocity_deadband)
        {
            latch_sign = +1.0;
        }
        else if (target_vel <= -settings::ff_velocity_deadband)
        {
            latch_sign = -1.0;
        }
        else if (std::abs(error_rad) > settings::ff_latch_realign_deg * kPi / 180.0)
        {
            latch_sign = (error_rad > 0.0) ? +1.0 : -1.0;
        }
        return settings::ff_A * std::cos(target_pos) +
               settings::ff_B * std::sin(target_pos) +
               settings::ff_C +
               settings::ff_Fc * latch_sign +
               settings::ff_b * target_vel;
    }

    // 一阶 IIR 低通系数：alpha = dt / (RC + dt)，RC = 1/(2*pi*fc)。
    // 用实际 dt 计算而不是固定 alpha，控制周期抖动时等效截止频率保持不变。
    double lowPassAlpha(double dt, double cutoff_hz)
    {
        if (dt <= 0.0 || cutoff_hz <= 0.0)
            return 1.0;
        const double rc = 1.0 / (2.0 * kPi * cutoff_hz);
        return std::clamp(dt / (rc + dt), 0.0, 1.0);
    }

    bool read8ByteMode(taihu::CanInterface &can, unsigned id, uint32_t &mode)
    {
        can.drain();
        taihu::CanFrame q{};
        q.id = id;
        q.dlc = 1;
        q.data[0] = 0x71;
        if (!can.send(q))
            return false;
        const auto deadline = Clock::now() + std::chrono::milliseconds(500);
        while (Clock::now() < deadline && !stop_requested)
        {
            taihu::CanFrame f{};
            if (!can.receive(f, 20))
                continue;
            if (f.id == id && !f.is_extended && f.dlc == 5 && f.data[0] == 0x71)
            {
                mode = static_cast<uint32_t>(f.data[1]) |
                       (static_cast<uint32_t>(f.data[2]) << 8) |
                       (static_cast<uint32_t>(f.data[3]) << 16) |
                       (static_cast<uint32_t>(f.data[4]) << 24);
                return true;
            }
        }
        return false;
    }

    // 协议设置项规定：0x71=0 为人型接口 PT/MIT，0x71=1 为轮廓位置。
    // 写入没有应答，因此发送后必须再读回确认。
    bool setMitMode(taihu::CanInterface &can, unsigned id)
    {
        can.drain();
        taihu::CanFrame w{};
        w.id = id;
        w.dlc = 5;
        w.data[0] = 0x71;
        w.data[1] = 0;
        if (!can.send(w))
            return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        uint32_t mode = 0;
        return read8ByteMode(can, id, mode) && mode == 0;
    }

    void sendStop(taihu::CanInterface &can, unsigned id)
    {
        taihu::CanFrame f{};
        f.id = id;
        f.dlc = 1;
        f.data[0] = 0x02;
        if (!can.send(f))
            std::cerr << "停止帧发送失败，请使用现场急停\n";
    }

    bool readMotorFeedback(taihu::CanInterface &can, unsigned id,
                           const taihu::MitModel &model,
                           taihu::MitFeedback &latest,
                           Clock::time_point &stamp)
    {
        bool got = false;
        taihu::CanFrame f{};
        for (int i = 0; i < 32 && can.receive(f, 0); ++i)
        {
            if (f.id != id || f.is_extended || f.dlc != 8 || f.data[0] != 1)
                continue;
            taihu::MitFeedback decoded{};
            if (taihu::unpackMitFeedback(model, f, decoded))
            {
                latest = decoded;
                stamp = Clock::now();
                got = true;
            }
        }
        return got;
    }

    // 0x0A 错误位定义，来源：docs/腿臂状态反馈与状态码说明.md 附录 A（出自官方协议表）。
    // 只列已定义的位，未定义位按原始十六进制显示。
    std::string decodeErrorBits(uint32_t bits)
    {
        std::string text;
        struct Entry
        {
            uint32_t mask;
            const char *name;
        };
        static const Entry kTable[] = {
            {0x00000001u, "内部软件错误"},
            {0x00000002u, "过压"},
            {0x00000004u, "欠压"},
            {0x00000010u, "启动错误"},
            {0x00000020u, "速度反馈错误"},
            {0x00000040u, "过流"},
            {0x00000080u, "软件错误"},
            {0x00010000u, "编码器通讯错误"},
            {0x00020000u, "电机温度过高"},
            {0x00040000u, "电路板温度过高"},
            {0x00080000u, "驱动芯片错误"},
        };
        uint32_t covered = 0;
        for (const auto &e : kTable)
        {
            if ((bits & e.mask) == 0)
                continue;
            covered |= e.mask;
            if (!text.empty())
                text += ", ";
            text += e.name;
        }
        const uint32_t unknown = bits & ~covered;
        if (unknown != 0)
        {
            char tail[48];
            std::snprintf(tail, sizeof(tail), "%s未定义位 0x%08X",
                          text.empty() ? "" : ", ", unknown);
            text += tail;
        }
        if (text.empty())
            text = "无";
        return text;
    }

    // 通道自检：给一个已知能产生电流的小力矩，用反馈电流判断驱动器输出级
    // 是否真的在工作。这比「看 0x71 回读」可靠得多——0x71 只是 8 字节模式
    // 选择，与使能无关；去使能时命令照常被接收、反馈照常回读，
    // 唯一能区分的是电流有没有真的流出。
    //
    // 判据说明（为什么不能再用「单点峰值 > 固定门限」）：
    //   电流单点噪声峰值可达 0.03 A 量级，固定门限 0.02 A 无论驱动器是否
    //   出力都必然报「通过」，自检形同虚设。
    // 现改为均值差分：同一窗口内电流近似白噪声，均值标准误 = std / sqrt(N)。
    //   0.6 s @200 Hz = 120 点 → SE 约 0.0008 A
    //   Y 关节 0.20 Nm 探针预期电流 0.0825 A → 信噪比约 100σ
    //   判据取 6×SE，留足裕量。
    struct PowerProbe
    {
        bool alive = false;
        double base_mean = 0.0;  // 零力矩基线窗电流
        double probe_mean = 0.0; // 探针力矩窗电流
        double delta = 0.0;      // probe_mean - base_mean
        double std_error = 0.0;  // 均值差的标准误
        double threshold = 0.0;  // 判定门限 = snr_threshold * std_error
        double expected = 0.0;   // 由探针力矩推算的预期电流
        double snr = 0.0;        // delta / std_error
    };

    // 在一个窗口内以 hz 频率发送固定力矩并采集电流，返回均值与标准差。
    bool collectCurrentWindow(taihu::CanInterface &can, unsigned id, const taihu::MitModel &model,
                              double torque_nm, double seconds, double hz,
                              double &mean_a, double &std_a, std::size_t &count)
    {
        const auto period = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(1.0 / hz));
        taihu::MitFeedback feedback{};
        auto stamp = Clock::now();
        auto tick = Clock::now();
        const auto deadline = tick + std::chrono::duration_cast<Clock::duration>(
                                         std::chrono::duration<double>(seconds));
        double sum = 0.0;
        double sum_sq = 0.0;
        count = 0;
        while (Clock::now() < deadline && !stop_requested)
        {
            const auto frame = taihu::packMitCommand(model, id, 0.0, 0.0, 0.0, 0.0, torque_nm);
            if (!can.send(frame))
                break;
            if (readMotorFeedback(can, id, model, feedback, stamp))
            {
                sum += feedback.current_a;
                sum_sq += feedback.current_a * feedback.current_a;
                ++count;
            }
            tick += period;
            if (tick < Clock::now())
                tick = Clock::now() + period;
            std::this_thread::sleep_until(tick);
        }
        if (count == 0)
            return false;
        const double n = static_cast<double>(count);
        mean_a = sum / n;
        // 总体方差；单点噪声的 std 同时用于估计均值标准误。
        const double var = std::max(0.0, sum_sq / n - mean_a * mean_a);
        std_a = std::sqrt(var);
        return true;
    }

    PowerProbe probeTorque(taihu::CanInterface &can, unsigned id, const taihu::MitModel &model,
                           double torque_nm, double seconds, double hz)
    {
        PowerProbe result;
        result.expected = std::abs(torque_nm) / (model.gear_ratio * model.kt_nm_per_a);

        double base_mean = 0.0;
        double base_std = 0.0;
        double probe_mean = 0.0;
        double probe_std = 0.0;
        std::size_t base_count = 0;
        std::size_t probe_count = 0;
        if (!collectCurrentWindow(can, id, model, 0.0, seconds, hz,
                                  base_mean, base_std, base_count) ||
            !collectCurrentWindow(can, id, model, torque_nm, seconds, hz,
                                  probe_mean, probe_std, probe_count))
        {
            return result; // 一帧反馈都没收到 → alive 保持 false
        }

        result.base_mean = base_mean;
        result.probe_mean = probe_mean;
        result.delta = probe_mean - base_mean;
        // 两窗独立，均值差方差 = 各自方差之和，再除样本数。
        const double var_diff = base_std * base_std / static_cast<double>(base_count) +
                                probe_std * probe_std / static_cast<double>(probe_count);
        result.std_error = std::sqrt(std::max(0.0, var_diff));
        result.threshold = settings::probe_snr_threshold * result.std_error;
        result.snr = (result.std_error > 0.0) ? result.delta / result.std_error : 0.0;
        // 三重判据：均值差超过噪声门限、方向与探针力矩同号、且不低于预期值的 25%。
        // 25% 的下限挡住「噪声偶然同向」的情况，又不把驱动器的力矩标定误差当故障。
        result.alive = result.delta > result.threshold && result.delta > 0.0 &&
                       result.delta > 0.25 * result.expected;
        return result;
    }

    std::string nextLogPath()
    {
        return taihu::experiment::overwrite(
                   taihu::log_paths::mitMeasurementFile(settings::log_name))
            .string();
    }

    void usage()
    {
        std::cout
            << "Y 关节（直驱）关节端闭环 MIT 联调测试 —— Y2\n"
            << "默认参数在源文件顶部 settings 中修改，可用下列参数覆盖。\n"
            << "不加 --execute 时只检查轨迹，不访问 CAN。\n"
            << "--execute       实机：确认后输入 RUN 开始运动\n"
            << "--can <iface>   覆盖 CAN 接口名（默认 " << settings::can_interface << "）\n"
            << "--id <1-127>    覆盖电机 CAN ID（默认 " << settings::motor_id << "）\n"
            << "--skip-unlock   跳过 0x1C 电流=0 解抱闸，仅用 MIT 力矩帧（A/B 对照用）\n"
            << "\n反馈来源：电机 MIT 反馈帧（position_rad / speed_rad_s），"
            << "直驱 motor_output_per_joint=1.0，\n"
            << "关节角 = joint_to_motor_sign × 电机位置 = " << settings::joint_to_motor_sign
            << " × 电机位置。\n"
            << "\n通道自检：解抱闸前后各做一次。零力矩基线窗与探针窗各 "
            << settings::probe_window_s << " s，\n"
            << "探针力矩固定 " << settings::probe_motor_torque_nm
            << " Nm（不乘 safety_scale，低于直驱起动摩擦，不会带动关节），\n"
            << "判据为两窗电流均值差 > " << settings::probe_snr_threshold
            << " 倍均值标准误。\n"
            << "\n分级调参：改源文件顶部 kp_joint / kd_joint / max_tracking_error_deg 后重编译。\n";
    }
}

int main(int argc, char **argv)
{
    bool execute = false;
    bool skip_unlock = false;
    std::string can_interface = settings::can_interface;
    unsigned motor_id = settings::motor_id;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        auto next = [&]() -> std::string
        {
            if (++i >= argc)
                throw std::runtime_error("缺少参数值：" + arg);
            return argv[i];
        };
        if (arg == "--execute")
            execute = true;
        else if (arg == "--skip-unlock")
            skip_unlock = true;
        else if (arg == "--can")
            can_interface = next();
        else if (arg == "--id")
        {
            unsigned parsed = 0;
            try
            {
                parsed = static_cast<unsigned>(std::stoul(next()));
            }
            catch (const std::exception &)
            {
                std::cerr << "--id 需要 1~127 的整数\n";
                return 2;
            }
            if (parsed < 1 || parsed > 127)
            {
                std::cerr << "--id 超出 1~127：" << parsed << "\n";
                return 2;
            }
            motor_id = parsed;
        }
        else if (arg == "--help" || arg == "-h")
        {
            usage();
            return 0;
        }
        else
        {
            std::cerr << "未知参数：" << arg << "\n";
            usage();
            return 2;
        }
    }

    try
    {
        const auto model = taihu::mitModel(settings::motor_model);
        const double torque_per_amp = model.gear_ratio * model.kt_nm_per_a;
        const double joint_gear_ratio =
            model.gear_ratio * settings::motor_output_per_joint;
        const std::string trajectory_path =
            taihu::log_paths::mitTrajectoryFile(settings::trajectory_name);
        const auto rows = taihu::experiment::load(trajectory_path, torque_per_amp);
        double min_target = rows.front().pos;
        double max_target = rows.front().pos;
        for (const auto &row : rows)
        {
            min_target = std::min(min_target, row.pos);
            max_target = std::max(max_target, row.pos);
        }
        std::cout << "Y2关节轨迹：" << trajectory_path << "，时长 "
                  << rows.back().t << " s，目标范围 "
                  << min_target * 180.0 / kPi << "°~" << max_target * 180.0 / kPi
                  << "°，起点 " << rows.front().pos * 180.0 / kPi
                  << "°，终点 " << rows.back().pos * 180.0 / kPi << "°\n";
        std::cout << "Y2关节电机：" << model.name << "（" << model.key << "）"
                  << "，电机减速比 " << model.gear_ratio
                  << "，关节端总减速比 " << joint_gear_ratio
                  << "（直驱，motor_output_per_joint=" << settings::motor_output_per_joint
                  << "）；力矩常数 " << torque_per_amp << " Nm/A"
                  << "，力矩额定 ±" << model.torque_max_nm
                  << " Nm，电流额定 ±" << model.current_max_a << " A\n";
        std::cout << "反馈来源：电机 MIT 反馈帧（无外挂编码器）；关节角 = "
                  << settings::joint_to_motor_sign << " × 电机位置\n";
        std::cout << "CAN=" << can_interface << " ID=" << motor_id << "\n";
        std::cout << "安全配置：系数=" << settings::safety_scale
                  << "，发送力矩上限=±" << settings::max_command_motor_torque_nm
                  << " Nm，反馈电流上限=±" << settings::max_feedback_current_a
                  << " A，反馈力矩上限=±" << settings::max_feedback_motor_torque_nm
                  << " Nm，反馈速度上限=±" << settings::max_feedback_motor_speed_rad_s
                  << " rad/s，关节位置许可区间=["
                  << settings::joint_position_min_deg << "°, "
                  << settings::joint_position_max_deg << "°]\n";
        std::cout << "外环参数：kp=" << settings::kp_joint << " Nm/rad，kd=" << settings::kd_joint
                  << " Nm·s/rad，前馈偏置=" << settings::feedforward_joint_nm
                  << " Nm，有效刚度=" << settings::kp_joint * settings::safety_scale
                  << "，跟踪误差中止门禁=±" << settings::max_tracking_error_deg << "°\n";
        std::cout << "前馈模型：tau = G(q) + Fc*latch(v) + b*v\n";
        std::cout << "          G(q) = " << settings::ff_A << "*cos(q) "
                  << (settings::ff_B < 0.0 ? "- " : "+ ") << std::abs(settings::ff_B)
                  << "*sin(q) " << (settings::ff_C < 0.0 ? "- " : "+ ")
                  << std::abs(settings::ff_C) << "\n";
        std::cout << "          Fc=" << settings::ff_Fc << " Nm，b=" << settings::ff_b
                  << " Nm·s/rad，速度死区=±" << settings::ff_velocity_deadband
                  << " rad/s（死区内 Fc 锁存到达方向，仅当 |误差|>"
                  << settings::ff_latch_realign_deg << "° 时按误差符号重新对齐）\n";
        if (settings::ff_A == 0.0 && settings::ff_B == 0.0 && settings::ff_C == 0.0 &&
            settings::ff_Fc == 0.0 && settings::ff_b == 0.0)
        {
            std::cout << "          >>> 前馈全为 0：本轨迹即 0 前馈对照组（A 组）<<<\n";
        }
        std::cout << "          起点 tau=" << jointFeedforwardTorque(
                                                 rows.front().pos, rows.front().vel)
                  << " Nm，终点 tau=" << jointFeedforwardTorque(
                                                 rows.back().pos, rows.back().vel)
                  << " Nm\n";
        // 力矩钳位与启动对齐容差的换算是调参时最容易踩的坑，必须显式打印。
        const double clamp_error_deg =
            settings::max_command_motor_torque_nm / settings::kp_joint * 180.0 / kPi;
        std::cout << "钳位换算：kp=" << settings::kp_joint << " 下 ±"
                  << settings::max_command_motor_torque_nm << " Nm 对应跟踪误差 ±"
                  << clamp_error_deg << "°，比跟踪误差门禁 ±"
                  << settings::max_tracking_error_deg << "° "
                  << (clamp_error_deg < settings::max_tracking_error_deg
                          ? "更早触发（力矩钳位是实际约束）"
                          : "更晚触发（位置门禁是实际约束）")
                  << "\n";
        std::cout << "          启动对齐容差 ±" << settings::startup_align_tolerance_deg
                  << "°，但第一拍真正可用的容差只有 ±" << clamp_error_deg
                  << "°（超过就会撞力矩钳位而停机）\n";
        std::cout << "通道自检：探针=" << settings::probe_motor_torque_nm << " Nm（不乘系数）"
                  << "，预期电流 " << settings::probe_motor_torque_nm / torque_per_amp
                  << " A，窗口=" << settings::probe_window_s << " s，判据="
                  << settings::probe_snr_threshold << "σ\n";

        if (!execute)
        {
            std::cout << "dry-run：未打开 CAN、未清错、未解抱闸、未运动\n";
            return 0;
        }

        taihu::SocketCanInterface can;
        if (!can.open(can_interface.c_str(), 1000000))
            throw std::runtime_error("打开 CAN 失败：" + can_interface);
        if (!setMitMode(can, motor_id))
            throw std::runtime_error("写入 0x71=0（PT/MIT）后读回不一致，拒绝运动");

        std::cout << "即将解抱闸运动：CAN=" << can_interface
                  << " ID=" << motor_id
                  << "，输入 RUN 开始；其他输入取消：" << std::flush;
        std::string confirm;
        std::getline(std::cin, confirm);
        if (confirm != "RUN")
        {
            std::cout << "已取消，未解抱闸运动。\n";
            return 2;
        }

        const std::string log_path = nextLogPath();
        std::ofstream log(log_path);
        if (!log)
            throw std::runtime_error("无法创建测试日志");
        // 14 列。encoder_joint_* 这两个列名是刻意沿用的：Y 关节没有外挂编码器，
        // 它们的值来自电机 MIT 反馈换算到关节端，但保持同样的列名可以让
        // tools/compute_feedforward.py（REQUIRED 五列）和 joint_ff_ui.py
        // 无需任何改动就能直接读 Y 关节日志。
        log << "time_s,target_joint_pos_rad,target_joint_vel_rad_s,encoder_joint_pos_rad,"
               "encoder_joint_vel_rad_s,raw_joint_torque_cmd_nm,safe_joint_torque_cmd_nm,"
               "raw_motor_torque_cmd_nm,safe_motor_torque_cmd_nm,"
               "motor_pos_rad,motor_vel_rad_s,motor_current_a,motor_torque_nm,"
               "feedforward_joint_cmd_nm\n";
        log << std::fixed << std::setprecision(9);

        std::signal(SIGINT, onSignal);
        std::signal(SIGTERM, onSignal);

        // 只用于发送 0 电流解抱闸；正式控制帧仍由 MIT 协议打包函数发送。
        taihu::MotorController motor(can, motor_id, motor_id);

        // 使能（解抱闸）必须可验证，不能「发出去就算成功」。项目文档记载：
        // 上电默认去使能、抱闸锁死，此时命令照常写入、反馈照常回读，但电机不动。
        // 若这一帧丢失或被驱动器忽略，后续会全程对着锁死的抱闸发满 2.64 Nm，
        // 而电流恒为 0，表现为「轨迹跑完了但关节一动不动」。
        //
        // ===== 诊断信息（母线电压）=====
        // 必须先于错误位判断：欠压会置 bit2，若先看错误位就会带着「故障」结论
        // 退出，而真正的原因（电压多少、阈值多少）反而没打印出来，无法诊断。
        int32_t bus_voltage_v = 0;
        int32_t low_threshold_v = 0;
        const bool has_voltage = motor.readBusVoltage(bus_voltage_v);
        const bool has_threshold = motor.readLowVoltageThreshold(low_threshold_v);
        if (has_voltage)
        {
            std::cout << "母线电压：0x14 = " << bus_voltage_v << " V";
            if (has_threshold)
            {
                std::cout << "（低压阈值 0x8C = " << low_threshold_v << " V）";
                if (bus_voltage_v < low_threshold_v)
                {
                    std::cout << " → 低于低压阈值，驱动器会闭锁输出级";
                }
                else
                {
                    std::cout << " → 高于阈值，余量 " << (bus_voltage_v - low_threshold_v)
                              << " V";
                }
            }
            std::cout << "\n";
            if (!has_threshold)
            {
                std::cout << "低压阈值：0x8C 读取失败，无法判断是否活动欠压；"
                             "继续按错误位判断\n";
            }
        }
        else
        {
            std::cout << "母线电压：0x14 读取失败（驱动器可能未供电）\n";
        }
        if (has_voltage && has_threshold && bus_voltage_v < low_threshold_v)
        {
            // 电压真的低于阈值时清错毫无意义：驱动器会在十几毫秒内重新置位。
            throw std::runtime_error("母线电压低于低压阈值，属活动欠压，清错无意义；"
                                     "请先修正供电再重试");
        }

        uint32_t error_bits = 0;
        if (!motor.readErrorState(error_bits))
            throw std::runtime_error("读取电机错误状态(0x0A)失败，无法确认是否允许使能");
        if (error_bits != 0)
        {
            // 0x0A 的位是锁存的：原因消失后位仍为 1，必须 0x0B 才清得掉。
            // 但存在持续性故障时会被立刻重新置位，所以清错后必须等一段再重读，
            // 只凭「清错帧发出去了」就认为正常是不可靠的（见 docs 状态码说明 L0 章节）。
            std::cout << "电机报告故障：error_bits=0x" << std::hex << std::uppercase
                      << error_bits << std::nouppercase << std::dec << "（"
                      << decodeErrorBits(error_bits) << "）\n";
            std::cout << "错误位是锁存的，原因消失后仍会保持为 1。清除后若仍置位说明是活动故障。\n";
            std::cout << "请清错后重试？输入 CLEAR 发送 0x0B 清除（其他输入取消）：";
            std::cout.flush();
            std::string answer;
            if (!std::getline(std::cin, answer))
                answer.clear();
            if (answer != "CLEAR")
                throw std::runtime_error("已取消：错误位未清除，拒绝使能");
            if (!motor.clearError())
                throw std::runtime_error("发送清除错误命令(0x0B)失败");
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            uint32_t after = 0;
            if (!motor.readErrorState(after))
                throw std::runtime_error("清错后读取错误状态(0x0A)失败，无法确认结果");
            if (after != 0)
            {
                char buf[192];
                std::snprintf(buf, sizeof(buf),
                              "清错后 error_bits 仍为 0x%08X（%s），属活动故障；"
                              "请先排除供电/温度/编码器问题，不要强行使能",
                              after, decodeErrorBits(after).c_str());
                throw std::runtime_error(buf);
            }
            std::cout << "清错成功：error_bits 已归零（0x0B → 100 ms → 0x0A 复查通过）\n";
        }
        double native_pos = 0.0;
        if (!motor.readPosition(native_pos) || !std::isfinite(native_pos) ||
            std::abs(native_pos) > 12.45)
        {
            throw std::runtime_error("读取电机原生位置(0x08)失败或超出 MIT 范围，拒绝使能");
        }
        std::cout << "电机诊断：error_bits=0x0 正常，原生位置 " << std::fixed
                  << std::setprecision(5) << native_pos << " rad（关节角约 "
                  << settings::joint_to_motor_sign * native_pos * 180.0 / kPi << "°）\n";

        // ===== 通道自检（解抱闸前）=====
        // 抱闸此时应锁死，但只要驱动器输出级在工作，给力矩仍会流出电流。
        // 故「有电流」只证明输出级在出力，不证明抱闸已松；
        // 反之「无电流」才是输出级真的没工作的铁证。
        constexpr double probe_torque_nm = settings::probe_motor_torque_nm;
        constexpr double probe_seconds = settings::probe_window_s;
        const auto probe_before = probeTorque(can, motor_id, model,
                                              probe_torque_nm, probe_seconds, settings::control_hz);
        std::cout << "通道自检-解抱闸前：" << std::fixed << std::setprecision(4)
                  << probe_torque_nm << " Nm（不乘 safety_scale）→ 基线 "
                  << probe_before.base_mean << " A，探针 " << probe_before.probe_mean
                  << " A，Δ=" << probe_before.delta << " A，门限 "
                  << probe_before.threshold << " A（" << probe_before.snr << "σ）→ "
                  << (probe_before.alive ? "输出级在工作" : "无电流") << "\n";

        if (!skip_unlock)
        {
            if (!motor.setTargetCurrent(0))
                throw std::runtime_error("解抱闸发送失败");
            // 给驱动器留出切换状态的时间。
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            if (!setMitMode(can, motor_id))
            {
                sendStop(can, motor_id);
                throw std::runtime_error("解抱闸后写入 0x71=0（PT/MIT）复核失败");
            }
            // 0x71 选择 PT/MIT 帧格式；它不是使能状态反馈。
            std::cout << "已发送 0x1C 电流=0 解抱闸；已写入并确认 0x71=0（PT/MIT）\n";
        }
        else
        {
            std::cout << "--skip-unlock：跳过 0x1C 电流=0，只用 MIT 力矩帧\n";
        }

        // ===== 通道自检（解抱闸后）=====
        // 这是判断「能否出力」的唯一可靠依据。true 才允许进入轨迹跟踪。
        const auto probe_after = probeTorque(can, motor_id, model,
                                             probe_torque_nm, probe_seconds, settings::control_hz);
        std::cout << "通道自检-解抱闸后：" << std::fixed << std::setprecision(4)
                  << probe_torque_nm << " Nm（不乘 safety_scale）→ 基线 "
                  << probe_after.base_mean << " A，探针 " << probe_after.probe_mean
                  << " A，Δ=" << probe_after.delta << " A，门限 "
                  << probe_after.threshold << " A（" << probe_after.snr << "σ）→ "
                  << (probe_after.alive ? "输出级在工作" : "无电流") << "\n";

        if (!probe_after.alive)
        {
            sendStop(can, motor_id);
            std::ostringstream msg;
            msg << "驱动器不出力：MIT 力矩帧 " << probe_torque_nm << " Nm 未产生可分辨的电流增量"
                << "（基线 " << probe_after.base_mean << " A → 探针 " << probe_after.probe_mean
                << " A，Δ=" << probe_after.delta << " A，门限 " << probe_after.threshold
                << " A，预期约 " << probe_after.expected << " A）。";
            if (probe_before.alive)
            {
                msg << "解抱闸前同一力矩有电流、解抱闸后没有，说明 0x1C 电流=0 把驱动器"
                       "切出了力矩可控状态，请用 --skip-unlock 重试。";
            }
            else
            {
                msg << "解抱闸前后都无电流。母线电压 0x14 = "
                    << (bus_voltage_v > 0 ? std::to_string(bus_voltage_v) + " V"
                                          : std::string("读取失败"))
                    << "；若电压为 0 或低于低压阈值，属供电/欠压闭锁；"
                       "若电压正常，请查急停回路、抱闸是否卡死、驱动器参数是否被改。";
            }
            throw std::runtime_error(msg.str());
        }
        std::cout << "通道自检通过：驱动器响应 MIT 力矩帧，进入轨迹跟踪\n";

        // ===== 等电机反馈首个有效帧 =====
        // 前面 probeTorque 已经建立过反馈流，这里再兜一次：
        // 若控制环第一拍拿到的是默认构造的 MitFeedback（position=0、speed=0），
        // 会立刻算出一个错误的跟踪误差并可能触发保护。
        taihu::MitFeedback motor_feedback{};
        auto motor_feedback_stamp = Clock::now() - std::chrono::seconds(10);
        {
            const auto deadline = Clock::now() +
                                  std::chrono::duration_cast<Clock::duration>(
                                      std::chrono::duration<double>(settings::startup_timeout_s));
            while (!stop_requested)
            {
                if (readMotorFeedback(can, motor_id, model, motor_feedback, motor_feedback_stamp))
                    break;
                if (Clock::now() >= deadline)
                    break;
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }
        {
            const double age =
                std::chrono::duration<double>(Clock::now() - motor_feedback_stamp).count();
            if (age > settings::startup_timeout_s)
            {
                sendStop(can, motor_id);
                throw std::runtime_error("等待电机反馈首个有效帧超时，已重新抱闸");
            }
        }

        // ===== 启动对齐校验（必须在进入控制环之前）=====
        // 控制环第一拍的目标就是轨迹首点，且 max_tracking_error_deg 从第一拍
        // 立即生效。若此刻实际关节角与轨迹首点相差过大，解抱闸后的第一拍
        // 就会被判成跟踪超差（或直接撞力矩钳位）而保护停机，
        // 表现为「一启动就抱闸」。这里提前核对并给出可读的原因。
        {
            const double startup_angle = settings::joint_to_motor_sign *
                                         motor_feedback.position_rad;
            const double start_angle = rows.front().pos;
            const double align_error_deg =
                std::abs(startup_angle - start_angle) * 180.0 / kPi;
            std::cout << "启动对齐：当前关节角 " << startup_angle * 180.0 / kPi
                      << "°（电机位置 " << motor_feedback.position_rad * 180.0 / kPi
                      << "° × " << settings::joint_to_motor_sign << "），轨迹首点 "
                      << start_angle * 180.0 / kPi << "°，偏差 " << align_error_deg
                      << "°（硬容差 " << settings::startup_align_tolerance_deg
                      << "°）\n";
            if (align_error_deg > settings::startup_align_tolerance_deg)
            {
                sendStop(can, motor_id);
                throw std::runtime_error(
                    "启动对齐校验失败：当前关节角与轨迹首点偏差 " +
                    std::to_string(align_error_deg) + "° 超过容差 " +
                    std::to_string(settings::startup_align_tolerance_deg) +
                    "°。请先把关节摆到轨迹首点（或让电机处于该位置）后再运行，已重新抱闸。");
            }
        }

        const auto control_period = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(1.0 / settings::control_hz));
        auto tick = Clock::now();
        auto begin = tick;
        // 速度低通的状态：首帧直接置为原始值，避免从 0 起步造成 kd 突跳。
        bool velocity_filter_primed = false;
        double filtered_joint_velocity = 0.0;
        auto previous_loop_stamp = Clock::now();
        double next_print = 0.0;
        bool failed = false;
        // 用关节端实际位置范围与峰值跟踪误差，客观判断是否真的跟上了轨迹。
        double joint_min = 0.0;
        double joint_max = 0.0;
        double tracking_err_max = 0.0;
        double peak_joint_torque = 0.0;
        bool joint_range_initialized = false;
        long long unpowered_frames = 0;
        double peak_motor_current = 0.0;

        while (!stop_requested)
        {
            const auto loop_stamp = Clock::now();
            const double loop_dt =
                std::chrono::duration<double>(loop_stamp - previous_loop_stamp).count();
            previous_loop_stamp = loop_stamp;

            const double elapsed =
                std::chrono::duration<double>(loop_stamp - begin).count();
            const double t = std::min(elapsed, rows.back().t);
            const auto target = taihu::experiment::sample(rows, t);

            // 本拍的位置/速度反馈：Y 关节直接来自电机 MIT 反馈帧。
            readMotorFeedback(can, motor_id, model, motor_feedback, motor_feedback_stamp);
            const double motor_age =
                std::chrono::duration<double>(Clock::now() - motor_feedback_stamp).count();

            // 电机端 -> 关节端：位置按 joint_to_motor_sign 换算（直驱，比值 1）。
            const double joint_pos = settings::joint_to_motor_sign *
                                     motor_feedback.position_rad;
            const double raw_joint_vel = settings::joint_to_motor_sign *
                                         motor_feedback.speed_rad_s;
            if (!velocity_filter_primed)
            {
                filtered_joint_velocity = raw_joint_vel;
                velocity_filter_primed = true;
            }
            else
            {
                const double alpha = lowPassAlpha(loop_dt,
                                                  settings::velocity_filter_cutoff_hz);
                filtered_joint_velocity += alpha * (raw_joint_vel - filtered_joint_velocity);
            }

            const double tracking_error = target.pos - joint_pos;
            const bool feedback_timeout =
                motor_age > settings::motor_feedback_timeout_s;
            const bool tracking_error_limit =
                std::abs(tracking_error) > settings::max_tracking_error_deg * kPi / 180.0;
            const bool joint_position_limit =
                joint_pos < settings::joint_position_min_deg * kPi / 180.0 ||
                joint_pos > settings::joint_position_max_deg * kPi / 180.0;
            if (feedback_timeout || tracking_error_limit || joint_position_limit)
            {
                sendStop(can, motor_id);
                std::cerr << "反馈/轨迹保护触发，立即抱闸并停止发送\n";
                if (feedback_timeout)
                {
                    std::cerr << "  原因：电机反馈样点过旧，年龄 " << motor_age * 1000.0
                              << " ms 超过阈值 "
                              << settings::motor_feedback_timeout_s * 1000.0 << " ms\n";
                }
                else if (tracking_error_limit)
                {
                    std::cerr << "  原因：轨迹跟踪误差 " << tracking_error * 180.0 / kPi
                              << "° 超过保护阈值 " << settings::max_tracking_error_deg
                              << "°（期望 " << target.pos * 180.0 / kPi
                              << "°，实际 " << joint_pos * 180.0 / kPi << "°）\n";
                }
                else
                {
                    std::cerr << "  原因：关节位置 " << joint_pos * 180.0 / kPi
                              << "° 超出许可区间 ["
                              << settings::joint_position_min_deg << "°, "
                              << settings::joint_position_max_deg << "°]\n";
                }
                failed = true;
                break;
            }

            // 外环使用关节端单位；MIT 帧使用 Kp=Kd=0，把外环 PD 结果作为力矩发送。
            // 前馈逐拍按轨迹的 pos/vel 实时计算（见 jointFeedforwardTorque），
            // 而不是加一个固定常数；feedforward_joint_nm 只作为额外的经验偏置。
            // error_rad 传给前馈是为了让库仑项的到向锁存在符号失配时能自我纠正。
            const double feedforward_joint =
                jointFeedforwardTorque(target.pos, target.vel, tracking_error) +
                settings::feedforward_joint_nm;
            const double raw_joint_torque =
                settings::kp_joint * tracking_error +
                settings::kd_joint * (target.vel - filtered_joint_velocity) +
                feedforward_joint;
            // 关节端 -> 电机端：直驱比值 1，只剩方向符号（虚功原理决定）。
            const double raw_motor_torque =
                settings::joint_to_motor_sign * raw_joint_torque /
                settings::motor_output_per_joint;
            if (!std::isfinite(raw_motor_torque))
            {
                std::cerr << "外环力矩非有限值，停止发送\n";
                failed = true;
                break;
            }
            const double safe_motor_torque = raw_motor_torque * settings::safety_scale;
            const double safe_joint_torque =
                settings::joint_to_motor_sign * safe_motor_torque *
                settings::motor_output_per_joint;
            if (std::abs(safe_motor_torque) > settings::max_command_motor_torque_nm)
            {
                sendStop(can, motor_id);
                std::cerr << "安全力矩阈值触发，立即抱闸：raw_motor_torque="
                          << raw_motor_torque << " Nm，safe_motor_torque="
                          << safe_motor_torque << " Nm，阈值 ±"
                          << settings::max_command_motor_torque_nm << " Nm\n";
                failed = true;
                break;
            }
            const double motor_torque = safe_motor_torque;
            const auto frame = taihu::packMitCommand(model, motor_id,
                                                     0.0, 0.0, 0.0, 0.0, motor_torque);
            if (!can.send(frame))
            {
                failed = true;
                break;
            }
            if (std::abs(motor_feedback.current_a) > settings::max_feedback_current_a ||
                std::abs(motor_feedback.torque_nm) > settings::max_feedback_motor_torque_nm ||
                std::abs(motor_feedback.speed_rad_s) > settings::max_feedback_motor_speed_rad_s)
            {
                sendStop(can, motor_id);
                std::cerr << "电机反馈安全阈值触发，立即抱闸：current="
                          << motor_feedback.current_a << " A torque="
                          << motor_feedback.torque_nm << " Nm speed="
                          << motor_feedback.speed_rad_s << " rad/s\n";
                failed = true;
                break;
            }

            const double now =
                std::chrono::duration<double>(Clock::now() - begin).count();
            // encoder_joint_* 两列填的是「电机反馈换算到关节端」的值（见表头注释）。
            log << now << ',' << target.pos << ',' << target.vel << ','
                << joint_pos << ',' << filtered_joint_velocity << ','
                << raw_joint_torque << ',' << safe_joint_torque << ','
                << raw_motor_torque << ',' << motor_torque << ','
                << motor_feedback.position_rad << ',' << motor_feedback.speed_rad_s << ','
                << motor_feedback.current_a << ',' << motor_feedback.torque_nm << ','
                << feedforward_joint << '\n';
            // 统计跟随质量：判断「关节有没有真的动」不能只看单帧打印。
            if (!joint_range_initialized)
            {
                joint_range_initialized = true;
                joint_min = joint_pos;
                joint_max = joint_pos;
            }
            joint_min = std::min(joint_min, joint_pos);
            joint_max = std::max(joint_max, joint_pos);
            tracking_err_max = std::max(tracking_err_max, std::abs(tracking_error));
            peak_joint_torque = std::max(peak_joint_torque, std::abs(raw_joint_torque));
            peak_motor_current =
                std::max(peak_motor_current, std::abs(motor_feedback.current_a));

            // 未使能检测：这是「命令满力矩、电流恒为零」的判别式。
            // 驱动器去使能时命令照常写入、反馈照常回读，但 FOC 不输出电流，
            // 因此电流与力矩反馈长期贴在 0 附近。持续 0.5 s 就足以排除起动瞬态。
            // 阈值按 3040 的力矩量程（±3.3 Nm）缩放：P 关节用 0.5/2.0 Nm，
            // 这里按 4 倍量程差缩到 0.12/0.5 Nm，否则 3040 上永远不会触发。
            if (std::abs(motor_torque) > 0.12 && std::abs(motor_feedback.current_a) < 0.02)
            {
                ++unpowered_frames;
            }
            else if (std::abs(motor_torque) > 0.5)
            {
                unpowered_frames = 0;
            }
            if (unpowered_frames > static_cast<long long>(settings::control_hz * 0.5))
            {
                std::cerr << "\n电机疑似未使能：已连续 " << unpowered_frames << " 帧命令 "
                          << motor_torque << " Nm 力矩，但反馈电流仅 "
                          << motor_feedback.current_a << " A。\n"
                          << "  抱闸可能仍处于锁死状态。请确认：驱动器供电、使能(0x1C)是否生效、"
                          << "是否有故障锁存。\n";
                failed = true;
                break;
            }
            if (now >= next_print || t >= rows.back().t)
            {
                std::cout << "\r[Y2关节] t=" << std::setw(5) << std::fixed << std::setprecision(2)
                          << t << " / " << rows.back().t
                          << "  q_d=" << std::setw(7) << target.pos * 180.0 / kPi
                          << "°  q=" << std::setw(7) << joint_pos * 180.0 / kPi
                          << "°  dq=" << std::setw(7) << filtered_joint_velocity
                          << "  tau_raw=" << std::setw(7) << raw_joint_torque
                          << " Nm  tau_safe=" << std::setw(7) << safe_joint_torque
                          << " Nm" << std::flush;
                next_print += 1.0 / settings::print_hz;
            }
            if (elapsed >= rows.back().t)
                break;
            tick += control_period;
            if (tick < Clock::now())
                tick = Clock::now() + control_period;
            std::this_thread::sleep_until(tick);
        }

        sendStop(can, motor_id);
        std::cout << "\n测试结束，日志已保存：" << log_path << "；"
                  << (failed ? "检测到故障" : "轨迹完成")
                  << "；安全系数 " << settings::safety_scale
                  << "；发送力矩上限 ±" << settings::max_command_motor_torque_nm
                  << " Nm\n";
        std::cout << std::fixed << std::setprecision(3);
        if (joint_range_initialized)
        {
            const double span = joint_max - joint_min;
            std::cout << "关节端位移范围：" << joint_min * 180.0 / kPi << "° ~ "
                      << joint_max * 180.0 / kPi << "°，跨度 " << span * 180.0 / kPi
                      << "°；峰值跟踪误差 " << tracking_err_max * 180.0 / kPi
                      << "°；关节端峰值力矩 " << peak_joint_torque << " Nm\n";
            // 直驱 MIT 反馈的位置分辨率是 25 rad / 65535 ≈ 3.8e-4 rad ≈ 0.022°，
            // 叠加机械柔度后跨度低于 0.5° 即可判定「一点没动」。
            if (span * 180.0 / kPi < 0.5)
            {
                // 必须区分「没出力」和「出了力但推不动」，两者处置完全不同。
                if (unpowered_frames > 0 || peak_motor_current < 0.02)
                {
                    std::cout << "判定：关节未移动，且全程几乎无电流（峰值 "
                              << peak_motor_current << " A）。这不是增益问题，"
                                                       "而是电机未使能/抱闸未松开。\n";
                }
                else
                {
                    std::cout << "判定：关节未移动，但电流峰值达 " << peak_motor_current
                              << " A（已出力）。增益不是主因，请检查机械卡死与抱闸。\n";
                }
            }
        }
        return failed ? 1 : 0;
    }
    catch (const std::exception &e)
    {
        std::cerr << e.what() << '\n';
        return 1;
    }
}