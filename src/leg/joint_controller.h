#ifndef LEGS_SINGLE_JOINT_CONTROLLER_H
#define LEGS_SINGLE_JOINT_CONTROLLER_H

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "taihu/mpt_encoder.h"
#include "taihu/mit_protocol.h"
#include "can_bus.h"
#include "joint_params.h"
#include "shared_rs485_port.h"

namespace legs_single {

using Clock = std::chrono::steady_clock;

/// 一个关节在某一拍要跟的目标（关节端单位）。
struct JointTarget {
    double position_rad = 0.0;
    double velocity_rad_s = 0.0;
};

/// 一个关节在某一拍的实际状态（关节端 + 电机端，全部只读快照）。
struct JointFeedback {
    bool valid = false;                ///< 位置反馈是否可用
    double position_rad = 0.0;         ///< 关节端位置（P 用外挂编码器，Y 用电机反馈换算）
    double velocity_rad_s = 0.0;       ///< 关节端速度（已滤波）
    double motor_position_rad = 0.0;   ///< 电机端位置（原始反馈，未换算）
    double motor_velocity_rad_s = 0.0; ///< 电机端速度（原始反馈）
    double motor_current_a = 0.0;
    double motor_torque_nm = 0.0;
    uint8_t encoder_status = 0;        ///< 仅 P 关节有意义
    double encoder_age_s = 0.0;        ///< 编码器样点年龄；Y 关节为 0
    double motor_age_s = 0.0;          ///< 电机反馈帧年龄
};

/// 一个关节在某一拍的中间量，用于日志与诊断。
struct JointTelemetry {
    double feedforward_joint_nm = 0.0;
    double raw_joint_torque_nm = 0.0;
    double safe_joint_torque_nm = 0.0;
    double raw_motor_torque_nm = 0.0;
    double safe_motor_torque_nm = 0.0;
    double tracking_error_rad = 0.0;
};

/// 关节级状态机。只有在 Running 状态才会真正下发力矩帧。
enum class JointState {
    Closed,      ///< 尚未准备
    Preparing,   ///< 正在自检/解抱闸/回 0 位
    SelfChecked, ///< 自检通过，但驱动尚未出力，等待人工确认（可能已解抱闸）
    Ready,       ///< 已解抱闸、已回 0、通道复核通过，等待主程序统一放行
    Running,     ///< 闭环运行中
    Faulted,     ///< 触发保护或异常，已发停止帧
};

const char* jointStateName(JointState state);

/**
 * @file joint_controller.h
 * @brief 单个关节的完整闭环封装：自检 → 解抱闸 → 对齐 → 200Hz 闭环 → 停机。
 *
 * 与原始 4 个 demo 的对应关系（保证控制效果逐位一致）：
 *   - P 关节对应 `tests/p_joint_mit_test_P1/P2.cpp`：位置/速度来自外挂 MPT 编码器线程；
 *   - Y 关节对应 `tests/y_joint_mit_test_Y1/Y2.cpp`：位置/速度来自电机 MIT 反馈帧。
 *
 * 三处刻意的改进（不改变数值结果）：
 *   1. `jointFeedforwardTorque` 里的 `static double latch_sign` 改成成员变量，
 *      否则 4 条腿共用同一份静态状态，库仑前馈会互相污染；
 *   2. 反馈读取改走 `CanBus` 的统一接收线程，不再自己 `can.receive()`；
 *   3. 所有 `drain()` 调用去掉（共用总线时会把邻居帧一起丢掉）。
 *
 * 本类不做任何「自己的定时循环」。闭环节拍由主程序统一驱动：
 * 主程序每 5 ms 遍历 16 个关节各调一次 `step()`，因此 16 个关节天然同拍。
 */
class JointController {
public:
    /// @param params 该关节的全部可调参数（来自 JSON 参数文档）
    /// @param bus    已经 attach 过本关节、且已 start() 的 CAN 总线
    JointController(const JointParams& params, CanBus& bus);
    ~JointController();

    JointController(const JointController&) = delete;
    JointController& operator=(const JointController&) = delete;

    const JointParams& params() const { return params_; }
    const std::string& name() const { return params_.name; }
    bool isPJoint() const { return params_.joint_type == "P"; }
    JointState state() const { return state_; }
    const std::string& faultReason() const { return fault_reason_; }

    /**
     * @brief 第一段：自检。不动抱闸、不让驱动器出力。
     *
     * 顺序与 P1/P2 demo 的前半段一致，但开头多了一步清错：
     *   ⓪ 0x0B 清错 + 0x0A 复核（最多 3 轮，每轮间隔 100 ms）
     *   ① 0x71=0 写入并读回复核（PT/MIT 模式）
     *   ② P 关节——打开编码器串口、可选标零、启动编码器采集线程
     *   ③ 等首个有效反馈帧（最多 startup_timeout_s，避免用默认 0 位算错跟踪误差）
     *   ④ 通道自检（解抱闸前）—— 此时驱动器应处于去使能，用来做基线
     *
     * ★ ⓪ 必须排在 ① 之前：0x0A 是锁存的，驱动器会把上电自检期间遇到的欠压/过压
     *   一直记着并闭锁输出级。此时 0x71 照常写得进去、0x0A 也照常读得回来，
     *   但驱动器就是不出力 —— 现场表现成「命令 −3.57 Nm、电流 −0.002 A、零位移」。
     *   清不掉就是硬失败：带锁存故障去走轨迹只会白跑一遍。
     *
     * 成功后进入 SelfChecked。此处刻意不解抱闸：解抱闸就是让电机真的能出力，
     * 必须等人工确认。与 demo 的「先 SKIP/ZERO，再 RUN」两道门一致。
     *
     * @param start_position_rad 轨迹起点，用于后续对齐校验
     * @param zero_encoder       P 关节是否重新标零（写编码器 Flash）
     * @param enable_probe       是否做通道自检探针（每次占用 probe_window_s）
     * @param out_error          失败原因
     */
    bool selfCheck(double start_position_rad, bool zero_encoder, bool enable_probe,
                   std::string* out_error);

    /**
     * @brief 第二段：解抱闸。0x1C 电流=0（重发 3 次 + 每次后复核 0x71 仍是 0）。
     *
     * 解抱闸之后电机就能被推动（抱闸不再锁住轴），因此这一步必须在人工确认之后调。
     * 本步刻意不下发任何力矩帧：位置由 0x1C=0 的零电流保持，不会主动运动。
     * 成功后状态仍是 SelfChecked，额外置 brake_released()==true。
     *
     * @param skip_unlock 跳过 0x1C（A/B 对照实验用：若跳过就出力，说明 0x1C 是元凶），
     *                    此时只复核 0x71=0。
     */
    bool releaseBrake(std::string* out_error, bool skip_unlock = false);

    /// 抱闸是否已松开（releaseBrake() 成功过）。
    bool brakeReleased() const { return brake_released_; }

    /**
     * @brief 第三段：规划「回 0 位」轨迹。不运动，只做前置校验与规划。
     *
     * 前置校验（任一不满足即拒绝，绝不带病运动）：
     *   - 状态必须是 SelfChecked 且已解抱闸；
     *   - 当前关节角必须在 [joint_position_min_deg, joint_position_max_deg] 内
     *     （允许 homing_position_margin_deg 的贴边余量，因为关节常常正好停在
     *     机械限位上，例如 P2 停在下限 −170°）；
     *   - 0 位本身必须在允许区间内。
     *
     * 轨迹用五次多项式 s(u)=10u³−15u⁴+6u⁵ 从当前角插值到 0，
     * q(t) = q0·(1−s(u))，因此整段轨迹严格落在 q0 与 0 之间 ——
     * 这就是「绝不会绕整周、绝不会走反方向」的数学保证，
     * 而不是靠额外的方向判断。
     */
    bool planHoming(std::string* out_error);

    /**
     * @brief 注入一条共享 RS485 总线（多颗编码器挂同一物理串口时必用）。
     *
     * 必须在 `selfCheck()` 之前调用。注入后本关节不再自己打开串口，而是借用
     * 共享层的 fd，并用共享层的锁把「请求 + 应答」包成原子对；未注入则维持
     * 原来「每个 P 关节各开一个串口」的行为（向后兼容）。
     *
     * 共享层必须比本关节活得久：`shutdown()` 在共享模式下不会关闭串口。
     */
    void setSharedRs485Port(SharedRs485Port* shared) { shared_port_ = shared; }

    /// 二元重力前馈：告诉本关节「耦合关节」当前的角度（rad）。
    /// 由 LegController::step 每拍在调用 step() 之前设置一次。
    /// 未配置 ff_couple_slot 的关节忽略此值（ff_couple_nm=0 时该项恒为 0）。
    void setCouplingPosition(double rad) { coupling_pos_rad_ = rad; }
    /// 二元前馈耦合的关节槽位（1..4；0 = 不耦合）
    int couplingSlot() const { return params_.ff_couple_slot; }

    /// 本次回 0 规划的总时长（秒）。未规划时为 0。
    double homingDuration() const { return homing_duration_s_; }
    bool homingPlanned() const { return homing_planned_; }
    /// 是否已经走完回 0 轨迹并停在 0 位。
    bool homed() const { return homed_; }

    /**
     * @brief 回 0 过程中的一拍。由 LegController 统一驱动，保证 4 个关节同拍。
     *
     * 与 step() 的唯一差别：跟踪误差门限换成 homing_tracking_error_deg、
     * 位置区间放宽 homing_position_margin_deg。其余保护（反馈超时、编码器错误、
     * 力矩钳位、电机反馈门限、未使能判别）全部照旧生效。
     *
     * @param elapsed_s 从本段开始到现在的秒数
     */
    bool homingStep(double elapsed_s, double loop_dt, JointFeedback* feedback,
                    JointTelemetry* telemetry);

    /**
     * @brief 第四段：上电。复核 MIT 模式 + 出力自检 + 启动对齐。
     *
     * 前提：已 selfCheck()、已 releaseBrake()、已回 0 位（homed()）。
     * 调用这一刻起电机可以跟着目标出力，必须在人工确认之后调。
     *   ⑤ 0x71=0 复核（防止解抱闸到此刻之间被别的程序改掉）
     *   ⑥ 通道自检（解抱闸后）—— 判断「能否出力」的唯一可靠依据
     *   ⑦ 启动对齐校验（|实际 − 轨迹首点| ≤ startup_align_tolerance_deg）
     *
     * 成功后进入 Ready，等待 start() 放行。
     */
    bool energize(double start_position_rad, bool enable_probe, std::string* out_error);

    /// 便利入口（无人确认路径）：selfCheck → releaseBrake → planHoming（不推进）→
    /// energize。主程序不用它，它只给离线/单测场景留一个能一路走通的入口。
    bool prepare(double start_position_rad, bool zero_encoder, bool enable_probe,
                 std::string* out_error);

    /// 放行：Ready → Running。只有 Running 才会下发力矩。
    void start() { if (state_ == JointState::Ready) state_ = JointState::Running; }

    /**
     * @brief 推进一拍闭环控制。
     * @param target 本拍目标（关节端）
     * @param loop_dt 上一拍到现在的时间（秒），用于速度 IIR
     * @param feedback 输出：本拍实际状态
     * @param telemetry 输出：本拍中间量
     * @return false 表示本拍触发保护或发送失败，关节已停机
     */
    bool step(const JointTarget& target, double loop_dt, JointFeedback* feedback,
              JointTelemetry* telemetry);

    /// 只读快照，不发任何帧。日志线程用。
    JointFeedback snapshot() const;
    JointTelemetry lastTelemetry() const;

    /**
     * @brief 预热反馈流：补发零力矩 MIT 帧直到收到新鲜反馈。
     *
     * 用于「人工停顿后重新进入控制环」的衔接点。驱动器纯请求-应答，不发帧就
     * 永远拿不到反馈；而 torqueStep() 是先判反馈年龄再发帧，长时间停顿后第一拍
     * 必然命中老旧时间戳并误判为反馈超时。预热把这一步提前显式做掉。
     *
     * 帧内 kp/kd/pos/vel/力矩全 0，不产生任何出力。
     * @return 收到新鲜反馈返回 true；超时（startup_timeout_s）或关节已故障返回 false
     */
    bool warmUpFeedbackStream(std::string* out_error);

    /**
     * @brief 通道自检探针（可选，解抱闸前后各一次）。
     *
     * 给一个低于关节静摩擦的小力矩，用反馈电流判断驱动器输出级是否真的在工作。
     * 比「读 0x71 回读」可靠得多：去使能时命令照常被接收、反馈照常回读，
     * 唯一能区分的是电流有没有真的流出。
     */
    struct ProbeResult {
        bool alive = false;
        double base_mean_a = 0.0;
        double probe_mean_a = 0.0;
        double delta_a = 0.0;
        double std_error_a = 0.0;
        double threshold_a = 0.0;
        double expected_a = 0.0;
        double snr = 0.0;
    };
    ProbeResult probeTorqueChannel();

    /**
     * @brief 供电与故障诊断：母线电压(0x14) → 低压阈值(0x8C) → 清错(0x0B) → 重读错误位(0x0A)。
     *
     * 顺序不可交换：欠压会置 0x0A 的 bit2，若先读错误位就会带着「有故障」的结论
     * 退出，而真正的原因（电压多少、阈值多少）反而没打印出来。驱动器欠压保护会
     * **静默关闭输出级**：此时命令照常写入、反馈照常回读、错误位甚至可能为 0，
     * 但电流恒为量化零 —— 正是「命令 -3.57 Nm 却只有 -0.002 A」的另一种解释。
     *
     * @param out_report 供打印的多行文本（含每一项的读取结果）
     * @return 未发现活动供电/故障问题返回 true；欠压或清错后仍置位返回 false
     */
    bool diagnosePowerAndFault(std::string* out_report);

    /**
     * @brief 0x0B 清错 → 100 ms → 0x0A 复核，最多 attempts 轮，只有复核为 0 才算成功。
     *
     * 必须「清 + 复核」成对使用：0x0B 是无应答命令，发出去只代表字节进了 socket；
     * 0x0A 是**锁存**的，原因消失后位仍为 1，只有复核重读才能区分
     * 「历史故障已清掉」与「活动故障清不掉」。
     *
     * 驱动器上电自检期间会锁存欠压/过压位并闭锁输出级，此时切 0x71 也不会使能，
     * 所以这一步必须排在关节自检的 setMitMode 之前。
     *
     * @param attempts 最多重试轮数（每轮 = 发一次 0x0B + 等 100 ms + 读一次 0x0A）
     * @param out_bits 清错完成后残留的错误位（读不到时置 0xFFFFFFFF）
     * @param out_report 供主程序打印的多行文本（关节层不直接打印）
     * @return 残留为 0 返回 true；清后仍有位、或 0x0A 读不回来，返回 false
     */
    bool clearErrorsWithRetry(int attempts, uint32_t* out_bits, std::string* out_report);

    /// selfCheck() ⓪ 步清错留下的多行报告（成功也留痕，供主程序 [1/4] 打印）。
    /// 关节层不直接 printf，所以要靠这个把「清的什么、清没清掉」带给主程序。
    const std::string& clearReport() const { return clear_report_; }

    /// selfCheck() ⓪ 步清错完成时残留的错误位（0 = 当时已清空）。
    /// diagnosePowerAndFault() 用它区分两种非零：清错时就有的旧残留 vs 之后新冒出来的活动故障。
    uint32_t errorBitsAfterClear() const { return clear_residual_; }

    /// 解抱闸前那次通道探针的结果（selfCheck 里做）。
    /// 只用于失败归因：解抱闸前有电流、解抱闸后没有 ⇒ 0x1C 把驱动器切出了可控状态；
    /// 前后都没有 ⇒ 母线/急停/机械问题。
    bool probeBeforeAlive() const { return probe_before_alive_; }

    /// 发 0x02 停止帧并置 Faulted。可重复调用。
    void stop(const std::string& reason);

    /// 收尾：停编码器线程、关串口、发停止帧。不改变 fault 原因。
    void shutdown();

    /// 未使能判别计数（命令满力矩但电流恒为零）。
    long long unpoweredFrames() const { return unpowered_frames_; }
    double peakMotorCurrent() const { return peak_motor_current_; }
    double peakJointTorque() const { return peak_joint_torque_; }

private:
    struct EncoderState {
        bool valid = false;
        bool error = false;
        double angle_rad = 0.0;
        double velocity_rad_s = 0.0;
        double raw_angle_deg = 0.0;
        uint8_t status = 0;
        Clock::time_point stamp{};
        int consecutive_failures = 0;
        int consecutive_errors = 0;
        std::string last_error;
    };

    // ── 前馈模型 ────────────────────────────────────────────────────────
    double feedforwardTorque(double target_pos, double target_vel, double error_rad);
    double lowPassAlpha(double dt) const;

    // ── 编码器线程（仅 P 关节）────────────────────────────────────────────
    bool startEncoder(std::string* out_error, bool zero_encoder);
    void encoderLoop();
    void stopEncoder();
    EncoderState encoderSnapshot() const;

    // ── 反馈 ────────────────────────────────────────────────────────────
    /// 取本拍关节端位置/速度。P 用编码器，Y 用电机反馈。失败返回 false。
    bool resolveFeedback(double loop_dt, JointFeedback* out);

    /// 踢一脚反馈流：发一帧零力矩 MIT 指令，让驱动器回一帧 8 字节状态帧。
    /// 驱动器是纯请求-应答，不主动周期上报，所以「只读信箱不发帧」永远等不到数据。
    /// 调用时机必须严格限制在驱动器去使能 + 抱闸锁死阶段（自检、回 0 位规划前），
    /// 此时 kp/kd/力矩全 0 的帧只是一个不产生任何出力的查询帧。
    bool kickFeedbackStream();

    /// 发帧并等第一帧有效反馈，超时返回 false。deadline_s 为总等待时长。
    bool awaitFirstFeedback(double timeout_s, JointFeedback* out, std::size_t* out_frames_sent);

    /// 单拍力矩闭环的实体。step() 与 homingStep() 共用，避免两份保护逻辑。
    /// tracking_error_limit_deg / position_margin_deg 用来在回 0 期间放宽门限。
    bool torqueStep(const JointTarget& target, double loop_dt, double tracking_error_limit_deg,
                    double position_margin_deg, JointFeedback* feedback,
                    JointTelemetry* telemetry);

    // ── 内部状态 ────────────────────────────────────────────────────────
    JointParams params_;
    CanBus& bus_;
    taihu::MitModel model_{};

    JointState state_ = JointState::Closed;
    std::string fault_reason_;
    std::atomic<bool> stopped_{false};
    // shutdown() 会被腿级回滚、异常路径和析构重复调用，必须幂等。
    std::atomic<bool> shutdown_done_{false};

    // 库仑前馈的到向锁存：必须是成员，否则多关节共用一份静态状态。
    double latch_sign_ = 1.0;
    double coupling_pos_rad_ = 0.0;  ///< 耦合关节当前角（二元重力前馈用）

    // 解抱闸前那次探针的结果，只用于 energize() 失败时给出准确归因。
    bool probe_before_alive_ = false;

    // selfCheck() ⓪ 步清错的多行报告，成功与否都留痕，供主程序打印。
    std::string clear_report_;

    // selfCheck() ⓪ 步清错完成时残留的错误位（0 = 当时已清空）。
    uint32_t clear_residual_ = 0;

    // 抱闸 / 回 0 位
    bool brake_released_ = false;
    bool homing_planned_ = false;
    bool homed_ = false;
    double homing_start_rad_ = 0.0;   ///< 规划时的起始关节角
    double homing_duration_s_ = 0.0;  ///< 规划总时长

    // Y 关节速度 IIR
    bool velocity_filter_primed_ = false;
    double filtered_joint_velocity_ = 0.0;

    // 编码器
    std::unique_ptr<taihu::Rs485Port> port_;
    /// 非空表示串口由外部共享层持有（多编码器共一条总线），此时 port_ 保持空。
    SharedRs485Port* shared_port_ = nullptr;
    std::unique_ptr<taihu::MptEncoder> encoder_;
    std::thread encoder_thread_;
    mutable std::mutex encoder_mutex_;
    EncoderState encoder_state_;
    std::atomic<bool> encoder_stop_{false};

    // 快照
    mutable std::mutex snapshot_mutex_;
    JointFeedback feedback_snapshot_{};
    JointTelemetry telemetry_snapshot_{};

    // 统计
    long long unpowered_frames_ = 0;
    double peak_motor_current_ = 0.0;
    double peak_joint_torque_ = 0.0;
    double joint_min_rad_ = 0.0;
    double joint_max_rad_ = 0.0;
    bool joint_range_initialized_ = false;
    double tracking_err_max_rad_ = 0.0;
};

} // namespace legs_single

#endif // LEGS_SINGLE_JOINT_CONTROLLER_H