#ifndef LEGS_SINGLE_SINGLE_LEG_H
#define LEGS_SINGLE_SINGLE_LEG_H

/**
 * @file single_leg.h
 * @brief 一条腿（4 个关节 + 可选三指手爪）的完整控制对象。
 *
 * 把原先散落在 tools/leg/legs_single_claw_main.cpp main() 与
 * tests/legs_two_claw_readxlsx.cpp 里的六个零件拼装起来：
 *
 *   LegController（关节） + ClawController（手爪） + leg_bringup::Rig（上下文）
 *   + runBringUp（开机自检） + DataLogger（电机 / 关节 / 手爪三层日志）
 *   + 固定节拍循环（轨迹下发 / 保护停机 / 手爪边沿触发）
 *
 * 调用方从此只需要：
 *
 *   SingleLeg leg(opts, shared_port);       // 声明腿类型 + 参数文档
 *   leg.bringUp();                          // 开机自检（返回后自动进入待命保活）
 *   leg.runTrajectory(joint_traj, claw);    // 按轨迹跑（内部自己开循环）
 *   leg.shutdown();
 *
 * 或者自己掌握节拍（双腿必须严格同拍，不能用两个独立循环）：
 *
 *   leg.beginRun(&err, claw_traj);
 *   while (...) { leg.tick(target, dt, t_local); }
 *   leg.endRun();
 *
 * 关键约定（改之前务必读 src/leg/leg_bringup.h 顶部的安全约定）：
 *   - 腿臂一旦放行，就必须每 < 150 ms 收到一帧 MIT 帧，否则关节进不可恢复的
 *     Faulted。所以只要调用方不在逐拍驱动，本类就必须自己起后台保持线程；
 *     beginRun() 会把它停掉，resumeHold()/endRun() 之后由本类重新接管。
 *   - 手爪动作（seekOpen / grip）是阻塞的，从几百毫秒到数秒不等。本类把动作放在
 *     常驻 worker 线程里跑，主控制环一拍都不停 —— 手爪与关节逻辑上互不相干，
 *     时间轴以关节为准，绝不为了等手爪而暂停。
 *   - 手爪轨迹是 0/+1/-1 的采样表，边沿触发：0 = 待命（不影响正在进行的动作），
 *     +1 = 张开，-1 = 闭合。轨迹结束时手爪还没跑完就直接掐断，停住不动。
 *   - SharedRs485Port 由外部注入（多条腿的 P 关节共用同一个编码器串口），
 *     且必须比本对象活得久。
 */

#include <array>
#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "data_logger.h"
#include "joint_logger.h"
#include "joint_params.h"
#include "leg_bringup.h"
#include "leg_controller.h"
#include "shared_rs485_port.h"
#include "trajectory_source.h"

namespace legs_single {

// =============================================================================
//  手爪轨迹
// =============================================================================
/**
 * @brief 手爪轨迹的抽象接口，与关节轨迹共用同一条时间轴。
 *
 * `ITrajectorySource` 只描述关节（它返回 `std::vector<JointTarget>`），手爪要的是
 * 离散指令码，语义完全不同，所以单开一个接口而不是往关节接口里塞一个多余的字段。
 *
 * 一次性线上下发的约定（与关节一致）：
 *   0 = 待命（不改变正在进行的动作），+1 = 请求张开，-1 = 请求闭合。
 */
class IClawTrajectory {
public:
    virtual ~IClawTrajectory() = default;

    /// 轨迹总时长（秒），应与关节轨迹的 duration() 一致。
    virtual double duration() const = 0;

    /// 采样频率（Hz）。
    virtual double sampleHz() const = 0;

    /// 在时刻 t 采样，返回 0 / +1 / -1。
    virtual int sample(double t) const = 0;
};

/**
 * @brief 采样表实现：阶跃保持。
 *
 * `sample(t)` 返回「最后一个时间 <= t 的采样点」的码值，因此同符号连续若干帧
 * （含中间夹 0）自然就是同一次指令，只会在符号真正变化时产生边沿。
 */
class TableClawTrajectory : public IClawTrajectory {
public:
    TableClawTrajectory() = default;
    TableClawTrajectory(std::vector<double> times, std::vector<int> codes);

    /// 校验：非空、长度一致、时间严格递增、码值只能是 -1/0/+1。
    bool valid() const;
    /// 校验失败的原因（valid() 为真时为空）。
    const std::string& error() const;

    double duration() const override;
    double sampleHz() const override;
    int sample(double t) const override;

private:
    std::vector<double> times_;
    std::vector<int> codes_;
    std::string error_;
};

// =============================================================================
//  单腿控制对象
// =============================================================================
class SingleLeg {
public:
    struct Options {
        // ── 声明（必填）────────────────────────────────────────────────
        std::string params_path;  ///< 关节参数文档路径（JSONC）
        std::string leg_name;     ///< 腿类型："A" / "B" / "C" / "D"

        // ── 手爪（可选）───────────────────────────────────────────────
        bool claw_enabled = true;      ///< --no-claw 时为 false
        std::string claw_can;          ///< 空则沿用腿臂的 can_interface
        int claw_base_id = 11;
        int claw_group = 1;

        // ── 参数覆盖 ────────────────────────────────────────────────
        std::string encoder_device;  ///< 非空则覆盖本腿所有关节的编码器串口
        /// true 则回 0 位减速：homing_velocity_deg_per_s 减半、homing_min_duration_s 加倍
        bool homing_slow = false;

        // ── 日志（每次运行覆盖同名文件）───────────────────────────────
        std::string log_path;       ///< 空 = 不自建关节日志（由外部统一记录）
        std::string claw_log_path;  ///< 空 = 不记手爪日志
        std::string motor_log_path; ///< 空 = 不建电机表（默认，需显式开启）
        double log_hz = 10.0;
        double motor_log_hz = 10.0;

        // ── 运行 ────────────────────────────────────────────────────
        double control_hz = 0.0;     ///< 0 = 取参数文档里的 control_hz
        double status_hz = 50.0;     ///< 状态行打印频率（0 = 不打印）
        bool print_status = true;    ///< 双腿程序自己拼一行状态，可关掉

        /// 开机自检的人工确认门等选项。默认全部门开启。
        leg_bringup::BringUpOptions bringup;
    };

    /// 一次轨迹运行的结果。
    struct RunResult {
        bool ok = true;           ///< 每轮都完整跑到底
        bool interrupted = false; ///< 被 Ctrl+C 中止
        std::string reason;       ///< ok 为 false 时的原因
    };

    /**
     * @param opts   声明参数。
     * @param shared 外部持有的编码器串口（可为空：单腿独占本腿串口时不需要）。
     *               必须在任何 selfCheck 之前注入，且比本对象活得久。
     * @throws std::runtime_error 参数文档读不到 / 找不到该腿 / 参数校验失败 /
     *         构造 LegController 失败。
     */
    explicit SingleLeg(const Options& opts, SharedRs485Port* shared = nullptr);
    ~SingleLeg();

    SingleLeg(const SingleLeg&) = delete;
    SingleLeg& operator=(const SingleLeg&) = delete;

    // ── 基本信息 ────────────────────────────────────────────────────
    const std::string& legName() const;
    const LegParams& params() const;
    const std::vector<std::string>& jointNames() const;
    double controlHz() const;
    bool clawEnabled() const;
    bool clawOpen() const;
    const hands::ClawConfig& clawConfig() const;
    leg_bringup::Rig& rig();

    LegController& leg();
    hands::ClawController* claw();

    // ── 开机自检 ────────────────────────────────────────────────────
    /**
     * 跑完 [腿臂自检 → 解抱闸 → 回 0 位 → 上电放行 → 手爪自检]。
     * 返回 exit_code == 0 时本对象自动进入「待命保活」：后台线程按控制频率保持
     * 0 位、手爪按心跳兜底，直到 beginRun() / shutdown() 把它停掉。
     */
    leg_bringup::BringUpResult bringUp();

    // ── 驱动：外部掌握节拍（双腿必须同拍，用这个）────────────────────
    /**
     * 进入逐拍驱动状态：停掉待命保活线程、计时归零、按需打开自建日志。
     * @param claw_traj 手爪轨迹（可为空）。边沿检测在 tick() 内部完成。
     */
    bool beginRun(std::string* out_error, const IClawTrajectory* claw_traj = nullptr);

    /**
     * 推进一拍。
     * @param target           本拍 4 关节目标。
     * @param dt               距上一拍的实际时长（秒）。
     * @param trajectory_time_s 本拍在轨迹时间轴上的位置（秒），用于手爪边沿判定与日志时间列。
     * @return false 表示腿臂已进故障态（原因见 faulted()），调用方应停止驱动。
     */
    bool tick(const LegTarget& target, double dt, double trajectory_time_s,
              LegFeedback* out_feedback = nullptr, LegTelemetry* out_telemetry = nullptr);

    /// 退出逐拍驱动状态：关自建日志、把手爪还没跑完的动作掐断并停住。
    void endRun();

    /// 重新起待命保活线程（endRun 之后想让腿自己保持时调）。
    void resumeHold();

    // ── 驱动：自己开循环（单腿程序用）────────────────────────────────
    RunResult runTrajectory(const ITrajectorySource& joints, const IClawTrajectory* claw = nullptr,
                            long long loop = 1);

    // ── 手爪：同步接口（会阻塞调用线程，腿臂由后台线程保持）──────────
    bool gripNow(std::string* out_error = nullptr);
    bool seekOpenNow(std::string* out_error = nullptr);

    // ── 手爪：异步接口（不中断控制环，调用方继续 tick()）──────────────
    /**
     * 把一次手爪动作排给 worker 线程后立即返回。
     * 期间调用方必须继续 tick()（或让待命保活线程供帧），否则腿臂会掉帧进故障。
     * @param code +1 = 张开，-1 = 闭合；其他值直接返回 false。
     * @return false 表示手爪不可用（未使能 / 未打开）。
     */
    bool requestClawAction(int code);

    /// 是否有排队或正在执行的手爪动作（静默段用它决定还要不要继续等）。
    bool clawBusy() const;

    /// 本次 beginRun() 以来的真实经过时间（秒）——轨迹时间轴的权威来源。
    /// 调用方把它传给 tick() 的 trajectory_time_s，日志时间戳与之对齐。
    double elapsedS() const;

    /// 最近一次手爪动作是否成功（clawBusy() 为 false 时才有意义）。
    bool lastClawOk() const;
    /// 掐断正在跑的手爪动作（跨线程安全，只置一个原子位）。
    void requestClawAbort() noexcept;

    // ── 日志 ────────────────────────────────────────────────────────
    /// 本腿最近一拍的 4 行。
    const std::array<JointLogRow, 4>& logRows() const;

    /// 已落盘的关节日志行数（未开关节日志时为 0）。
    unsigned long long loggedRows() const;

    /// 已落盘的电机日志行数（未开电机表时为 0）。
    unsigned long long motorLoggedRows() const;

    /// 内部 DataLogger（可能为 nullptr，例如三层日志全关时）。
    DataLogger* dataLogger() { return logger_.get(); }
    const DataLogger* dataLogger() const { return logger_.get(); }

    // ── 故障与收尾 ──────────────────────────────────────────────────
    LegFeedback snapshot() const;
    bool faulted(std::string* out_reason = nullptr) const;
    bool fatal() const;
    const std::string& fatalReason() const;

    /// 只发停止帧，不 close / 不 shutdown（腿仍可继续用）。
    void stop(const std::string& reason);
    /// 完整收尾：停手爪 → 关日志 → 停腿臂。可重复调用。
    void shutdown();

private:
    void buildRig();
    bool resolveControlHz();

    // 待命保活线程
    void startHold();
    void stopHold();

    // 手爪动作线程
    void startClawWorker();
    void stopClawWorker();
    void clawWorkerLoop();
    void postClawRequest(int action);
    void waitClawIdle();
    void pollClawEdge(double trajectory_time_s);
    bool performClawAction(int action);
    void abortClawActionAndStop();

    // 日志
    bool openLogs(std::string* out_error);
    void closeLogs();

    void fillLogRows(const LegTarget& target, const LegFeedback& feedback,
                     const LegTelemetry& telemetry);
    void reportFatal(const std::string& reason);

    Options opts_;
    SharedRs485Port* shared_ = nullptr;

    LegParams params_;
    std::vector<std::string> joint_names_;
    double control_hz_ = 200.0;

    std::unique_ptr<LegController> leg_;
    std::unique_ptr<hands::ClawController> claw_;
    std::unique_ptr<DataLogger> logger_;   ///< 三层日志门面，三层全关时为空
    hands::ClawConfig claw_config_{};

    leg_bringup::Rig rig_{};

    // 待命保活
    std::unique_ptr<leg_bringup::MotorHolder> holder_;
    std::unique_ptr<leg_bringup::ClawBeatKeeper> claw_keeper_;

    // 逐拍驱动状态
    bool running_ = false;          ///< beginRun() 之后为真
    long long tick_ = 0;
    long long print_divisor_ = 4;
    long long claw_beat_ticks_ = 50;
    long long claw_beat_countdown_ = 0;
    const IClawTrajectory* claw_traj_ = nullptr;
    int last_claw_code_ = 0;

    std::array<JointLogRow, 4> log_rows_{};

    bool claw_worker_started_ = false;
    std::thread claw_worker_;
    mutable std::mutex claw_mtx_;   ///< mutable：lastClawOk() 是 const 查询
    std::condition_variable claw_cv_;
    std::condition_variable claw_done_cv_;
    std::atomic<bool> claw_busy_{false};
    bool claw_quit_ = false;
    int claw_pending_ = 0;
    int claw_current_action_ = 0;
    bool claw_last_ok_ = true;
    long long claw_actions_ = 0;

    bool shut_down_ = false;
};

} // namespace legs_single

#endif // LEGS_SINGLE_SINGLE_LEG_H