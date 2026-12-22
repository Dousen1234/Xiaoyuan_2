#ifndef LEGS_SINGLE_DATA_LOGGER_H
#define LEGS_SINGLE_DATA_LOGGER_H

/**
 * @file data_logger.h
 * @brief 「电机 → 关节 → 腿臂」三层日志的统一门面。
 *
 * 现状是三个彼此独立的记录器：
 *   - taihu::MotorLogger      电机端原始反馈（每条总线一张表，无独立线程）
 *   - legs_single::JointLogger 关节端目标/实测（带独立线程，单槽最新值）
 *   - hands::ClawLogger        手爪端（无独立线程，由 ClawController 反馈帧驱动）
 * 本类只做聚合与编排，**不改任何一个 CSV 的列名与列序**，因此现有的
 * draw/make_pics/plot_legs_log.py、plot_legs_claw_log.py、plot_motor_log.py
 * 全部零改动可用。
 *
 * 分层职责（本类内部）：
 *   - 关节层：直接复用 JointLogger 的线程，仅把 4 行快照转发过去；
 *   - 电机层：本类自己起一条低频线程，用 CanBus::latestFeedback() 抄信箱
 *     （不碰 socket，绝不与 200 Hz 控制环抢帧）；母线电压与错误位这两个
 *     「慢列」默认不读，只在异常时补读并自我限流；
 *   - 手爪层：只负责创建 / 持有 / 关闭，写入仍由 ClawController 的反馈帧
 *     回调驱动（手爪是边沿触发的一次性动作，按固定频率采样只会写出噪声）。
 *
 * 三条硬约束（改之前务必读）：
 *   1. 电机表的慢列（0x14 母线电压 / 0x0A 错误位）走的是同步问答命令，
 *      默认阻塞 500 ms，且同一 motor_id 上不允许两条命令叠加。绝不能按
 *      采样频率轮询，否则会把控制环、也会把关节自身的 clearErrorsWithRetry
 *      挤掉。这里只在「该电机报错 / 反馈变陈旧 / 整腿已进故障态」时补读
 *      一次，同一电机两次补读至少间隔 slow_read_min_interval_s，且每拍最多
 *      补读一颗电机。补读失败一律静默——故障态下这个通道本来就大概率被
 *      关节占着，报错只会刷屏。
 *   2. 析构（或 stop()）之前，调用方必须先摘掉所有指向内部 logger 的裸指针
 *      （leg_bringup::Rig::logger / claw_logger）。MotorHolder 后台线程每拍
 *      都会读这两个指针，顺序反了就会有一段悬空窗口。
 *   3. 电机表默认关闭：Options.motor_path 为空即不建表、不起线程。
 */

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "joint_logger.h"
#include "motor_logger.h"

namespace legs_single {

class LegController;

} // namespace legs_single

namespace hands {
class ClawLogger;
} // namespace hands

namespace legs_single {

/**
 * @brief 三层日志的统一门面。一条腿一个实例（关节表按腿分开）。
 *
 * 典型用法（见 SingleLeg::openLogs / closeLogs）：
 *
 *   DataLogger::Options o;
 *   o.leg_name    = "A";
 *   o.joint_path  = "legs_two_claw_leg_a.csv";
 *   o.joint_names = {...4 个关节名...};
 *   o.motor_path  = motor_log_on ? "legs_two_claw_motor_a.csv" : "";  // 默认空
 *   o.motor_ids   = {1,2,3,4};
 *   o.claw_path   = "legs_two_claw_claw_a.csv";
 *
 *   DataLogger log(o, leg_controller);
 *   log.open(&err);          // 关节表失败会返回 false（阻断运行）
 *   log.start();             // 起关节线程 + 电机线程
 *   ... 每拍 log.update(t, rows); ...
 *   log.stop();              // 停线程 + flush + close，可重复调用
 */
class DataLogger {
public:
    struct Options {
        std::string leg_name; ///< 仅用于告警文本，如 "A"

        // ── 关节 / 腿臂层 ────────────────────────────────────────────
        std::string joint_path;              ///< 空 = 不记关节日志
        std::vector<std::string> joint_names; ///< 列前缀，顺序与 update() 的行一致
        double joint_hz = 10.0;              ///< 关节表落盘频率

        // ── 电机层（默认关闭）────────────────────────────────────────
        std::string motor_path;              ///< 空 = 不建电机表、不起线程（默认）
        std::vector<unsigned> motor_ids;     ///< 电机表列顺序（通常是 4 个 CAN ID）
        double motor_hz = 10.0;              ///< 电机表落盘频率
        /// 同一电机两次「慢列补读」之间的最小间隔（秒）。补读是 500 ms 级阻塞
        /// 同步命令，绝不能贴着采样频率做。
        double slow_read_min_interval_s = 1.0;
        /// 反馈年龄超过此值即视为「陈旧」，触发一次慢列补读（秒）。
        double stale_feedback_s = 0.1;

        // ── 手爪层 ──────────────────────────────────────────────────
        std::string claw_path;               ///< 空 = 不记手爪日志
        uint16_t claw_base_id = 11;
    };

    /**
     * @param opts 三层路径与采样参数。
     * @param leg  非拥有。仅电机层用：`leg->bus()` 抄反馈信箱，
     *             `leg->faulted()` 判「整腿已进故障态」这个补读触发条件。
     *             可传 nullptr（则电机层不工作）。
     */
    explicit DataLogger(const Options& opts, LegController* leg = nullptr);
    ~DataLogger();

    DataLogger(const DataLogger&) = delete;
    DataLogger& operator=(const DataLogger&) = delete;

    // ── 生命周期 ────────────────────────────────────────────────────
    /**
     * 打开三层文件（截断已有内容）。
     *
     * - 关节表打不开 → 返回 false 并把原因写进 out_error（应当阻断整趟运行：
     *   跑动作却不知道有没有记录，比不跑更危险）；
     * - 电机表 / 手爪表打不开 → 只在 stderr 告警，继续跑（与重构前一致）。
     */
    bool open(std::string* out_error);

    /// 起关节记录线程（内部 JointLogger）与电机采样线程。未 open() 成功时空操作。
    void start();

    /// 停线程 + flush + close。可重复调用。调用前务必先摘掉外部的裸指针。
    void stop();

    bool opened() const { return opened_; }

    // ── 关节层：每拍调用 ────────────────────────────────────────────
    /// 覆盖单槽快照（不阻塞）。@param loop_time_s 该拍的控制时间戳，直接写进 time_s 列
    void update(double loop_time_s, const std::array<JointLogRow, 4>& rows);
    void update(double loop_time_s, const std::vector<JointLogRow>& rows);

    // ── 内部 logger 的裸指针（给 leg_bringup::Rig 与 ClawController 用）──
    JointLogger* jointLogger() { return joint_.get(); }
    const JointLogger* jointLogger() const { return joint_.get(); }
    hands::ClawLogger* clawLogger() { return claw_.get(); }
    const hands::ClawLogger* clawLogger() const { return claw_.get(); }

    // ── 统计 ────────────────────────────────────────────────────────
    unsigned long long jointRows() const;
    unsigned long long motorRows() const { return motor_rows_.load(); }

    bool jointOpen() const { return joint_ != nullptr && joint_->opened(); }
    bool motorOpen() const { return motor_ != nullptr; }
    bool clawOpen() const { return claw_ != nullptr; }

    const std::string& jointPath() const { return opts_.joint_path; }
    const std::string& motorPath() const { return opts_.motor_path; }
    const std::string& clawPath() const { return opts_.claw_path; }
    const Options& options() const { return opts_; }

private:
    void motorLoop();
    /// 采一拍电机状态并落盘。内部最多补读一颗电机的慢列。
    void sampleMotors();
    void warn(const std::string& text) const;

    Options opts_;
    LegController* leg_ = nullptr;

    std::unique_ptr<JointLogger> joint_;
    std::unique_ptr<taihu::MotorLogger> motor_;
    std::unique_ptr<hands::ClawLogger> claw_;

    bool opened_ = false;

    // 关节层：复用 4 行缓冲，避免 200 Hz 每拍分配
    std::vector<JointLogRow> joint_rows_;

    // 电机层线程
    std::thread motor_thread_;
    std::mutex motor_mutex_;
    std::condition_variable motor_cv_;
    bool motor_quit_ = false;
    std::atomic<unsigned long long> motor_rows_{0};
    /// 慢列的粘滞值：补读成功才刷新，未补读的拍沿用上一次的值（0 表示还没读到）。
    std::vector<int32_t> motor_voltage_v_;
    std::vector<uint32_t> motor_error_bits_;
    std::vector<double> last_slow_read_s_; ///< 每颗电机上次补读的时刻（秒）
};

} // namespace legs_single

#endif // LEGS_SINGLE_DATA_LOGGER_H