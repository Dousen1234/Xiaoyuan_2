// =============================================================================
//  single_leg.cpp  ——  单腿（4 关节 + 可选三指手爪）控制对象的实现
//
//  实现约定（与单腿 / 双腿两个程序的历史行为逐条对齐，改之前必读）：
//   1. 腿臂放行后每 < 150 ms 必须有一帧 MIT 帧。所以本类的每条阻塞路径都必须
//      明确「这一段时间谁在供帧」：待命态是 MotorHolder 线程，逐拍驱动态是
//      调用方的 tick()，两者互斥（beginRun 先开日志再停保持线程，endRun 先恢复
//      保持线程再关日志），绝不出现两条线程同时 step() 同一条腿。
//   2. 手爪动作在常驻 worker 线程里跑，主环一拍都不停。claw_busy_ 覆盖「已排队 +
//      正在执行」整段区间，主环只在它为假时喂心跳，因此不存在两个线程同时驱动
//      同一个 ClawController 的窗口。
//   3. 手爪轨迹边沿触发：0 待命（不打断），+1 张开，-1 闭合；符号变化立即掐断
//      当前动作并换向。轨迹跑完时手爪还没收尾就直接打断并 STOP，停在原地不动。
// =============================================================================

#include "single_leg.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <utility>

#include "Data_logger/claw_logger.h"
#include "hands2can/claw_protocol.h"
#include "hands_motorctl_module/position_ctrl_logic.h"
#include "tools/cli_common.h"
#include "tools/time_util.h"

namespace legs_single {

namespace cli = hands::cli;
namespace pc = posctrl;
namespace proto = hands2can;

namespace {

/// 腿臂段里也要给手爪喂心跳（固件命令看门狗 500 ms）。
/// 200 Hz 下每 50 拍喂一次 = 250 ms，留一倍余量。
constexpr double kClawBeatSeconds = 0.25;

/// 控制环落后超过这么多拍就重新对齐绝对时刻，绝不「补发」一串帧追时间。
constexpr long long kReacquireTicks = 5;

std::string upperCase(std::string text) {
    for (char& c : text) {
        if (c >= 'a' && c <= 'z')
            c = static_cast<char>(c - 'a' + 'A');
    }
    return text;
}

/// 腿名不区分大小写（命令行常见 `--leg a`）。命中返回下标，未命中返回 legs.size()。
std::size_t findLegIndex(const LegsConfig& config, const std::string& name) {
    const std::string want = upperCase(name);
    for (std::size_t i = 0; i < config.legs.size(); ++i) {
        if (upperCase(config.legs[i].name) == want)
            return i;
    }
    return config.legs.size();
}

void fillRow(JointLogRow* row, const JointTarget& target, const JointFeedback& feedback,
             const JointTelemetry& telemetry) {
    row->target_position_rad = target.position_rad;
    row->actual_position_rad = feedback.position_rad;
    row->actual_motor_position_rad = feedback.motor_position_rad;
    row->actual_velocity_rad_s = feedback.velocity_rad_s;
    row->safe_motor_torque_nm = telemetry.safe_motor_torque_nm;
}

} // namespace

// =============================================================================
//  TableClawTrajectory
// =============================================================================
TableClawTrajectory::TableClawTrajectory(std::vector<double> times, std::vector<int> codes)
    : times_(std::move(times)), codes_(std::move(codes)) {
    if (times_.empty()) {
        error_ = "手爪轨迹为空";
        return;
    }
    if (times_.size() != codes_.size()) {
        error_ = "手爪轨迹时间列与码值列长度不一致";
        return;
    }
    for (std::size_t i = 0; i < times_.size(); ++i) {
        const int code = codes_[i];
        if (code != -1 && code != 0 && code != 1) {
            error_ = "手爪轨迹第 " + std::to_string(i + 1) + " 个采样点的码值是 " +
                     std::to_string(code) + "，只允许 -1 / 0 / +1";
            return;
        }
        if (i > 0 && !(times_[i] > times_[i - 1])) {
            error_ = "手爪轨迹时间列必须严格递增（第 " + std::to_string(i + 1) + " 个采样点 " +
                     std::to_string(times_[i]) + " s 不大于前一个）";
            return;
        }
    }
}

bool TableClawTrajectory::valid() const { return error_.empty(); }

const std::string& TableClawTrajectory::error() const { return error_; }

double TableClawTrajectory::duration() const {
    if (times_.empty())
        return 0.0;
    return times_.back();
}

double TableClawTrajectory::sampleHz() const {
    if (times_.size() < 2)
        return 0.0;
    const double span = times_.back() - times_.front();
    if (span <= 0.0)
        return 0.0;
    return static_cast<double>(times_.size() - 1) / span;
}

int TableClawTrajectory::sample(double t) const {
    if (codes_.empty())
        return 0;
    // 阶跃保持：取「最后一个时间 <= t」的码值。同符号的连续若干帧因此自然
    // 只产生一次边沿，中间夹 0 也不会重复触发。
    const auto it = std::upper_bound(times_.begin(), times_.end(), t);
    if (it == times_.begin())
        return codes_.front();
    const std::size_t index = static_cast<std::size_t>((it - times_.begin()) - 1);
    return codes_[index];
}

// =============================================================================
//  构造 / 析构
// =============================================================================
SingleLeg::SingleLeg(const Options& opts, SharedRs485Port* shared)
    : opts_(opts), shared_(shared) {
    if (opts_.params_path.empty())
        throw std::runtime_error("SingleLeg：params_path 为空，必须指定关节参数文档路径");
    if (opts_.leg_name.empty())
        throw std::runtime_error("SingleLeg：leg_name 为空，必须指定腿类型（A/B/C/D）");

    LegsConfig config;
    try {
        config = loadLegsConfig(opts_.params_path);
    } catch (const std::exception& e) {
        throw std::runtime_error(std::string("SingleLeg：参数文档加载失败（") + opts_.params_path +
                                 "）：" + e.what());
    }

    const std::size_t index = findLegIndex(config, opts_.leg_name);
    if (index >= config.legs.size()) {
        std::string available;
        for (const LegParams& leg : config.legs) {
            if (!available.empty())
                available += " ";
            available += leg.name;
        }
        throw std::runtime_error("SingleLeg：参数文档里没有腿 \"" + opts_.leg_name +
                                 "\"。可用：" + available);
    }

    // 拷贝一份再改：编码器串口是运行时覆盖项，绝不能污染内存里的参数文档。
    params_ = config.legs[index];
    if (opts_.homing_slow) {
        for (JointParams& joint : params_.joints) {
            joint.homing_min_duration_s *= 2.0;
            joint.homing_velocity_deg_per_s /= 2.0;
        }
    }
    if (!opts_.encoder_device.empty()) {
        for (JointParams& joint : params_.joints) {
            if (joint.has_encoder)
                joint.encoder_device = opts_.encoder_device;
        }
        try {
            params_.validate();
        } catch (const std::exception& e) {
            throw std::runtime_error(std::string("SingleLeg：覆盖编码器串口后参数校验失败：") +
                                     e.what());
        }
    }

    if (params_.joints.empty())
        throw std::runtime_error("SingleLeg：腿 \"" + params_.name + "\" 没有任何关节");
    if (params_.can_interface.empty())
        throw std::runtime_error("SingleLeg：腿 \"" + params_.name + "\" 的 can_interface 为空");

    // control_hz 必须 4 个关节一致且为正，否则同一拍的 dt 没有统一口径。
    const double hz_from_params = params_.joints.front().control_hz;
    for (const JointParams& joint : params_.joints) {
        if (std::abs(joint.control_hz - hz_from_params) > 1e-9) {
            throw std::runtime_error("SingleLeg：关节 " + joint.name + " 的 control_hz=" +
                                     std::to_string(joint.control_hz) + " 与 " +
                                     params_.joints.front().name + " 的 " +
                                     std::to_string(hz_from_params) + " 不一致");
        }
    }
    if (hz_from_params <= 0.0)
        throw std::runtime_error("SingleLeg：参数文档里的 control_hz 必须为正");

    joint_names_.clear();
    for (const JointParams& joint : params_.joints)
        joint_names_.push_back(joint.name);

    if (!resolveControlHz())
        throw std::runtime_error("SingleLeg：无法解析控制频率");

    try {
        leg_ = std::make_unique<LegController>(params_);
    } catch (const std::exception& e) {
        throw std::runtime_error(std::string("SingleLeg：LegController 构造失败：") + e.what());
    }

    // 多条腿的 P 关节共用一根 RS485 时，必须在任何 selfCheck 之前注入，
    // 否则各关节会各自 open 同一个 tty 互相偷字节。
    if (shared_ != nullptr)
        leg_->setSharedRs485Port(shared_);

    buildRig();
    startClawWorker();
}

SingleLeg::~SingleLeg() { shutdown(); }

bool SingleLeg::resolveControlHz() {
    const double hz_from_params = params_.joints.empty() ? 0.0 : params_.joints.front().control_hz;
    if (opts_.control_hz > 0.0) {
        control_hz_ = opts_.control_hz;
    } else if (hz_from_params > 0.0) {
        control_hz_ = hz_from_params;
    } else {
        return false;
    }

    if (opts_.print_status && opts_.status_hz > 0.0)
        print_divisor_ = std::max<long long>(1, std::llround(control_hz_ / opts_.status_hz));
    else
        print_divisor_ = 1;

    claw_beat_ticks_ = std::max<long long>(1, std::llround(control_hz_ * kClawBeatSeconds));
    return true;
}

void SingleLeg::buildRig() {
    rig_.leg = leg_.get();
    rig_.names = &joint_names_;
    rig_.control_hz = control_hz_;
    rig_.print_divisor = print_divisor_;
    rig_.claw_enabled = opts_.claw_enabled;
    rig_.claw = claw_.get();          // 开机自检之前为空
    rig_.claw_logger = nullptr;       // 由 openLogs() 在建好 DataLogger 后挂上
    rig_.held_target = LegTarget{};
}

// =============================================================================
//  基本信息
// =============================================================================
const std::string& SingleLeg::legName() const { return params_.name; }
const LegParams& SingleLeg::params() const { return params_; }
const std::vector<std::string>& SingleLeg::jointNames() const { return joint_names_; }
double SingleLeg::controlHz() const { return control_hz_; }
bool SingleLeg::clawEnabled() const { return opts_.claw_enabled; }
bool SingleLeg::clawOpen() const { return rig_.claw_open; }
const hands::ClawConfig& SingleLeg::clawConfig() const { return claw_config_; }
leg_bringup::Rig& SingleLeg::rig() { return rig_; }
LegController& SingleLeg::leg() { return *leg_; }
hands::ClawController* SingleLeg::claw() { return claw_.get(); }

// =============================================================================
//  开机自检
// =============================================================================
leg_bringup::BringUpResult SingleLeg::bringUp() {
    leg_bringup::BringUpOptions bo = opts_.bringup;
    bo.control_hz = control_hz_;
    bo.claw_enabled = opts_.claw_enabled && opts_.bringup.claw_enabled;
    bo.claw_can = opts_.claw_can.empty() ? params_.can_interface : opts_.claw_can;
    bo.claw_base_id = opts_.claw_base_id;
    bo.claw_group = opts_.claw_group;

    rig_.claw_enabled = bo.claw_enabled;
    rig_.gate_claw = bo.gate_claw;
    rig_.control_hz = control_hz_;
    rig_.print_divisor = print_divisor_;

    std::unique_ptr<hands::ClawController> created;
    const leg_bringup::BringUpResult result =
        leg_bringup::runBringUp(rig_, params_, bo.claw_enabled ? &created : nullptr, nullptr, bo);

    if (result.exit_code != 0) {
        claw_.reset();
        rig_.claw = nullptr;
        return result;
    }

    claw_ = std::move(created);
    claw_config_ = result.claw_config;
    rig_.claw = claw_.get();

    // 返回后自动进入待命保活：调用方可能隔几分钟才放行轨迹，
    // 这段时间腿臂必须持续收到 MIT 帧，手爪必须持续收到心跳。
    startHold();
    return result;
}

// =============================================================================
//  待命保活
// =============================================================================
void SingleLeg::startHold() {
    if (holder_ != nullptr || !rig_.leg_running)
        return;
    // 直接持有 MotorHolder（而不是 MotorHoldScope）是为了让 rig_.hold_active
    // 如实反映「已有后台线程在供帧」：否则嵌套的 MotorHoldScope 会再起一条线程，
    // 帧率翻倍并撕裂 JointController 的内部状态。
    holder_ = std::make_unique<leg_bringup::MotorHolder>(rig_, rig_.held_target);
    rig_.hold_active = true;
    claw_keeper_ = std::make_unique<leg_bringup::ClawBeatKeeper>(rig_);
}

void SingleLeg::stopHold() {
    // ClawBeatKeeper 必须先死：stopClawHeld() 在 claw_hold_active 为真时会拒绝执行
    // 保命 STOP。两个 cla** 自身的顺序在 ClawBeatKeeper 析构里已经处理（先 join 再清标志）。
    claw_keeper_.reset();
    holder_.reset();
    rig_.hold_active = false;
}

void SingleLeg::resumeHold() { startHold(); }

// =============================================================================
//  逐拍驱动
// =============================================================================
bool SingleLeg::beginRun(std::string* out_error, const IClawTrajectory* claw_traj) {
    if (running_)
        return true;

    // 顺序很关键：日志在保持线程还活着的时候打开（建目录 / 截断 / 写表头都是磁盘 IO，
    // 不能插在「就绪」和第一帧力矩之间），打开之后才停保持线程交给调用方驱动。
    std::string err;
    if (!openLogs(&err)) {
        if (out_error != nullptr)
            *out_error = err;
        return false;
    }

    stopHold();

    claw_traj_ = claw_traj;
    last_claw_code_ = 0;
    tick_ = 0;
    rig_.tick = 0;
    rig_.claw_beat_countdown = 0;
    rig_.begin = Clock::now();
    rig_.previous = rig_.begin;
    rig_.next_tick = rig_.begin;
    rig_.loop_time_s = 0.0;
    rig_.held_target = LegTarget{};
    running_ = true;

    // 轨迹起点就要求手爪动作时（HA/HB 第 1 帧为 ±1），这里先把它排上队。
    if (claw_traj_ != nullptr)
        pollClawEdge(0.0);
    return true;
}

bool SingleLeg::tick(const LegTarget& target, double dt, double trajectory_time_s,
                     LegFeedback* out_feedback, LegTelemetry* out_telemetry) {
    if (!running_ || leg_ == nullptr)
        return false;
    if (rig_.fatal)
        return false;

    LegFeedback feedback;
    LegTelemetry telemetry;
    if (!leg_->step(target, dt, &feedback, &telemetry)) {
        std::string reason;
        leg_->faulted(&reason);
        reportFatal(reason.empty() ? "leg->step 失败（原因未知）" : reason);
        return false;
    }

    rig_.held_target = target;
    rig_.loop_time_s = trajectory_time_s;
    fillLogRows(target, feedback, telemetry);
    if (logger_ != nullptr)
        logger_->update(trajectory_time_s, log_rows_);

    // 手爪固件 500 ms 命令看门狗：腿臂段里也必须持续喂心跳。
    // claw_busy_ 覆盖「已排队 + 正在执行」整段区间，为假时手爪只可能空闲在 IDLE，
    // 此时喂一拍心跳是安全的。
    if (rig_.claw_open && claw_ != nullptr && !claw_busy_.load()) {
        if (--rig_.claw_beat_countdown <= 0) {
            rig_.claw_beat_countdown = claw_beat_ticks_;
            leg_bringup::clawFeed(rig_);
        }
    }

    if (claw_traj_ != nullptr)
        pollClawEdge(trajectory_time_s);

    if (opts_.print_status && opts_.status_hz > 0.0 && tick_ % print_divisor_ == 0) {
        std::printf("\r t=%7.3f", trajectory_time_s);
        for (std::size_t i = 0; i < joint_names_.size(); ++i) {
            std::printf(" | %s %+7.4f/%+7.4f", joint_names_[i].c_str(),
                        feedback.at(static_cast<unsigned>(i + 1)).position_rad,
                        target.at(static_cast<unsigned>(i + 1)).position_rad);
        }
        std::fflush(stdout);
    }

    if (out_feedback != nullptr)
        *out_feedback = feedback;
    if (out_telemetry != nullptr)
        *out_telemetry = telemetry;
    ++tick_;
    ++rig_.tick;
    return true;
}

void SingleLeg::endRun() {
    if (!running_)
        return;
    running_ = false;
    claw_traj_ = nullptr;
    if (opts_.print_status && opts_.status_hz > 0.0)
        std::printf("\n");

    // 收尾顺序：先保证腿臂有人供帧（否则掐手爪 + STOP 那一两秒会把关节打进
    // 不可恢复的 Faulted），再关日志，最后才恢复待命保活。
    //
    // 关日志必须排在开始待命保活之前：MotorHolder 每拍都会读 rig_.logger，
    // 若先 startHold() 再 closeLogs()（reset 掉 logger_），后台线程会踩到
    // 已经析构的 DataLogger。此刻恰好没有任何线程在跑，是最安全的关闭窗口。
    const bool need_feed = rig_.leg_running && !rig_.hold_active;
    std::unique_ptr<leg_bringup::MotorHolder> feed;
    if (need_feed) {
        feed = std::make_unique<leg_bringup::MotorHolder>(rig_, rig_.held_target);
        rig_.hold_active = true;
    }
    abortClawActionAndStop();
    if (feed != nullptr) {
        feed.reset();
        rig_.hold_active = false;
    }

    closeLogs();
    startHold();
}

// =============================================================================
//  自己开循环
// =============================================================================
SingleLeg::RunResult SingleLeg::runTrajectory(const ITrajectorySource& joints,
                                              const IClawTrajectory* claw, long long loop) {
    RunResult result;
    std::string err;
    const double span = joints.duration();
    if (span <= 0.0) {
        result.ok = true;
        return result;
    }
    if (!beginRun(&err, claw)) {
        result.ok = false;
        result.reason = err;
        return result;
    }

    const std::vector<std::string>& names = joints.jointNames();
    const std::size_t joint_count = std::min<std::size_t>(names.size(), joint_names_.size());
    // 关节名 → 槽位：优先按名字对齐（轨迹可能只覆盖本腿的一部分关节），
    // 名字对不上时退回同名顺序下标。
    std::array<unsigned, 4> slots{0, 0, 0, 0};
    for (std::size_t i = 0; i < joint_count; ++i) {
        unsigned slot = 0;
        if (!names[i].empty())
            slot = leg_->slotOf(names[i]);
        slots[i] = slot != 0 ? slot : static_cast<unsigned>(i + 1);
    }

    const double period_s = 1.0 / control_hz_;
    const auto period =
        std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(period_s));
    const auto reacquire = period * kReacquireTicks;

    long long rounds = 0;
    while (!hands::interrupted() && (loop == 0 || rounds < loop)) {
        const Clock::time_point round_begin = Clock::now();
        rig_.next_tick = round_begin;
        rig_.previous = round_begin;
        bool round_ok = true;

        while (!hands::interrupted()) {
            rig_.next_tick += period;
            std::this_thread::sleep_until(rig_.next_tick);

            const auto now = Clock::now();
            // 调度被抢占导致落后超过 5 个周期时重新对齐，否则会连发一串帧去「补课」。
            if (rig_.next_tick + reacquire < now)
                rig_.next_tick = now;

            const double dt = std::chrono::duration<double>(now - rig_.previous).count();
            rig_.previous = now;
            const double t_local = std::chrono::duration<double>(now - round_begin).count();
            if (t_local >= span)
                break;

            const TrajectorySample sample = joints.sample(std::min(t_local, span));
            LegTarget target;
            for (std::size_t i = 0; i < joint_count; ++i) {
                const unsigned slot = slots[i];
                if (slot < 1 || slot > 4)
                    continue;
                target.at(slot).position_rad = sample[i].position_rad;
                target.at(slot).velocity_rad_s = sample[i].velocity_rad_s;
            }

            if (!tick(target, dt, t_local)) {
                round_ok = false;
                break;
            }
        }

        if (!round_ok || rig_.fatal) {
            result.ok = false;
            result.reason = rig_.fatal_reason;
            break;
        }
        ++rounds;
    }

    abortClawActionAndStop();
    endRun();
    result.interrupted = hands::interrupted();
    if (hands::interrupted() && result.ok)
        result.interrupted = true;
    return result;
}

// =============================================================================
//  手爪：同步接口
// =============================================================================
bool SingleLeg::gripNow(std::string* out_error) {
    if (claw_ == nullptr || !rig_.claw_open) {
        if (out_error != nullptr)
            *out_error = "手爪未打开";
        return false;
    }
    // 调用方此刻没有逐拍驱动、也没有待命保活线程时，动作期间必须自起一条保持线程。
    std::unique_ptr<leg_bringup::MotorHoldScope> scope;
    if (rig_.leg_running && !rig_.hold_active && !running_)
        scope = std::make_unique<leg_bringup::MotorHoldScope>(rig_);

    postClawRequest(-1);
    waitClawIdle();
    const bool ok = claw_last_ok_;
    if (!ok && out_error != nullptr)
        *out_error = "手爪闭合失败（详见上面的固件状态）";
    return ok && !rig_.fatal;
}

bool SingleLeg::seekOpenNow(std::string* out_error) {
    if (claw_ == nullptr || !rig_.claw_open) {
        if (out_error != nullptr)
            *out_error = "手爪未打开";
        return false;
    }
    std::unique_ptr<leg_bringup::MotorHoldScope> scope;
    if (rig_.leg_running && !rig_.hold_active && !running_)
        scope = std::make_unique<leg_bringup::MotorHoldScope>(rig_);

    postClawRequest(1);
    waitClawIdle();
    const bool ok = claw_last_ok_;
    if (!ok && out_error != nullptr)
        *out_error = "手爪张开失败（详见上面的固件状态）";
    return ok && !rig_.fatal;
}

void SingleLeg::requestClawAbort() noexcept {
    if (claw_ != nullptr)
        claw_->requestAbort();
}

bool SingleLeg::requestClawAction(int code) {
    if (code != 1 && code != -1)
        return false;
    if (claw_ == nullptr || !rig_.claw_open)
        return false;
    postClawRequest(code);
    return true;
}

bool SingleLeg::clawBusy() const { return claw_busy_.load(); }

double SingleLeg::elapsedS() const {
    if (!running_)
        return 0.0;
    return std::chrono::duration<double>(Clock::now() - rig_.begin).count();
}

bool SingleLeg::lastClawOk() const {
    std::lock_guard<std::mutex> lk(claw_mtx_);
    return claw_last_ok_;
}

// =============================================================================
//  日志
// =============================================================================
const std::array<JointLogRow, 4>& SingleLeg::logRows() const { return log_rows_; }

unsigned long long SingleLeg::loggedRows() const {
    return logger_ != nullptr ? logger_->jointRows() : 0ULL;
}

unsigned long long SingleLeg::motorLoggedRows() const {
    return logger_ != nullptr ? logger_->motorRows() : 0ULL;
}

bool SingleLeg::openLogs(std::string* out_error) {
    const bool want_claw =
        !opts_.claw_log_path.empty() && claw_ != nullptr && rig_.claw_open;
    if (opts_.log_path.empty() && opts_.motor_log_path.empty() && !want_claw)
        return true;
    if (logger_ != nullptr)
        return true;

    // 电机表的列顺序就是本腿 4 个关节的 CAN ID（slot 1..4 与 ID 一一对应）。
    std::vector<unsigned> motor_ids;
    if (!opts_.motor_log_path.empty()) {
        for (unsigned slot = 1; slot <= 4; ++slot)
            motor_ids.push_back(params_.joints[slot - 1].motor_id);
    }

    DataLogger::Options log_opts;
    log_opts.leg_name = params_.name;
    log_opts.joint_path = opts_.log_path;
    log_opts.joint_names = joint_names_;
    log_opts.joint_hz = opts_.log_hz;
    log_opts.motor_path = opts_.motor_log_path;
    log_opts.motor_ids = motor_ids;
    log_opts.motor_hz = opts_.motor_log_hz;
    log_opts.claw_path = want_claw ? opts_.claw_log_path : std::string();
    log_opts.claw_base_id = static_cast<uint16_t>(claw_config_.base_id);

    auto candidate = std::make_unique<DataLogger>(log_opts, leg_.get());
    std::string err;
    if (!candidate->open(&err)) {
        // 腿臂日志打不开就阻断：跑动作却不知道有没有记录，比不跑更危险。
        if (out_error != nullptr)
            *out_error = err.empty() ? ("腿臂日志打开失败（" + opts_.log_path + "）") : err;
        return false;
    }

    // 手爪 logger 由 DataLogger 持有，但写入仍由 ClawController 的反馈帧回调驱动。
    if (candidate->clawLogger() != nullptr)
        claw_->setLogger(candidate->clawLogger());

    logger_ = std::move(candidate);
    rig_.logger = logger_->jointLogger();
    rig_.claw_logger = logger_->clawLogger();
    logger_->start();
    return true;
}

void SingleLeg::closeLogs() {
    if (claw_ != nullptr)
        claw_->setLogger(nullptr);

    // 先把 rig_ 里的指针摘干净再析构：其它线程（MotorHolder / ClawBeatKeeper）
    // 每拍都会看这两个指针，顺序反了就会有一段悬空窗口。
    rig_.logger = nullptr;
    rig_.claw_logger = nullptr;

    // 先停日志线程再停机：停机过程不再产生有意义的目标值，写进去只会是噪声。
    if (logger_ != nullptr) {
        logger_->stop();
        logger_.reset();
    }
}

void SingleLeg::fillLogRows(const LegTarget& target, const LegFeedback& feedback,
                           const LegTelemetry& telemetry) {
    for (unsigned slot = 1; slot <= 4; ++slot)
        fillRow(&log_rows_[slot - 1], target.at(slot), feedback.at(slot), telemetry.at(slot));
}

// =============================================================================
//  故障与收尾
// =============================================================================
LegFeedback SingleLeg::snapshot() const { return leg_ != nullptr ? leg_->snapshot() : LegFeedback{}; }

bool SingleLeg::faulted(std::string* out_reason) const {
    if (leg_ == nullptr)
        return false;
    return leg_->faulted(out_reason);
}

bool SingleLeg::fatal() const { return rig_.fatal; }

const std::string& SingleLeg::fatalReason() const { return rig_.fatal_reason; }

void SingleLeg::stop(const std::string& reason) {
    if (leg_ != nullptr)
        leg_->stop(reason);
}

void SingleLeg::reportFatal(const std::string& reason) { leg_bringup::markFatal(rig_, reason); }

void SingleLeg::shutdown() {
    if (shut_down_)
        return;
    shut_down_ = true;
    running_ = false;
    claw_traj_ = nullptr;

    // 顺序：先收手爪动作线程（此时保持线程还活着，腿臂不会掉帧），
    // 再停待命保活，最后才停手爪与腿臂。
    stopClawWorker();
    stopHold();

    if (claw_ != nullptr && rig_.claw_open) {
        leg_bringup::stopClawHeld(rig_);
        rig_.claw_open = false;
    }
    closeLogs();
    if (claw_ != nullptr) {
        claw_->close();
        claw_.reset();
    }
    rig_.claw = nullptr;
    rig_.claw_logger = nullptr;
    rig_.logger = nullptr;
    rig_.leg_running = false;

    if (leg_ != nullptr)
        leg_->shutdown();
}

// =============================================================================
//  手爪 worker 线程
// =============================================================================
void SingleLeg::startClawWorker() {
    if (claw_worker_started_)
        return;
    claw_quit_ = false;
    claw_worker_ = std::thread([this] { clawWorkerLoop(); });
    claw_worker_started_ = true;
}

void SingleLeg::stopClawWorker() {
    if (!claw_worker_started_)
        return;
    {
        std::lock_guard<std::mutex> lk(claw_mtx_);
        claw_quit_ = true;
    }
    // 正在跑的动作要立刻掐断，否则 join 最长会等 SEEK_OPEN 的 6 s。
    if (claw_ != nullptr)
        claw_->requestAbort();
    claw_cv_.notify_all();
    if (claw_worker_.joinable())
        claw_worker_.join();
    claw_worker_started_ = false;
}

void SingleLeg::clawWorkerLoop() {
    std::unique_lock<std::mutex> lk(claw_mtx_);
    while (true) {
        claw_cv_.wait(lk, [this] { return claw_quit_ || claw_pending_ != 0; });
        if (claw_quit_) {
            claw_busy_.store(false);
            return;
        }
        const int action = claw_pending_;
        claw_pending_ = 0;
        claw_current_action_ = action;
        lk.unlock();

        const bool ok = performClawAction(action);

        lk.lock();
        claw_last_ok_ = ok;
        claw_current_action_ = 0;
        ++claw_actions_;
        // 清掉没被消费的中断位：动作可能在被 abort 之前就自然结束了，
        // 留着它会把下一次动作在第一拍就打掉。
        if (claw_ != nullptr)
            claw_->clearAbort();
        if (claw_pending_ == 0)
            claw_busy_.store(false);
        claw_done_cv_.notify_all();
    }
}

void SingleLeg::postClawRequest(int action) {
    {
        std::lock_guard<std::mutex> lk(claw_mtx_);
        // claw_busy_ 在主线程置位：这样主环从这一刻起就不再喂心跳，
        // 不存在「worker 刚取走队列、busy 还没置位」的空窗。
        claw_pending_ = action;
        claw_busy_.store(true);
        if (claw_ != nullptr && claw_current_action_ != 0 && claw_current_action_ != action) {
            // 符号翻转：立刻掐断正在跑的那个动作，换向（用户要求的边沿语义）。
            claw_->requestAbort();
        }
    }
    claw_cv_.notify_all();
}

void SingleLeg::waitClawIdle() {
    std::unique_lock<std::mutex> lk(claw_mtx_);
    claw_done_cv_.wait(lk, [this] { return !claw_busy_.load() && claw_pending_ == 0; });
}

void SingleLeg::pollClawEdge(double trajectory_time_s) {
    if (claw_traj_ == nullptr || claw_ == nullptr || !rig_.claw_open)
        return;
    const int code = claw_traj_->sample(trajectory_time_s);
    if (code == last_claw_code_)
        return;
    last_claw_code_ = code;
    // 0 只是「待命」：不打断任何正在进行的动作。
    if (code == 0)
        return;
    postClawRequest(code);
}

bool SingleLeg::performClawAction(int action) {
    if (claw_ == nullptr || !rig_.claw_open)
        return false;
    const bool do_grip = action < 0;
    const char* what = do_grip ? "闭合" : "张开";
    const hands::ClawConfig& cfg = claw_->config();
    const Clock::time_point t0 = Clock::now();

    // 残留故障先清掉（上一次夹紧后霍尔抖动可能已把固件打成 FAULT）。
    // 这里刻意用不持有保持帧的 clawRefresh：腿臂由待命线程或调用方的 tick() 供帧，
    // 再起一条 MotorHoldScope 会和主环抢同一条腿。
    leg_bringup::clawRefresh(rig_, 0.2);
    if (rig_.fatal)
        return false;
    const auto* status = claw_->lastStatus();
    if (status != nullptr && status->state == proto::State::Fault) {
        cli::note("检测到 FAULT 态，先清故障 ...");
        std::string e;
        bool cleared = false;
        try {
            cleared = claw_->clearFault(&e);
        } catch (const std::exception& ex) {
            e = ex.what();
        }
        if (!cleared) {
            cli::note("✗ 清故障失败：%s", e.c_str());
            leg_bringup::printClearFaultHints();
            return false;
        }
        leg_bringup::clawRefresh(rig_, 0.3);
        if (rig_.fatal)
            return false;
    }

    bool ok = false;
    std::string e;
    try {
        std::string ignored;
        claw_->stop(&ignored);
        claw_->settle(cfg.direction_settle_s);
        if (do_grip) {
            ok = claw_->grip(true, &e);
        } else {
            ok = claw_->seekOpen(pc::kAllMotorMask, true, &e, cfg.seek_timeout_ms / 1000.0 + 1.0);
        }
    } catch (const std::exception& ex) {
        // ClawAbort 也走这里：换向 / 收尾时被打断属于正常路径。
        ok = false;
        e = ex.what();
    }
    const double spent = std::chrono::duration<double>(Clock::now() - t0).count();
    // 动作结束后补采一小段，让手爪 CSV 里留下落定后的状态
    try {
        std::string ignored;
        claw_->monitor(0.4, logger_ != nullptr ? logger_->clawLogger() : nullptr, &ignored);
    } catch (const std::exception&) {
    }

    if (ok) {
        std::printf("\n  ✓ 手爪%s完成（耗时 %.2f s）\n", what, spent);
    } else {
        std::printf("\n  ✗ 手爪%s失败/被中断（耗时 %.2f s）：%s\n", what, spent, e.c_str());
        if (spent >= 0.3)
            leg_bringup::printClearFaultHints();
    }
    leg_bringup::printClawStatus(rig_);
    return ok && !rig_.fatal;
}

void SingleLeg::abortClawActionAndStop() {
    if (claw_ == nullptr || !rig_.claw_open)
        return;
    if (claw_worker_started_) {
        if (claw_busy_.load()) {
            claw_->requestAbort();
            waitClawIdle();
        }
    }
    std::string ignored;
    try {
        claw_->stop(&ignored);
    } catch (const std::exception&) {
    }
}

} // namespace legs_single