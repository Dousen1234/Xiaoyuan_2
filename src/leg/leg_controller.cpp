#include "leg_controller.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace legs_single {
namespace {

constexpr double kPi = 3.14159265358979323846;

unsigned requireSlot(unsigned slot) {
    if (slot < 1 || slot > 4)
        throw std::out_of_range("关节槽位必须是 1..4，收到 " + std::to_string(slot));
    return slot - 1;
}

// 槽位与关节的对应关系由机械结构固定，不接受配置：1=Y1、2=P1、3=P2、4=Y2。
const char* localJointName(unsigned slot) {
    switch (slot) {
    case 1: return "Y1";
    case 2: return "P1";
    case 3: return "P2";
    case 4: return "Y2";
    default: return "";
    }
}

} // namespace

JointTarget& LegTarget::at(unsigned slot) {
    return joints[requireSlot(slot)];
}
const JointTarget& LegTarget::at(unsigned slot) const {
    return joints[requireSlot(slot)];
}

JointFeedback& LegFeedback::at(unsigned slot) {
    return joints[requireSlot(slot)];
}
const JointFeedback& LegFeedback::at(unsigned slot) const {
    return joints[requireSlot(slot)];
}

JointTelemetry& LegTelemetry::at(unsigned slot) {
    return joints[requireSlot(slot)];
}
const JointTelemetry& LegTelemetry::at(unsigned slot) const {
    return joints[requireSlot(slot)];
}

LegController::LegController(const LegParams& params, int bitrate)
    : params_(params), bus_(params.can_interface, bitrate) {
    params_.validate();
    for (const JointParams& joint_params : params_.joints) {
        const unsigned slot = joint_params.joint_slot;
        joints_[slot - 1] = std::make_unique<JointController>(joint_params, bus_);
        bus_.attachJoint(joint_params.motor_id, taihu::mitModel(joint_params.motor_model));
    }
}

LegController::~LegController() {
    shutdown();
}

std::vector<std::string> LegController::jointNames() const {
    std::vector<std::string> names;
    names.reserve(params_.joints.size());
    for (const JointParams& joint_params : params_.joints)
        names.push_back(joint_params.name);
    return names;
}

JointController* LegController::joint(unsigned slot) {
    if (slot < 1 || slot > 4)
        return nullptr;
    return joints_[slot - 1].get();
}

const JointController* LegController::joint(unsigned slot) const {
    if (slot < 1 || slot > 4)
        return nullptr;
    return joints_[slot - 1].get();
}

unsigned LegController::slotOf(const std::string& joint_name) const {
    for (const JointParams& joint_params : params_.joints) {
        // 槽位 1..4 的局部名固定为 Y1 / P1 / P2 / Y2
        const char* local = localJointName(joint_params.joint_slot);
        if (joint_params.name == joint_name || local == joint_name ||
            std::to_string(joint_params.joint_slot) == joint_name)
            return joint_params.joint_slot;
    }
    return 0;
}

void LegController::setSharedRs485Port(SharedRs485Port* shared) {
    for (auto& joint : joints_) {
        if (joint)
            joint->setSharedRs485Port(shared);
    }
}

void LegController::PrepareOptions::setStartPositions(const std::vector<double>& positions) {
    start_position_rad.fill(0.0);
    for (std::size_t i = 0; i < 4 && i < positions.size(); ++i)
        start_position_rad[i] = positions[i];
}

bool LegController::selfCheck(const PrepareOptions& options, std::string* out_error) {
    try {
        bus_.start();
    } catch (const std::exception& e) {
        if (out_error)
            *out_error = std::string("腿 ") + params_.name + "：" + e.what();
        return false;
    }

    probe_enabled_ = options.enable_probe;

    // 把「失败关节之前」那些关节的清错报告拼成一段文本。
    // 关节层不打印，而逐关节 fail-fast 会把失败关节之后的兄弟关节直接跳过 ——
    // 一旦 B1 先挂，B2/B3/B4 的清错根本不会执行，现场只能看到一个关节的信息。
    // 失败关节自己的报告已经拼在 selfCheck() 的 out_error 里了，
    // 所以这里从 skip_slot 之前截断，避免同一段报告在终端上出现两次。
    auto collectClearReports = [this](unsigned skip_slot) {
        std::string text;
        for (unsigned slot = 1; slot < skip_slot && slot <= 4; ++slot) {
            const JointController* joint = joints_[slot - 1].get();
            if (!joint || joint->clearReport().empty())
                continue;
            text += "\n── 关节 ";
            text += joint->name();
            text += " 开机清错（0x0B）──\n";
            text += joint->clearReport();
        }
        return text;
    };

    for (unsigned slot = 1; slot <= 4; ++slot) {
        JointController* joint = joints_[slot - 1].get();
        if (!joint)
            continue;
        std::string error;
        if (!joint->selfCheck(options.start_position_rad[slot - 1], options.zero_encoder,
                              options.enable_probe, &error)) {
            // 任一关节失败即整腿回滚，不留半开状态。
            stop(error);
            shutdown();
            if (out_error)
                *out_error = error + collectClearReports(slot);
            return false;
        }
    }
    return true;
}

bool LegController::releaseBrake(std::string* out_error, bool skip_unlock) {
    for (unsigned slot = 1; slot <= 4; ++slot) {
        JointController* joint = joints_[slot - 1].get();
        if (!joint)
            continue;
        std::string error;
        if (!joint->releaseBrake(&error, skip_unlock)) {
            stop(error);
            shutdown();
            if (out_error)
                *out_error = error;
            return false;
        }

        // 解抱闸后立刻做一次出力探针，而不是等到 [4/5] 上电再等 [3/5] 跑完整条轨迹。
        // 0x1C 是「让驱动器从位置保持切到力矩可控」的那一刀，切失败了驱动器会
        // 收帧、回帧、但输出级不出电流。这里当场判死，避免带着锁死的抱闸去走轨迹。
        if (!verifyTorqueChannel(*joint, &error)) {
            stop(error);
            shutdown();
            if (out_error)
                *out_error = error;
            return false;
        }
    }
    return true;
}

bool LegController::verifyTorqueChannel(JointController& joint, std::string* out_error) {
    // 没有开探针就无从判断，只能放行（由 energize() 的探针兜底）。
    if (!probe_enabled_)
        return true;

    const JointController::ProbeResult probe = joint.probeTorqueChannel();
    if (probe.alive)
        return true;

    std::ostringstream msg;
    msg << "关节 " << joint.params().name << "：驱动器不出力。MIT 力矩帧 "
        << joint.params().probe_motor_torque_nm << " Nm 未产生可分辨的电流增量"
        << "（基线 " << probe.base_mean_a << " A → 探针 " << probe.probe_mean_a
        << " A，Δ=" << probe.delta_a << " A，门限=" << probe.threshold_a
        << " A，预期约 " << probe.expected_a << " A）。";
    if (joint.probeBeforeAlive())
        msg << "解抱闸前同一力矩有电流、解抱闸后没有，说明 0x1C 电流=0 把驱动器"
               "切出了力矩可控状态。请确认驱动器固件版本、或改用 --skip-unlock 对照。";
    else
        msg << "解抱闸前后都无电流，请查母线电压、急停回路、抱闸是否卡死。";

    if (out_error)
        *out_error = msg.str();
    return false;
}

bool LegController::planHoming(std::string* out_error) {
    for (unsigned slot = 1; slot <= 4; ++slot) {
        JointController* joint = joints_[slot - 1].get();
        if (!joint)
            continue;
        std::string error;
        if (!joint->planHoming(&error)) {
            // 有一个关节拒绝了回 0（通常是当前位置已越界），整腿都不能动。
            stop(error);
            shutdown();
            if (out_error)
                *out_error = error;
            return false;
        }
    }
    return true;
}

double LegController::homingDuration() const {
    double longest = 0.0;
    for (const auto& joint : joints_) {
        if (!joint)
            continue;
        if (joint->homingDuration() > longest)
            longest = joint->homingDuration();
    }
    return longest;
}

bool LegController::returnToZero(const HomingProgressCallback& progress,
                                 std::string* out_error) {
    auto fail = [&](const std::string& message) {
        stop(message);
        shutdown();
        if (out_error)
            *out_error = message;
        return false;
    };

    // 规划必须是调用者先做好的显式动作：它是纯只读的（只读当前角、算时长），
    // 主程序可以把它放在人工确认之前，先把「要转多少度、大概多久」摆给人看。
    for (const auto& joint : joints_) {
        if (joint && !joint->homingPlanned())
            return fail("腿 " + params_.name + " 的关节 " + joint->name() +
                        " 尚未规划回 0 位，请先调 planHoming()");
    }

    const double duration_s = homingDuration();
    // 用本腿里最慢的关节做统一时间轴：走得快的关节提前停在 0 位等它，
    // 保证 4 个关节同时到位、同时收尾，不会出现「有的还在动、有的已静止」。
    if (duration_s <= 0.0)
        return fail("腿 " + params_.name + "：回 0 位时长规划为 0，拒绝执行");

    // 节拍按参数文档里的 control_hz，与其他所有控制环保持一致。
    double control_hz = 200.0;
    for (const auto& joint : joints_) {
        if (joint) {
            control_hz = joint->params().control_hz;
            break;
        }
    }
    if (control_hz <= 0.0)
        control_hz = 200.0;
    const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / control_hz));

    // ★ 反馈流预热必须放在计时基准 begin 之前：预热可能要几百毫秒，若放在 begin
    //   之后，这段耗时会被算进 elapsed_s，第一拍就跳过整段五次多项式轨迹。
    {
        std::string error;
        if (!warmUpFeedbackStream(&error))
            return fail("腿 " + params_.name + "：回 0 位前反馈流预热失败：" + error);
    }

    auto begin = std::chrono::steady_clock::now();
    auto previous = begin;
    auto next_tick = begin;
    // 各关节自己的规划时长不同（行程不同），进度必须各算各的，
    // 否则行程短的关节会在终端上「卡在 60% 然后瞬间跳 100%」。
    std::array<double, 4> joint_duration_s{};
    for (unsigned slot = 1; slot <= 4; ++slot) {
        const JointController* joint = joints_[slot - 1].get();
        if (joint)
            joint_duration_s[slot - 1] = joint->homingDuration();
    }
    std::array<double, 4> joint_progress{};
    auto updateProgress = [&](double elapsed_s) {
        for (unsigned slot = 1; slot <= 4; ++slot) {
            if (joint_duration_s[slot - 1] <= 0.0)
                continue;
            joint_progress[slot - 1] =
                std::min(1.0, elapsed_s / joint_duration_s[slot - 1]);
        }
    };

    for (;;) {
        next_tick += period;
        std::this_thread::sleep_until(next_tick);
        const auto now = std::chrono::steady_clock::now();
        // 落后超过 5 个周期说明线程被抢占过，重新对齐节拍而不是补跑。
        if (next_tick + period * 5 < now)
            next_tick = now;

        const double loop_dt = std::chrono::duration<double>(now - previous).count();
        previous = now;
        const double elapsed_s = std::chrono::duration<double>(now - begin).count();

        bool all_ok = true;
        for (unsigned slot = 1; slot <= 4; ++slot) {
            JointController* joint = joints_[slot - 1].get();
            if (!joint)
                continue;
            JointFeedback joint_feedback{};
            if (!joint->homingStep(elapsed_s, loop_dt, &joint_feedback, nullptr)) {
                all_ok = false;
                break;
            }
        }
        if (!all_ok) {
            for (const auto& joint : joints_) {
                if (joint && joint->state() == JointState::Faulted)
                    return fail("关节 " + joint->name() + " 回 0 位故障：" +
                                joint->faultReason());
            }
            return fail("腿 " + params_.name + "：回 0 位过程中关节中止");
        }

        updateProgress(elapsed_s);
        if (progress)
            progress(elapsed_s, duration_s, joint_progress);

        if (elapsed_s >= duration_s)
            break;
    }

    // 走完整段轨迹后再给一点收敛时间，让残余误差落进容差。
    // 这段时间目标位置固定为 0、目标速度固定为 0，PD 只是把残差压到容差内。
    const double settle_deadline_s = duration_s + 2.0;

    for (;;) {
        bool all_homed = true;
        for (const auto& joint : joints_) {
            if (joint && !joint->homed())
                all_homed = false;
        }
        if (all_homed)
            break;

        next_tick += period;
        std::this_thread::sleep_until(next_tick);
        const auto now = std::chrono::steady_clock::now();
        if (next_tick + period * 5 < now)
            next_tick = now;
        const double loop_dt = std::chrono::duration<double>(now - previous).count();
        previous = now;
        const double elapsed_s = std::chrono::duration<double>(now - begin).count();
        if (elapsed_s > settle_deadline_s) {
            std::ostringstream msg;
            msg << "腿 " << params_.name << "：回 0 位收尾超时（已用 " << elapsed_s << " s）。";
            for (unsigned slot = 1; slot <= 4; ++slot) {
                JointController* joint = joints_[slot - 1].get();
                if (joint && !joint->homed())
                    msg << " 关节 " << joint->name() << " 未进入容差（当前 "
                        << joint->snapshot().position_rad * 180.0 / kPi << "°）。";
            }
            return fail(msg.str());
        }

        for (unsigned slot = 1; slot <= 4; ++slot) {
            JointController* joint = joints_[slot - 1].get();
            if (!joint)
                continue;
            if (!joint->homingStep(elapsed_s, loop_dt, nullptr, nullptr))
                return fail("关节 " + joint->name() + " 回 0 位收尾阶段故障：" +
                            joint->faultReason());
        }
        updateProgress(elapsed_s);
        if (progress)
            progress(elapsed_s, duration_s, joint_progress);
    }

    return true;
}

bool LegController::warmUpFeedbackStream(std::string* out_error) {
    for (unsigned slot = 1; slot <= 4; ++slot) {
        JointController* joint = joints_[slot - 1].get();
        if (!joint)
            continue;
        std::string error;
        if (!joint->warmUpFeedbackStream(&error)) {
            if (out_error)
                *out_error = error;
            return false;
        }
    }
    return true;
}

bool LegController::energize(const PrepareOptions& options, std::string* out_error) {
    {
        std::string error;
        if (!warmUpFeedbackStream(&error)) {
            stop(error);
            shutdown();
            if (out_error)
                *out_error = "上电前反馈流预热失败：" + error;
            return false;
        }
    }
    for (unsigned slot = 1; slot <= 4; ++slot) {
        JointController* joint = joints_[slot - 1].get();
        if (!joint)
            continue;
        std::string error;
        if (!joint->energize(options.start_position_rad[slot - 1], options.enable_probe,
                             &error)) {
            stop(error);
            shutdown();
            if (out_error)
                *out_error = error;
            return false;
        }
    }
    return true;
}

bool LegController::prepare(const PrepareOptions& options, std::string* out_error) {
    if (!selfCheck(options, out_error))
        return false;
    if (!releaseBrake(out_error))
        return false;
    return energize(options, out_error);
}

bool LegController::start(std::string* out_error) {
    for (auto& joint : joints_) {
        if (joint && joint->state() != JointState::Ready) {
            if (out_error)
                *out_error = "腿 " + params_.name + " 的关节 " + joint->name() +
                             " 未就绪（状态 " + jointStateName(joint->state()) + "）";
            return false;
        }
    }
    // 状态检查通过后再预热：给非 Ready 关节发帧没有意义，也不安全。
    {
        std::string error;
        if (!warmUpFeedbackStream(&error)) {
            if (out_error)
                *out_error = "放行前反馈流预热失败：" + error;
            return false;
        }
    }
    for (auto& joint : joints_) {
        if (joint)
            joint->start();
    }
    return true;
}

bool LegController::step(const LegTarget& target, double loop_dt, LegFeedback* feedback,
                         LegTelemetry* telemetry) {
    // 二元重力前馈：P1/P2 的重力矩含 sin(q2+q3)，需要"另一个关节"的角度。
    // 先统一把耦合关节的目标角灌给各关节，再逐关节 step（否则同拍内先算的那个
    // 关节会用到上一拍的耦合角，虽然只差一拍，但没必要引入这个不对称）。
    // 用 target 而不是 feedback：一元项也是用 target 算的，口径必须一致。
    for (unsigned slot = 1; slot <= 4; ++slot) {
        JointController* joint = joints_[slot - 1].get();
        if (!joint)
            continue;
        const int cs = joint->couplingSlot();
        joint->setCouplingPosition((cs >= 1 && cs <= 4) ? target.joints[cs - 1].position_rad : 0.0);
    }

    bool all_ok = true;
    for (unsigned slot = 1; slot <= 4; ++slot) {
        JointController* joint = joints_[slot - 1].get();
        if (!joint)
            continue;
        JointFeedback joint_feedback{};
        JointTelemetry joint_telemetry{};
        const bool ok =
            joint->step(target.joints[slot - 1], loop_dt, &joint_feedback, &joint_telemetry);
        if (feedback)
            feedback->joints[slot - 1] = joint_feedback;
        if (telemetry)
            telemetry->joints[slot - 1] = joint_telemetry;
        if (!ok) {
            all_ok = false;
            // 一个关节保护停机后，整腿必须同停：同一条连杆上其他关节继续出力
            // 会把故障关节当成负载拖拽，既危险也不可复现。
            const std::string reason = joint->faultReason();
            if (telemetry)
                *telemetry = LegTelemetry{};
            stop("关节 " + joint->name() + " 故障：" + reason);
            if (feedback)
                *feedback = snapshot();
            return false;
        }
    }
    return all_ok;
}

LegFeedback LegController::snapshot() const {
    LegFeedback result{};
    for (unsigned slot = 1; slot <= 4; ++slot) {
        const JointController* joint = joints_[slot - 1].get();
        if (joint)
            result.joints[slot - 1] = joint->snapshot();
    }
    return result;
}

bool LegController::faulted(std::string* out_reason) const {
    for (const auto& joint : joints_) {
        if (joint && joint->state() == JointState::Faulted) {
            if (out_reason)
                *out_reason = "关节 " + joint->name() + "：" + joint->faultReason();
            return true;
        }
    }
    return false;
}

void LegController::stop(const std::string& reason) {
    for (auto& joint : joints_) {
        if (joint)
            joint->stop(reason);
    }
}

void LegController::shutdown() {
    for (auto& joint : joints_) {
        if (joint)
            joint->shutdown();
    }
    bus_.stop();
}

} // namespace legs_single