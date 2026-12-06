// =============================================================================
//  types.h —— 三模块接口 POD（方案 v3.0 第 2.2 节）
//
//  State   ：MitCtl 产出，关节端口径（rad, rad/s, N·m）
//  GaitOut ：GaitSolver 产出（相位/角色/足端目标/手爪指令）
//  DynOut  ：DynSolver 产出，对外只有力矩（纯力矩口径）
//
//  全部定长 POD，实时线程内零堆分配；模块间值传递。
//  q_ref/v_ref/kp/kd/积分状态是 DynSolver 内部量，不出接口。
//
//  关节索引（8 关节全局序）：
//    0..3 = A 腿 Y1/P1/P2/Y2（can0 电机 ID 1/2/3/4）
//    4..7 = B 腿 Y1/P1/P2/Y2（can1 电机 ID 1/2/3/4）
// =============================================================================
#pragma once

#include <atomic>
#include <cstdint>

namespace ws {

constexpr int kNumJoints = 8;
constexpr int kJointsPerLeg = 4;
constexpr int kNumLegs = 2;

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kDeg = kPi / 180.0;

struct Vec3 {
    double x = 0.0, y = 0.0, z = 0.0;
};

// ── 手爪 ──────────────────────────────────────────────────────────────────
enum class GripCmd : uint8_t { Hold = 0, Close = 1, Open = 2 };

enum class GripPhase : uint8_t {
    Open = 0,      ///< 已张开（确认）
    Closing = 1,   ///< 闭合动作中（含换向静默）
    Closed = 2,    ///< 已夹持（确认）
    Opening = 3,   ///< 张开动作中（含换向静默）
    Fault = 4,
};

struct GripState {
    GripPhase phase = GripPhase::Open;
    double confirm_time_s = 0.0;   ///< 最近一次"到位"时刻（乐观计时或物理确认）
    bool confirmed = false;        ///< phase 为 Open/Closed（含乐观到位）
    // ── 三层时序（阶段 1a）：乐观切换 + 异步物理校验 ──
    bool verified = false;         ///< 物理证据确认到位（霍尔/固件完成标志）
    GripPhase phys_phase = GripPhase::Open; ///< 机构物理状态（在途判定用）
    double action_start_s = -1.0;  ///< 本次动作指令时刻（实测时长统计用）
    double measured_action_s = -1.0; ///< 最近一次实测动作时长（EMA 自标定输入）
};

// ── 关节端状态（MitCtl → DynSolver/GaitSolver）────────────────────────────
struct State {
    double q[kNumJoints] = {};          ///< 关节角 rad（P: MPT 外编；Y: 电机 sign 换算）
    double v[kNumJoints] = {};          ///< 关节角速度 rad/s（P: 差分+中值+IIR；Y: 换算+低通）
    double tau_fb[kNumJoints] = {};     ///< 电机反馈力矩换算到关节端 N·m
    double motor_q[kNumJoints] = {};    ///< 电机端位置 rad（跨隙判据用）
    double motor_v[kNumJoints] = {};    ///< 电机端速度 rad/s
    double current_a[kNumJoints] = {};  ///< 电机相电流 A
    double coil_temp[kNumJoints] = {};
    double board_temp[kNumJoints] = {};
    double bus_v[kNumJoints] = {};
    uint64_t fb_age_us[kNumJoints] = {};  ///< 位置反馈年龄（P=编码器，Y=电机）
    bool fb_valid[kNumJoints] = {};
    GripState grip[kNumLegs];
    double t_s = 0.0;                   ///< 本状态时间戳（周期起点）
};

// ── 步态输出（GaitSolver → DynSolver）─────────────────────────────────────
enum class Segment : uint8_t {
    DoubleSupport = 0,   ///< 双支撑（重叠窗）
    FixAFlyB = 1,        ///< A 支撑 / B 摆动
    FixBFlyA = 2,        ///< B 支撑 / A 摆动
};

enum class TaskId : uint8_t {
    Idle = 0,        ///< 未启动：保持当前位形
    Walk = 1,        ///< 连续步态
    Freeze = 2,      ///< 冻结相位（停在当前位形，保持夹持）
    Stop = 3,        ///< 平滑收尾后停机
};

struct GaitOut {
    double phase = 0.0;                 ///< [0,1) 周期相位（A 腿基准）
    Segment seg = Segment::DoubleSupport;
    bool support[kNumLegs] = {true, true};   ///< true=支撑（固定相）
    Vec3 foot_target[kNumLegs];         ///< 基座系足端目标 mm
    Vec3 foot_vel[kNumLegs];            ///< 足端目标速度 mm/s（供 v_ref）
    GripCmd grip_cmd[kNumLegs] = {GripCmd::Hold, GripCmd::Hold};
    TaskId task_id = TaskId::Idle;
    bool phase_frozen = false;          ///< hold_request 或守卫未满足时冻结
    double cycle_time_s = 0.0;          ///< 步态周期内时间
};

// ── 动力学输出（DynSolver → MitCtl）───────────────────────────────────────
struct DynOut {
    double tau_cmd[kNumJoints] = {};    ///< 关节端力矩指令 = PID + τ_ff（N·m）
    bool hold_request = false;          ///< 误差治理器要求降级（冻结相位）
};

// ── 无锁 SPSC 任务队列（上位机 → 实时线程，只在周期边界 drain）────────────
struct TaskCommand {
    TaskId task = TaskId::Idle;
    int speed_level = 1;                ///< 1/2/3 = V1/V2/V3（仅 Walk 起点生效）
};

class SpscTaskQueue {
public:
    static constexpr int kCap = 16;     // 2 的幂
    bool push(const TaskCommand& c) {
        const uint32_t w = write_.load(std::memory_order_relaxed);
        if (w - read_.load(std::memory_order_acquire) >= kCap) return false;
        buf_[w & (kCap - 1)] = c;
        write_.store(w + 1, std::memory_order_release);
        return true;
    }
    bool pop(TaskCommand& c) {
        const uint32_t r = read_.load(std::memory_order_relaxed);
        if (r == write_.load(std::memory_order_acquire)) return false;
        c = buf_[r & (kCap - 1)];
        read_.store(r + 1, std::memory_order_release);
        return true;
    }
private:
    TaskCommand buf_[kCap];
    std::atomic<uint32_t> write_{0};
    std::atomic<uint32_t> read_{0};
};

} // namespace ws