// =============================================================================
//  mit_ctl.h —— 电机控制律（方案 v3.0 第 3/5 章）
//
//  职责：安全门 → τ_motor = clamp(sign·τ_cmd/R, ±T_clamp) →
//        PT 帧 (kp=0,kd=0,desPos=0,desSpeed=0,desTorque=τ_motor) ×8 →
//        反馈解码/分流（P=MPT 关节端；Y=电机 sign 换算）→ State。
//
//  后端可切换：Sim（数值积分被控对象+齿隙+延迟）/ Real（CAN+RS485+手爪）。
//  与现有 torqueStep 的差异（按方案实现）：发送侧力矩超限是「钳位」而非
//  fault 停机；反馈侧超限（电流/力矩/速度）与温度/超时仍是 fault。
// =============================================================================
#pragma once

#include <memory>
#include <string>

#include "ws/config.h"
#include "ws/types.h"

namespace ws {

/// 每关节安全事件位（日志/诊断）
enum GateFlag : uint32_t {
    kGateOk          = 0,
    kGateLimit       = 1u << 0,   ///< 限位（3° 预检余量）
    kGateSpeed       = 1u << 1,   ///< 电机端速度硬门 9 rad/s
    kGateCurrent     = 1u << 2,   ///< 反馈电流门 1.5/2.0 A
    kGateTorque      = 1u << 3,   ///< 反馈力矩门 3.5/14.4 N·m
    kGateTempDerate  = 1u << 4,   ///< 线圈≥70 / 板温≥75 降额
    kGateTempHold    = 1u << 5,   ///< ≥85 HOLD
    kGateFbTimeout   = 1u << 6,   ///< 反馈超时
    kGateTrackError  = 1u << 7,   ///< 10° 跟踪误差故障门（最后一级）
    kGateClamped     = 1u << 8,   ///< 力矩钳位发生（非故障）
    kGateNonFinite   = 1u << 9,
};

struct MitStatus {
    uint32_t gates[kNumJoints] = {};
    double tau_motor_sent[kNumJoints] = {};
    bool fault = false;
    std::string fault_reason;       ///< 仅故障时写（非实时路径读取）
    int overruns = 0;
};

/// 后端抽象：一拍的「发送 8 关节力矩 + 手爪指令 → 收反馈」
class Backend {
public:
    virtual ~Backend() = default;
    /// 启动（打开设备/初始化对象/使能电机）。失败返回 false 并写 err。
    virtual bool start(std::string& err) = 0;
    /// 每拍执行：motor_tau[8]（已钳位的电机端力矩）+ grip 指令 → 更新内部反馈。
    virtual void exchange(const double motor_tau[kNumJoints],
                          const GripCmd grip[kNumLegs], double dt) = 0;
    /// 填充关节端状态（反馈分流在 MitCtl 做，这里给原始电机端+编码器端）。
    virtual void fillRaw(State& s) = 0;
    /// 停机（零力矩+抱闸/清理）。
    virtual void stop() = 0;
};

std::unique_ptr<Backend> makeSimBackend(const AppConfig& cfg);
std::unique_ptr<Backend> makeRealBackend(const AppConfig& cfg);
std::unique_ptr<Backend> makeMujocoBackend(const AppConfig& cfg);

class MitCtl {
public:
    void configure(const AppConfig& cfg);
    bool start(std::string& err);

    /// 每周期第①步：从后端取上一拍反馈 → State（含分流/滤波/年龄）。
    State readState(double t_now);

    /// 每周期第⑦⑧步：安全门 → 换算钳位 → PT 帧发送（经后端）。
    MitStatus apply(const DynOut& dyn, const GaitOut& g, const State& s,
                    double t_now, double dt);

    void stop();
    bool faulted() const { return fault_; }
    const std::string& faultReason() const { return reason_; }

    /// 观测口：返回当前后端（viewer/诊断用；不改控制路径）
    Backend* backend() const { return backend_.get(); }

private:
    double y_vel_filt_[kNumJoints] = {};
    bool y_vel_init_[kNumJoints] = {};
    uint32_t temp_derate_streak_ = 0;
    bool fault_ = false;
    std::string reason_;
    const JointConfig* jc_[kNumJoints] = {};
    double dt_ = 0.005;
    std::unique_ptr<Backend> backend_;
    const AppConfig* cfg_ = nullptr;
};

} // namespace ws