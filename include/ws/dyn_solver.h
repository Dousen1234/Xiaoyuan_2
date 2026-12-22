// =============================================================================
//  dyn_solver.h —— 动力学求解器（方案 v3.0 第 5 章，纯力矩口径）
//
//  输入：GaitOut（足端目标）+ 上一拍 State（避免同拍代数环）
//  内部：解析 IK → q_ref/v_ref → 误差治理器 → PID(kp,kd,ki) + τ_ff
//  输出：DynOut{ tau_cmd[8]（关节端 N·m）, hold_request }
//
//  q_ref/kp/kd/积分状态不出接口。惯量前馈待辨识，先 0（方案 R5）。
// =============================================================================
#pragma once

#include "ws/config.h"
#include "ws/types.h"

namespace ws {

class RigidBodyModel;

class DynSolver {
public:
    void configure(const AppConfig& cfg);
    /// URDF 动力学模型（cfg.dyn_urdf 时必须先 set 且 valid，否则 configure
    /// 抛异常）。main 在 configure 前 load 并注入；模型生命周期由调用方保证。
    void setRigidModel(RigidBodyModel* rm) { rigid_ = rm; }

    /// 每周期第⑤⑥步。s 必须是上一拍状态。
    DynOut step(const GaitOut& g, const State& s, double dt);

    // 观测口（非实时读取，日志用）
    double qRef(int i) const { return q_ref_[i]; }
    double integ(int i) const { return integ_[i]; }
    double error(int i) const { return q_ref_[i] - last_qfb_[i]; }
    bool saturated(int i) const { return saturated_[i]; }
    bool ikOk() const { return ik_ok_; }

private:
    /// 摩擦前馈（latch 死区保持）；经验重力项由 gravity_term 决定。
    double feedforward(int i, double q_ref, double v_ref, double e,
                       double gravity_term);

    const JointConfig* jc_[kNumJoints] = {};
    LegGeometry geom_{};
    GaitConfig gait_{};
    bool dyn_urdf_ = false;
    RigidBodyModel* rigid_ = nullptr;
    double grav_ref_[kNumJoints] = {};  ///< URDF g(q_ref)（每拍两遍循环）

    double q_ref_[kNumJoints] = {};
    double v_ref_[kNumJoints] = {};
    double last_qfb_[kNumJoints] = {};
    double integ_[kNumJoints] = {};
    double latch_sign_[kNumJoints] = {};
    double prev_motor_q_[kNumJoints] = {};
    double prev_joint_q_[kNumJoints] = {};
    int clip_streak_[kNumJoints] = {};
    bool saturated_[kNumJoints] = {};
    bool initialized_ = false;
    bool ik_ok_ = true;
};

} // namespace ws