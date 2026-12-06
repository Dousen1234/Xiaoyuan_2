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

class DynSolver {
public:
    void configure(const AppConfig& cfg);

    /// 每周期第⑤⑥步。s 必须是上一拍状态。
    DynOut step(const GaitOut& g, const State& s, double dt);

    // 观测口（非实时读取，日志用）
    double qRef(int i) const { return q_ref_[i]; }
    double integ(int i) const { return integ_[i]; }
    double error(int i) const { return q_ref_[i] - last_qfb_[i]; }
    bool saturated(int i) const { return saturated_[i]; }
    bool ikOk() const { return ik_ok_; }

private:
    double feedforward(int i, double q_ref, double v_ref, double e);

    const JointConfig* jc_[kNumJoints] = {};
    LegGeometry geom_{};
    GaitConfig gait_{};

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