// =============================================================================
//  mujoco_backend.h —— MuJoCo 后端（--backend mujoco）
//
//  被控对象：models/walker_simple.xml（tools/gen_mjcf.py 生成）。
//    · MuJoCo 积分负载侧真多体动力学（armature=0.15 等效惯量 + damping=ff_b
//      + frictionloss=Fc_eff），经验重力 A·cosq+B·sinq+C（ff×1.05）由
//      qfrc_applied 每子步注入 —— 与 SimBackend 对象完全同口径（calibrated）。
//    · 齿隙（P 关节）：MuJoCo 无内置传动死区 → 混合模型。空程子步内电机侧
//      （Jm=0.25J, bm=0.2b）按 SimBackend 同款隐式欧拉独立积分；啮合时把
//      电机侧惯量/粘性临时并入 MJCF（dof_armature/dof_damping），负载侧由
//      MuJoCo 积分；撞齿用完全非弹性动量合并（写回 qvel）。
//    · 反馈链路 / MPT 采样保持+滤波 / 手爪时序：与 SimBackend 同口径复刻
//      （fb_delay 8ms 延迟队列、enc 200Hz、换向静默 0.35s+执行 0.3s）。
//    · 浮动基座（方案 B）：base_x slide 关节沿导轨方向；手爪夹持反推机身。
//      start 把两腿名义足端中点居中定 base_x 初值（导轨行程有限）。
//    · 手爪夹持：connect 等式约束（仅位置）。Closed 确认时把 mocap 锚移到
//      当前末端世界位置再激活 —— 夹在哪锚在哪（之后钉死）；Open 确认时解除。
//
//  三模块（GaitSolver/DynSolver/MitCtl）零改动：本类只实现 Backend 接口，
//  经 MitCtl::injectBackend 注入。
// =============================================================================
#pragma once

#include <deque>
#include <string>

#include "ws/mit_ctl.h"

struct mjModel_;
struct mjData_;

namespace ws {

class MujocoBackend : public Backend {
public:
    explicit MujocoBackend(const AppConfig& cfg);
    ~MujocoBackend() override;
    bool start(std::string& err) override;
    void exchange(const double motor_tau[kNumJoints],
                  const GripCmd grip[kNumLegs], double dt) override;
    void fillRaw(State& s) override;
    void stop() override;

    /// grip_hold 手爪替身（cfg.gait.grip_hold）：main 每拍在 mit.apply
    /// 之后传入 GaitOut.support。true→false 边沿解锚（张开完成）、
    /// false→true 边沿夹在哪锚在哪（重夹完成），上报 Closed/Open+verified。
    /// 非 grip_hold 模式调用无效果。
    void setSupport(const bool support[kNumLegs]);

    /// 真值观测（viewer/日志用，不走反馈链路）
    double trueQ(int i) const;
    double trueV(int i) const;
    double baseX() const;               ///< 机身沿导轨位移（m，真值）
    double baseV() const;
    double simTime() const { return t_; }
    mjModel_* model() const { return m_; }
    mjData_* data() const { return d_; }

private:
    struct DelayedSample {
        double t;
        double motor_q, motor_v, current_a, coil, board, bus_v;
        double enc_q;
        bool valid;
    };

    void pushFeedback(int i);
    void stepGrip(int leg, GripCmd cmd, double dt);
    void encoderFilter(int i, double q_new, double dt_enc);
    void applyGripAnchor(int leg, bool closed);

    const AppConfig& cfg_;
    SimConfig sim_;                     ///< 对象侧副本（手爪时序适配，见 start）
    mjModel_* m_ = nullptr;
    mjData_* d_ = nullptr;
    double t_ = 0.0;

    int baseadr_ = -1;                  ///< base_x qpos 地址（浮动基座）
    int basedof_ = -1;
    int dofadr_[kNumJoints] = {};
    int actid_[kNumJoints] = {};
    int eqid_[kNumLegs] = {};
    int mocapid_[kNumLegs] = {};
    int tipsite_[kNumLegs] = {};
    double arm_base_[kNumJoints] = {};   ///< XML 基础 armature（=J）
    double damp_base_[kNumJoints] = {};  ///< XML 基础 damping（=b）
    bool engaged_prev_[kNumJoints] = {}; ///< 上一子步啮合态（恢复用）

    // 电机侧状态（折算到关节端刻度；空程时独立于 MuJoCo 负载侧）
    double motor_q_[kNumJoints] = {};
    double motor_v_[kNumJoints] = {};
    double last_current_[kNumJoints] = {};

    // 反馈延迟队列
    std::deque<DelayedSample> delay_[kNumJoints];
    DelayedSample latest_[kNumJoints] = {};
    bool has_latest_[kNumJoints] = {};
    double last_fb_t_[kNumJoints] = {};

    // MPT 采样保持 + 滤波（P 关节）
    double enc_last_sample_t_[kNumJoints] = {};
    double enc_held_q_[kNumJoints] = {};
    double enc_prev_q_[kNumJoints] = {};
    double enc_prev_diff_[kNumJoints] = {};
    double enc_vel_[kNumJoints] = {};
    bool enc_init_[kNumJoints] = {};
    bool enc_valid_[kNumJoints] = {};

    // 手爪时序状态机（与 SimBackend 同口径：乐观相位 + 物理真值两层）
    struct GripSim {
        GripPhase phase = GripPhase::Open;
        GripCmd active = GripCmd::Hold;
        double timer = 0.0;
        bool settling = false;
        GripCmd last_dir = GripCmd::Hold;
        double confirm_t = 0.0;
        GripPhase phys = GripPhase::Open;
        double phys_timer = 0.0;
        bool phys_settling = false;
        double motion_start = -1.0;
        double cmd_start = -1.0;
        double verify_delay = 0.0;
        bool verified = true;
        double measured = -1.0;
        bool stale = false;
    } grip_[kNumLegs];

    bool started_ = false;

    // grip_hold 替身边沿检测
    bool support_prev_[kNumLegs] = {true, true};
    bool support_seen_ = false;
};

std::unique_ptr<Backend> makeMujocoBackend(const AppConfig& cfg);

} // namespace ws