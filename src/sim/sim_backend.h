// =============================================================================
//  sim_backend.h —— 仿真后端（默认后端）
//
//  被控对象（每关节，关节端）：J·q̈ = τ_joint − b·q̇ − Fc·sign(q̇) − τ_g(q)
//  齿隙：P 关节电机端与关节端之间死区半宽 backlash_rad（换算到关节端）。
//  反馈链路：请求-应答（发帧才有反馈）+ fb_delay 延迟队列 +
//            MPT 200Hz 采样保持 + 编码器差分/中值/IIR（复刻 encoderLoop）。
//  手爪：0.35s 换向静默 + 0.3s 执行的时序模型（GripState 状态机）。
//  积分器：半隐式欧拉，子步 1ms（200Hz 控制拍内 5 子步）。
// =============================================================================
#pragma once

#include <deque>
#include <string>

#include "ws/mit_ctl.h"

namespace ws {

class SimBackend : public Backend {
public:
    explicit SimBackend(const AppConfig& cfg);
    bool start(std::string& err) override;
    void exchange(const double motor_tau[kNumJoints],
                  const GripCmd grip[kNumLegs], double dt) override;
    void fillRaw(State& s) override;
    void stop() override;

    /// 真值观测（测试/日志用，不走反馈链路）
    double trueQ(int i) const { return q_[i]; }
    double trueV(int i) const { return v_[i]; }
    double simTime() const { return t_; }

private:
    struct DelayedSample {
        double t;
        double motor_q, motor_v, current_a, coil, board, bus_v;
        double enc_q;       ///< 关节端角度（含齿隙死区后的输出）
        bool valid;
    };

    void integrate(double tau_motor, int i, double h);
    void pushFeedback(int i);
    void stepGrip(int leg, GripCmd cmd, double dt);
    void encoderFilter(int i, double q_new, double dt_enc);

    const AppConfig& cfg_;
    double t_ = 0.0;

    // 对象真值（关节端）
    double q_[kNumJoints] = {};        ///< 关节端角（负载侧）
    double v_[kNumJoints] = {};
    double motor_q_[kNumJoints] = {};  ///< 电机端角（折算到关节端刻度：θm/R）
    double motor_v_[kNumJoints] = {};  ///< 电机侧速度（同刻度；空程时独立）
    double last_current_[kNumJoints] = {};  ///< 最近命令对应的电流（反馈帧内容）

    // 反馈延迟队列（每关节）
    std::deque<DelayedSample> delay_[kNumJoints];
    DelayedSample latest_[kNumJoints];
    bool has_latest_[kNumJoints] = {};
    double last_fb_t_[kNumJoints] = {};

    // MPT 采样保持 + 滤波状态（P 关节）
    double enc_last_sample_t_[kNumJoints] = {};
    double enc_held_q_[kNumJoints] = {};
    double enc_prev_q_[kNumJoints] = {};
    double enc_prev_diff_[kNumJoints] = {};
    double enc_vel_[kNumJoints] = {};
    bool enc_init_[kNumJoints] = {};
    bool enc_valid_[kNumJoints] = {};

    // 手爪时序状态机（乐观相位 + 物理真值两层）
    struct GripSim {
        GripPhase phase = GripPhase::Open;  ///< 上报相位（乐观模式=计时预测）
        GripCmd active = GripCmd::Hold;
        double timer = 0.0;
        bool settling = false;
        GripCmd last_dir = GripCmd::Hold;   ///< 上次动作方向（判换向）
        double confirm_t = 0.0;
        // 物理真值层（对象模型，旧模式下与上报层同步推进）
        GripPhase phys = GripPhase::Open;   ///< 机构真实状态
        double phys_timer = 0.0;            ///< 真实计时（含 time_scale 注入）
        bool phys_settling = false;
        double motion_start = -1.0;         ///< 静默结束、机构开始运动
        double cmd_start = -1.0;            ///< 本次动作指令时刻（stale 锚）
        double verify_delay = 0.0;          ///< 证据延迟余量（霍尔判定时间）
        bool verified = true;
        double measured = -1.0;             ///< 最近实测动作时长（不含静默）
        bool stale = false;                 ///< 乐观超时未确认 → Fault
    } grip_[kNumLegs];

    bool started_ = false;
};

} // namespace ws