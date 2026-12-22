// =============================================================================
//  gait_solver.h —— 步态计算求解器（方案 v3.0 第 4 章）
//
//  职责：读上一拍 State → 周期边界 drain 任务 → 相位推进 → 支撑/摆动判定
//        → 足端目标/速度（闭式）→ 手爪指令（先夹后松）→ GaitOut。
//  相位以时间推进为主，反馈只作守卫（夹持确认 / hold_request）。
//  任务只在周期边界生效；Freeze/Stop 可任意拍切断（安全优先）。
// =============================================================================
#pragma once

#include "ws/config.h"
#include "ws/types.h"

namespace ws {

class GaitSolver {
public:
    void configure(const GaitConfig& cfg, const LegGeometry& geom);

    /// 任务入口（非实时线程调用，SPSC 无锁）。
    bool pushTask(const TaskCommand& cmd) { return queue_.push(cmd); }

    /// 每周期第②③④步。prev_dyn 为上一拍 DynSolver 输出（hold_request）。
    GaitOut step(const State& s, const DynOut& prev_dyn, double dt);

    TaskId task() const { return task_; }
    double cycleTime() const { return t_cycle_; }
    int completedCycles() const { return cycles_done_; }
    /// EMA 自标定观测（0=尚无实测；日志/监控用，不参与控制）
    double gripEmaClose() const { return ema_close_s_; }
    double gripEmaOpen() const { return ema_open_s_; }

private:
    void applyTask(TaskId t, const State& s);
    void beginWalk(const State& s);
    Vec3 nominalFoot(int leg, double t_leg, Vec3& vel) const;
    bool gripGuardOk(const State& s, double t_next) const;
    /// B 相位偏移：由起动种子反解（inchworm 用 −y 投影，旧路径用 x）。
    double phaseOffsetB() const;

    GaitConfig cfg_{};
    LegGeometry geom_{};
    SpscTaskQueue queue_;

    TaskId task_ = TaskId::Idle;
    TaskId pending_task_ = TaskId::Idle;
    bool has_pending_ = false;

    double t_cycle_ = 0.0;        ///< [0,Tc) A 腿基准
    int cycles_done_ = 0;
    bool phase_frozen_ = false;

    // 起动定相（首有效反馈拍重定 blend 起点 / B 相位种子）
    bool seeded_ = false;
    Vec3 walk_seed_[kNumLegs];

    // 软起动（任务切换五次多项式）
    bool blending_ = false;
    double blend_t_ = 0.0;
    Vec3 blend_from_[kNumLegs];

    // Idle/Freeze 保持位形（足端）
    Vec3 hold_foot_[kNumLegs];
    bool hold_captured_ = false;
    double hold_release_t_ = 0.0;   ///< hold 消失后的解冻等待计时

    // 上一拍输出（冻结时保持）
    GaitOut last_{};

    // ── grip_hold 手爪替身保持窗（URDF 尺蠖路径）──
    // 任一腿进入飞行相两端窗（[Tfix,Tfix+half) 松开 / [Tc−half,Tc) 重夹）
    // 时全局冻结相位 half=Thand/2（全关节保持，用户指定的模拟方式），
    // 计时到点放行；每窗每周期只消费一次。后端按 support 边沿切锚。
    // 名义相位时序不变（峰速等锁定参数保持），墙钟周期 Tc+4·half。
    bool hand_active_ = false;
    double hand_timer_ = 0.0;
    bool hand_done_[kNumLegs][2] = {};  ///< [leg][open=0/close=1] 周期内已消费

    // ── 手爪时长 EMA 在线自标定（阶段 1a，乐观模式启用）──
    double ema_close_s_ = 0.0;      ///< 0=未初始化（首次实测直接采纳）
    double ema_open_s_ = 0.0;
    double ema_last_done_[kNumLegs][2] = {};  ///< 去重：同一次完成只采一次
    bool drift_warned_[kNumLegs][2] = {};   ///< [leg][close=0/open=1] 单次锁存
};

} // namespace ws