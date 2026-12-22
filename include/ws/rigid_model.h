// =============================================================================
//  rigid_model.h —— URDF 刚体动力学模型（Pinocchio，--dyn-model urdf）
//
//  职责：装载用户 URDF（几何/限位为真值，质心/惯量待辨识），提供
//    · gravity(q_ctrl[8], g_out[8])：重力广义力（控制约定，关节端 N·m）
//    · 可选惯量前馈接口（预留，辨识后启用）
//
//  坐标/符号约定（MuJoCo FK 对照已数值验证，残差 <1e-9 mm）：
//    URDF +z = 现实竖直向上（用户确认），重力 (0,0,−9.81)。
//    控制系（gait/kinematics 的"基座系"）：s=−y_ctrl=世界 +x（前进），
//    z_ctrl=−z_urdf（腿伸展方向为正）。共线口径（用户确认）：
//    L4=103.91+129=232.91、D1=70、La=√(L4²+D1²)、ε=atan2(D1,L4)。
//    装载文件 = 控制约定 URDF（gen_mjcf_urdf.py 生成 .ctrl.urdf：
//    B P 轴翻 (0,−1,0)、B Y2 侧偏 +x，与 MJCF qpos 逐轴一致；
//    字面 URDF 的 B 镜像轴 (0,+1,0) 不能直传 q_ctrl）。
//    q_urdf(Y1) = sy1·q_ctrl(Y1)，sy1: A=−1, B=+1；
//    P1/P2 控制值 = ctrl URDF 值（直传）；
//    Y2 控制目标 = −Y1（腕部保持手爪朝向），映射 sy2: A=+1, B=−1。
//    J_M（底盘）全程 0 位（用户要求）。
//
//  实现：Pinocchio 以 dlopen(RTLD_LOCAL) 动态装载（与 MuJoCo 同策略）——
//  cmeel Boost 1.90 与系统 urdfdom 的 Boost 1.83 符号不可全局混布，
//  RTLD_LOCAL 隔离两组 Boost。只经 extern "C" ABI 传 POD，实时路径
//  零堆分配（内部 Eigen 定长/预分配）。未启用/装载失败时 valid()=false，
//  DynSolver 回退经验 ff（调用方决定是否报错）。
// =============================================================================
#pragma once

#include <string>

#include "ws/types.h"

namespace ws {

class RigidBodyModel {
public:
    RigidBodyModel();
    ~RigidBodyModel();
    RigidBodyModel(const RigidBodyModel&) = delete;
    RigidBodyModel& operator=(const RigidBodyModel&) = delete;

    /// 装载 URDF（非实时，启动阶段）。失败返回 false 并填 err。
    bool load(const std::string& urdf_path, std::string& err);
    bool valid() const { return handle_ != nullptr; }

    /// 重力前馈：q_ctrl[8]（rad，控制约定）→ g[8]（N·m，关节端，
    /// 与 PID 输出同号相加即可抵消重力）。实时安全。
    void gravity(const double q_ctrl[kNumJoints], double g_out[kNumJoints]);

    /// 质量矩阵对角+P1P2 耦合（观测/后续惯量前馈用）。实时安全。
    void massDiag(const double q_ctrl[kNumJoints], double m_diag[kNumJoints]);

    void unload();

private:
    void* lib_ = nullptr;      ///< dlopen 句柄
    void* handle_ = nullptr;   ///< 模型实例（ABI 内部）
    void* fn_gravity_ = nullptr;
    void* fn_massdiag_ = nullptr;
    void* fn_destroy_ = nullptr;
};

} // namespace ws