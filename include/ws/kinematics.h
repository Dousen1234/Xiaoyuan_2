// =============================================================================
//  kinematics.h —— 本机 DH 专用闭式运动学（方案 v3.0 第 4.4 节）
//
//  等效二连杆：L1=125, L2=256, La=√(L4²+D1²)=242.37, ε=atan2(D1,L4)
//  基座系：z 沿腿伸展方向（悬垂向下为正），y_rail=−160mm。
//  关节序（单腿）：q1=Y1 髋偏航, q2=P1 髋俯仰, q3=P2 膝, q4=Y2≡0。
//  肘 +1 分支。单位：长度 mm，角度 rad。
// =============================================================================
#pragma once

#include <cmath>

#include "ws/types.h"

namespace ws {

struct LegGeometry {
    double L1 = 125.0;
    double L2 = 256.0;
    double D1 = 70.0;
    double L4 = 232.0;
    double La = 0.0;      ///< √(L4²+D1²)，构造时计算
    double eps = 0.0;     ///< atan2(D1,L4)
    // URDF 新几何（--dyn-model urdf）：Y1 冻结 0，纵向带符号平面 IK。
    // 旧路径恒 false，legForward/legInverse 行为逐位不变。
    bool planar = false;  ///< true: x≡0，s=−y 带符号（可负），q1≡0

    LegGeometry() { recompute(); }
    void recompute() {
        La = std::sqrt(L4 * L4 + D1 * D1);
        eps = std::atan2(D1, L4);
    }
};

/// URDF（行进系统-投产版）几何（共线口径，用户确认）：L1=130（髋俯轴距
/// 髋偏航轴），L2=257，D1=70，L4=103.91+129=232.91（Y2→H 沿小臂共线）。
LegGeometry urdfGeometry();

/// 正解：q[3]（Y1/P1/P2，rad）→ 足端位置（mm，基座系）。
Vec3 legForward(const LegGeometry& g, const double q[3]);

/// 逆解（肘 +1）。可达返回 true；不可达返回 false 且 q 不写。
bool legInverse(const LegGeometry& g, const Vec3& p, double q[3]);

/// 雅可比 J（3×3，行=x/y/z，列=q1/q2/q3），单位 mm/rad。
void legJacobian(const LegGeometry& g, const double q[3], double J[9]);

/// 解 J·dq = v（3 维），奇异（|det|<tol）返回 false。
bool legJointVel(const double J[9], const Vec3& foot_vel, double dq[3]);

} // namespace ws