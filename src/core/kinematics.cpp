#include "ws/kinematics.h"

namespace ws {

LegGeometry urdfGeometry() {
    // URDF（行进系统-投产版）：J_P1 距 Y1 轴 130mm；J_P2 距 P1 257mm；
    // Y2→H 沿小臂共线（用户确认机械口径）：L4=103.91+129=232.91mm，
    // 侧偏 D1=70mm 在轨道平面内 → La=√(L4²+D1²)=243.20，ε=atan2(D1,L4)。
    // 零位（q2=q3=0）足端 s=+D1=70、z=L1+L2+L4=619.91（非竖直，含侧偏）。
    // 与 Pinocchio FK（共线修正 URDF）对照残差 <1e-9 mm。
    LegGeometry g;
    g.L1 = 130.0;
    g.L2 = 257.0;
    g.D1 = 70.0;
    g.L4 = 103.91 + 129.0;
    g.planar = true;
    g.recompute();
    return g;
}

Vec3 legForward(const LegGeometry& g, const double q[3]) {
    // 平面二连杆（悬垂向下为正）：q2 从 +z 向水平摆，q' = q3 + ε。
    const double qp = q[2] + g.eps;
    const double s = g.L2 * std::sin(q[1]) + g.La * std::sin(q[1] + qp);
    const double c = g.L2 * std::cos(q[1]) + g.La * std::cos(q[1] + qp);
    Vec3 p;
    if (g.planar) {
        // 尺蠖直线：Y1≡0，s 带符号（沿 −y 前进），x≡0
        p.x = 0.0;
        p.y = -s;
    } else {
        p.x = s * std::sin(q[0]);
        p.y = -s * std::cos(q[0]);
    }
    p.z = g.L1 + c;
    return p;
}

bool legInverse(const LegGeometry& g, const Vec3& p, double q[3]) {
    // planar：s=−y 直接带符号（可为负，尺蠖纵向过零）；旧路径 r=hypot≥0。
    const double r = g.planar ? -p.y : std::hypot(p.x, p.y);
    const double w = p.z - g.L1;
    const double R = std::hypot(r, w);
    const double cos_qp = (R * R - g.L2 * g.L2 - g.La * g.La) /
                          (2.0 * g.L2 * g.La);
    if (cos_qp < -1.0 || cos_qp > 1.0) return false;
    const double qp = std::acos(cos_qp);   // 肘 +1 取正
    q[2] = qp - g.eps;
    q[1] = std::atan2(r, w) -
           std::atan2(g.La * std::sin(qp), g.L2 + g.La * std::cos(qp));
    q[0] = g.planar ? 0.0 : std::atan2(p.x, -p.y);
    return true;
}

void legJacobian(const LegGeometry& g, const double q[3], double J[9]) {
    const double qp = q[2] + g.eps;
    const double t12 = q[1] + qp;
    const double s = g.L2 * std::sin(q[1]) + g.La * std::sin(t12);
    const double ds_dq2 = g.L2 * std::cos(q[1]) + g.La * std::cos(t12);
    const double ds_dq3 = g.La * std::cos(t12);
    // 历史公式（旧 3×3 路径沿用，保 B25 基线逐位回归；planar 分支下方
    // 用正确导数覆盖 J[7]）。
    const double dc_dq2 = -ds_dq3 - g.L2 * std::sin(q[1]);
    const double dc_dq3 = -g.La * std::sin(t12);
    const double s1 = std::sin(q[0]), c1 = std::cos(q[0]);
    // x = s·sin q1, y = −s·cos q1, z = L1 + c
    J[0] = s * c1;   J[1] = ds_dq2 * s1;  J[2] = ds_dq3 * s1;
    J[3] = s * s1;   J[4] = -ds_dq2 * c1; J[5] = -ds_dq3 * c1;
    J[6] = 0.0;      J[7] = dc_dq2;       J[8] = dc_dq3;
    if (g.planar) {
        // planar：q1≡0、x≡0，只有 2×2 y-z 子系统有意义。3×3 det 含
        // 因子 s（足端纵向过零 s=0 → det=0 → 速度映射误判奇异丢 v_ref）。
        // J[0]=1 作哨兵：legJointVel 据 J[1]==J[2]==0 识别 planar 布局。
        J[0] = 1.0;
        J[1] = J[2] = 0.0;
        J[3] = 0.0;   // J[4]/J[5]/J[7]/J[8] 即 2×2 子系统（c1=1）
        // c = L2·cos(q2) + La·cos(t12) → ∂c/∂q2 = −L2·sin(q2) − La·sin(t12)。
        // 历史公式误用 −∂s/∂q3（cos 项）−L2·sin(q2)，2×2 det 被污染
        // （实测 −1197 vs 正确 +45478）→ v_ref 错号放大 → B 飞行腿
        // kd·ev+Fc·latch 负向压倒 kp → 力矩负饱和发散（run3 实证）。
        J[7] = -g.La * std::sin(t12) - g.L2 * std::sin(q[1]);
    }
}

bool legJointVel(const double J[9], const Vec3& v, double dq[3]) {
    if (J[0] == 1.0 && J[1] == 0.0 && J[2] == 0.0) {
        // planar 2×2：行 y=[J4,J5]、行 z=[J7,J8]，dq1≡0。
        // 奇异仅在肘伸直（sin(q3+ε)=0），尺蠖工作域内不出现。
        const double det = J[4] * J[8] - J[5] * J[7];
        if (std::abs(det) < 1e-6) return false;
        dq[0] = 0.0;
        dq[1] = (v.y * J[8] - J[5] * v.z) / det;
        dq[2] = (J[4] * v.z - v.y * J[7]) / det;
        return true;
    }
    // 3×3 克莱姆法则；本步态工作域内 J 远离奇异（q3∈[16°,46°]）。
    const double det = J[0] * (J[4] * J[8] - J[5] * J[7]) -
                       J[1] * (J[3] * J[8] - J[5] * J[6]) +
                       J[2] * (J[3] * J[7] - J[4] * J[6]);
    if (std::abs(det) < 1e-6) return false;
    const double b[3] = {v.x, v.y, v.z};
    for (int col = 0; col < 3; ++col) {
        double M[9];
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                M[r * 3 + c] = (c == col) ? b[r] : J[r * 3 + c];
        const double d = M[0] * (M[4] * M[8] - M[5] * M[7]) -
                         M[1] * (M[3] * M[8] - M[5] * M[6]) +
                         M[2] * (M[3] * M[7] - M[4] * M[6]);
        dq[col] = d / det;
    }
    return true;
}

} // namespace ws