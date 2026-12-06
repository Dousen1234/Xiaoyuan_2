#include "ws/kinematics.h"

namespace ws {

Vec3 legForward(const LegGeometry& g, const double q[3]) {
    // 平面二连杆（悬垂向下为正）：q2 从 +z 向水平摆，q' = q3 + ε。
    const double qp = q[2] + g.eps;
    const double s = g.L2 * std::sin(q[1]) + g.La * std::sin(q[1] + qp);
    const double c = g.L2 * std::cos(q[1]) + g.La * std::cos(q[1] + qp);
    Vec3 p;
    p.x = s * std::sin(q[0]);
    p.y = -s * std::cos(q[0]);
    p.z = g.L1 + c;
    return p;
}

bool legInverse(const LegGeometry& g, const Vec3& p, double q[3]) {
    const double r = std::hypot(p.x, p.y);
    const double w = p.z - g.L1;
    const double R = std::hypot(r, w);
    const double cos_qp = (R * R - g.L2 * g.L2 - g.La * g.La) /
                          (2.0 * g.L2 * g.La);
    if (cos_qp < -1.0 || cos_qp > 1.0) return false;
    const double qp = std::acos(cos_qp);   // 肘 +1 取正
    q[2] = qp - g.eps;
    q[1] = std::atan2(r, w) -
           std::atan2(g.La * std::sin(qp), g.L2 + g.La * std::cos(qp));
    q[0] = std::atan2(p.x, -p.y);
    return true;
}

void legJacobian(const LegGeometry& g, const double q[3], double J[9]) {
    const double qp = q[2] + g.eps;
    const double t12 = q[1] + qp;
    const double s = g.L2 * std::sin(q[1]) + g.La * std::sin(t12);
    const double ds_dq2 = g.L2 * std::cos(q[1]) + g.La * std::cos(t12);
    const double ds_dq3 = g.La * std::cos(t12);
    const double dc_dq2 = -ds_dq3 - g.L2 * std::sin(q[1]);
    const double dc_dq3 = -g.La * std::sin(t12);
    const double s1 = std::sin(q[0]), c1 = std::cos(q[0]);
    // x = s·sin q1, y = −s·cos q1, z = L1 + c
    J[0] = s * c1;   J[1] = ds_dq2 * s1;  J[2] = ds_dq3 * s1;
    J[3] = s * s1;   J[4] = -ds_dq2 * c1; J[5] = -ds_dq3 * c1;
    J[6] = 0.0;      J[7] = dc_dq2;       J[8] = dc_dq3;
}

bool legJointVel(const double J[9], const Vec3& v, double dq[3]) {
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