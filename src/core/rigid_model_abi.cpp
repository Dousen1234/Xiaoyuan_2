// =============================================================================
//  rigid_model_abi.cpp —— Pinocchio URDF 动力学（libws_rigid.so，extern "C" ABI）
//
//  单独共享库的原因：cmeel Pinocchio/urdfdom 用 Boost 1.90，主程序侧系统
//  urdfdom_headers 带 Boost 1.83；主程序 dlopen(RTLD_LOCAL) 本库，两组
//  Boost 符号各自局部绑定，互不污染（与 libmujoco 同策略）。
//  ABI 只传 POD（double 数组），无 STL/Eigen 跨界。
//
//  坐标约定见 include/ws/rigid_model.h 注释（FK 对照 Pinocchio 已验证）。
// =============================================================================
#include <pinocchio/multibody.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/crba.hpp>

#include <cstdio>
#include <cstring>
#include <exception>
#include <string>

namespace {

constexpr int kNJ = 8;   // kNumJoints

struct RigidCtx {
    pinocchio::Model model;
    pinocchio::Data data;
    Eigen::VectorXd q;          // 预分配（nq=9），实时路径零分配
    int idx[kNJ] = {0};         // q 索引：A_Y1 A_P1 A_P2 A_Y2 B_...
    int vidx[kNJ] = {0};        // v 索引（CRBA 用）
    double sy1[2] = {-1.0, +1.0};   // q_urdf(Y1) = sy1·q_ctrl
    double sy2[2] = {+1.0, -1.0};   // q_urdf(Y2) = sy2·(−q_ctrl(Y1))
};

// ctrl 顺序 [A_Y1 A_P1 A_P2 A_Y2 | B_Y1 B_P1 B_P2 B_Y2]（控制约定）
// → URDF q。装载的是控制约定 URDF（gen_mjcf_urdf.py 生成 .ctrl.urdf，
// B P 轴已翻 (0,−1,0)、B Y2 侧偏 +x，与 MJCF 逐轴一致）→ P 直传即正确；
// 字面 URDF 的 B 镜像轴不适用本映射。
// （Y2_ctrl 语义 = 腕部对 Y1 的反向补偿角，URDF Y2 = sy2·Y2_ctrl；
//   DynSolver urdf 模式令 Y2_ctrl = −Y1_ctrl）
void ctrlToUrdf(RigidCtx& c, const double qc[kNJ]) {
    for (int leg = 0; leg < 2; ++leg) {
        const int b = leg * 4;
        c.q[c.idx[b + 0]] = c.sy1[leg] * qc[b + 0];
        c.q[c.idx[b + 1]] = qc[b + 1];
        c.q[c.idx[b + 2]] = qc[b + 2];
        c.q[c.idx[b + 3]] = c.sy2[leg] * qc[b + 3];
    }
    // J_M（底盘）保持 0（q 初始化后不再触碰）
}

} // namespace

extern "C" {

/// 装载 URDF；失败返回 nullptr 并把消息拷入 err（cap 字节）。非实时。
void* ws_rigid_create(const char* urdf_path, char* err, int cap) {
    try {
        auto c = new RigidCtx();
        pinocchio::urdf::buildModel(urdf_path, c->model, false);
        c->model.gravity.linear(Eigen::Vector3d(0.0, 0.0, -9.81));
        c->data = pinocchio::Data(c->model);
        c->q = Eigen::VectorXd::Zero(c->model.nq);
        const char* legs[2] = {"A", "B"};
        const char* jn[4] = {"Y1", "P1", "P2", "Y2"};
        for (int leg = 0; leg < 2; ++leg)
            for (int j = 0; j < 4; ++j) {
                const std::string name =
                    std::string("J_") + legs[leg] + "_" + jn[j];
                const auto jid = c->model.getJointId(name);
                if (jid >= c->model.joints.size() ||
                    c->model.names[jid] != name) {
                    std::snprintf(err, cap, "URDF 缺少关节 %s", name.c_str());
                    delete c;
                    return nullptr;
                }
                const int k = leg * 4 + j;
                c->idx[k] = c->model.idx_qs[jid];
                c->vidx[k] = c->model.idx_vs[jid];
            }
        if (c->model.getJointId("J_M") >= c->model.joints.size()) {
            std::snprintf(err, cap, "URDF 缺少底盘关节 J_M");
            delete c;
            return nullptr;
        }
        return c;
    } catch (const std::exception& e) {
        std::snprintf(err, cap, "%s", e.what());
        return nullptr;
    } catch (...) {
        std::snprintf(err, cap, "未知异常");
        return nullptr;
    }
}

/// g(q)：RNEA(q, v=0, a=0)。输出控制约定（Y1 乘 sy1 还原符号）。实时。
void ws_rigid_gravity(void* handle, const double qc[kNJ], double g_out[kNJ]) {
    auto& c = *static_cast<RigidCtx*>(handle);
    ctrlToUrdf(c, qc);
    const Eigen::VectorXd& g =
        pinocchio::computeGeneralizedGravity(c.model, c.data, c.q);
    for (int leg = 0; leg < 2; ++leg) {
        const int b = leg * 4;
        g_out[b + 0] = c.sy1[leg] * g[c.vidx[b + 0]];
        g_out[b + 1] = g[c.vidx[b + 1]];
        g_out[b + 2] = g[c.vidx[b + 2]];
        g_out[b + 3] = c.sy2[leg] * g[c.vidx[b + 3]];
    }
}

/// M(q) 对角（控制约定，符号平方后不变）。实时（CRBA，nq=9）。
void ws_rigid_massdiag(void* handle, const double qc[kNJ], double m_out[kNJ]) {
    auto& c = *static_cast<RigidCtx*>(handle);
    ctrlToUrdf(c, qc);
    pinocchio::crba(c.model, c.data, c.q);
    for (int k = 0; k < kNJ; ++k)
        m_out[k] = c.data.M(c.vidx[k], c.vidx[k]);
}

void ws_rigid_destroy(void* handle) {
    delete static_cast<RigidCtx*>(handle);
}

} // extern "C"