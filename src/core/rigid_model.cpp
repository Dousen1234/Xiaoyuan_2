// =============================================================================
//  rigid_model.cpp —— libws_rigid.so 动态装载壳（主程序侧，无 Pinocchio 头）
//
//  dlopen RTLD_LOCAL|RTLD_NOW：cmeel Boost 1.90 符号只在本库依赖闭包内
//  解析，不进全局命名空间（主程序/系统库的 Boost 1.83 不受污染）。
//  库路径查找：可执行文件旁 → WS_RIGID_LIB 环境变量 → 编译期 RIGID_LIB_DIR。
// =============================================================================
#include "ws/rigid_model.h"

#include <dlfcn.h>
#include <unistd.h>
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#ifndef RIGID_LIB_DIR
#define RIGID_LIB_DIR "."
#endif

namespace ws {
namespace {

using CreateFn = void* (*)(const char*, char*, int);
using GravityFn = void (*)(void*, const double*, double*);
using MassDiagFn = void (*)(void*, const double*, double*);
using DestroyFn = void (*)(void*);

std::string exeDir() {
    char buf[PATH_MAX];
    const ssize_t n = readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (n <= 0) return {};
    buf[n] = '\0';
    std::string p(buf);
    const auto pos = p.find_last_of('/');
    return pos == std::string::npos ? std::string() : p.substr(0, pos);
}

} // namespace

RigidBodyModel::RigidBodyModel() = default;
RigidBodyModel::~RigidBodyModel() { unload(); }

bool RigidBodyModel::load(const std::string& urdf_path, std::string& err) {
    unload();
    // 定位 libws_rigid.so
    std::string cand[3];
    const char* env = std::getenv("WS_RIGID_LIB");
    if (env && *env) cand[0] = env;
    const std::string dir = exeDir();
    if (!dir.empty()) cand[1] = dir + "/libws_rigid.so";
    cand[2] = std::string(RIGID_LIB_DIR) + "/libws_rigid.so";
    for (const auto& path : cand) {
        if (path.empty()) continue;
        lib_ = dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
        if (lib_) break;
    }
    if (!lib_) {
        err = std::string("libws_rigid.so 装载失败: ") + dlerror();
        return false;
    }
    auto create = reinterpret_cast<CreateFn>(dlsym(lib_, "ws_rigid_create"));
    fn_gravity_ = dlsym(lib_, "ws_rigid_gravity");
    fn_massdiag_ = dlsym(lib_, "ws_rigid_massdiag");
    fn_destroy_ = dlsym(lib_, "ws_rigid_destroy");
    if (!create || !fn_gravity_ || !fn_massdiag_ || !fn_destroy_) {
        err = "libws_rigid.so 缺少 ABI 符号";
        unload();
        return false;
    }
    char ebuf[512] = {0};
    handle_ = create(urdf_path.c_str(), ebuf, sizeof(ebuf));
    if (!handle_) {
        err = std::string("URDF 装载失败: ") + ebuf;
        unload();
        return false;
    }
    return true;
}

void RigidBodyModel::gravity(const double q_ctrl[kNumJoints],
                             double g_out[kNumJoints]) {
    if (!handle_) {
        for (int i = 0; i < kNumJoints; ++i) g_out[i] = 0.0;
        return;
    }
    reinterpret_cast<GravityFn>(fn_gravity_)(handle_, q_ctrl, g_out);
}

void RigidBodyModel::massDiag(const double q_ctrl[kNumJoints],
                              double m_diag[kNumJoints]) {
    if (!handle_) {
        for (int i = 0; i < kNumJoints; ++i) m_diag[i] = 0.0;
        return;
    }
    reinterpret_cast<MassDiagFn>(fn_massdiag_)(handle_, q_ctrl, m_diag);
}

void RigidBodyModel::unload() {
    if (handle_ && fn_destroy_)
        reinterpret_cast<DestroyFn>(fn_destroy_)(handle_);
    handle_ = nullptr;
    fn_gravity_ = fn_massdiag_ = fn_destroy_ = nullptr;
    if (lib_) dlclose(lib_);
    lib_ = nullptr;
}

} // namespace ws