// =============================================================================
//  mj_viewer.h —— 轻量 GLFW 交互窗口（--viewer）
//
//  只做观测：mjv_updateScene + mjr_render，鼠标旋转/缩放/平移由 GLFW 回调
//  映射到 mjv_moveCamera。窗口关闭 → 主循环退出。不参与控制路径。
// =============================================================================
#pragma once

#include <string>

struct mjModel_;
struct mjData_;
struct mjvCamera_;
struct mjvOption_;
struct mjvScene_;
struct mjrContext_;
struct mjvPerturb_;
typedef struct GLFWwindow GLFWwindow;   // GLFW 是 typedef struct（C 风格）

class MjViewer {
public:
    MjViewer();
    ~MjViewer();
    bool open(mjModel_* m, mjData_* d, std::string& err);
    bool active() const { return win_ != nullptr; }
    bool shouldClose() const;
    void render();

private:
    GLFWwindow* win_ = nullptr;
    mjModel_* m_ = nullptr;
    mjData_* d_ = nullptr;
    mjvCamera_* cam_ = nullptr;
    mjvOption_* opt_ = nullptr;
    mjvScene_* scn_ = nullptr;
    mjrContext_* con_ = nullptr;
    mjvPerturb_* pert_ = nullptr;
};