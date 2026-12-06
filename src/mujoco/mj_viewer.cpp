#include "mj_viewer.h"

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

namespace {
// GLFW 回调需要访问 viewer 状态：单实例（主程序只开一个窗口）
MjViewer* g_self = nullptr;

struct ButtonState {
    bool left = false, right = false, middle = false;
    double lastx = 0, lasty = 0;
};
ButtonState g_btn;

int actionFromMod(int mods) {
    if (mods & GLFW_MOD_SHIFT) return mjMOUSE_MOVE_H;
    return mjMOUSE_ROTATE_H;
}
} // namespace

MjViewer::MjViewer() = default;

MjViewer::~MjViewer() {
    if (win_) {
        mjr_freeContext(con_);
        mjv_freeScene(scn_);
        glfwDestroyWindow(win_);
        glfwTerminate();
    }
    delete cam_; delete opt_; delete scn_; delete con_; delete pert_;
    g_self = nullptr;
}

bool MjViewer::open(mjModel_* m, mjData_* d, std::string& err) {
    if (!glfwInit()) {
        err = "GLFW 初始化失败（无显示环境？）";
        return false;
    }
    win_ = glfwCreateWindow(1280, 720, "Walking_System_test1206 — MuJoCo",
                            nullptr, nullptr);
    if (!win_) {
        glfwTerminate();
        err = "GLFW 窗口创建失败";
        return false;
    }
    glfwMakeContextCurrent(win_);
    // 关 vsync：开 vsync 时 SwapBuffers 最长阻塞 16ms，会挤爆 200Hz(5ms) 控制拍
    glfwSwapInterval(0);
    m_ = m; d_ = d;
    // 值初始化（零清零）：mjv_makeScene/mjr_makeContext 要求结构体先清零，
    // 否则内部按残留指针 free 会 double free
    cam_ = new mjvCamera{}; opt_ = new mjvOption{};
    scn_ = new mjvScene{}; con_ = new mjrContext{}; pert_ = new mjvPerturb{};
    mjv_defaultCamera(cam_);
    mjv_defaultOption(opt_);
    mjv_defaultPerturb(pert_);
    mjv_makeScene(m_, scn_, 2000);
    mjr_makeContext(m_, con_, mjFONTSCALE_150);
    cam_->lookat[0] = 0.0; cam_->lookat[1] = -0.1; cam_->lookat[2] = 0.35;
    cam_->distance = 1.6; cam_->azimuth = 120; cam_->elevation = -15;
    g_self = this;

    glfwSetWindowUserPointer(win_, this);
    glfwSetCursorPosCallback(win_, [](GLFWwindow*, double x, double y) {
        if (!g_self) return;
        const double dx = x - g_btn.lastx, dy = y - g_btn.lasty;
        g_btn.lastx = x; g_btn.lasty = y;
        int w, h;
        glfwGetWindowSize(g_self->win_, &w, &h);
        mjtMouse act;
        if (g_btn.left) act = static_cast<mjtMouse>(actionFromMod(
            glfwGetKey(g_self->win_, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS
                ? GLFW_MOD_SHIFT : 0));
        else if (g_btn.right) act = mjMOUSE_ZOOM;
        else if (g_btn.middle) act = mjMOUSE_MOVE_H;
        else return;
        mjv_moveCamera(g_self->m_, act, dx / h, dy / h, g_self->scn_, g_self->cam_);
    });
    glfwSetMouseButtonCallback(win_, [](GLFWwindow*, int button, int action, int) {
        const bool pressed = (action == GLFW_PRESS);
        if (button == GLFW_MOUSE_BUTTON_LEFT) g_btn.left = pressed;
        if (button == GLFW_MOUSE_BUTTON_RIGHT) g_btn.right = pressed;
        if (button == GLFW_MOUSE_BUTTON_MIDDLE) g_btn.middle = pressed;
    });
    glfwSetScrollCallback(win_, [](GLFWwindow*, double, double dy) {
        if (g_self)
            mjv_moveCamera(g_self->m_, mjMOUSE_ZOOM, 0, -0.05 * dy,
                           g_self->scn_, g_self->cam_);
    });
    glfwSetKeyCallback(win_, [](GLFWwindow* w, int key, int, int action, int) {
        if (action == GLFW_PRESS && key == GLFW_KEY_ESCAPE)
            glfwSetWindowShouldClose(w, GLFW_TRUE);
    });
    return true;
}

bool MjViewer::shouldClose() const {
    return win_ && glfwWindowShouldClose(win_);
}

void MjViewer::render() {
    if (!win_) return;
    int w, h;
    glfwGetFramebufferSize(win_, &w, &h);
    mjrRect viewport = {0, 0, w, h};
    mjv_updateScene(m_, d_, opt_, pert_, cam_, mjCAT_ALL, scn_);
    mjr_render(viewport, scn_, con_);
    glfwSwapBuffers(win_);
    glfwPollEvents();
}