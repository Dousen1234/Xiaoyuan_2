#ifndef LEGS_SINGLE_LEG_CONTROLLER_H
#define LEGS_SINGLE_LEG_CONTROLLER_H

#include <array>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "can_bus.h"
#include "joint_controller.h"
#include "joint_params.h"

namespace legs_single {

/// 一条腿在某一拍的目标：按槽位 1..4（Y1/P1/P2/Y2）排列。
struct LegTarget {
    std::array<JointTarget, 4> joints{};

    /// @param slot 关节槽位 1..4（Y1=1, P1=2, P2=3, Y2=4），与电机 CAN ID 一致
    JointTarget& at(unsigned slot);
    const JointTarget& at(unsigned slot) const;
};

/// 一条腿在某一拍的实际状态：按槽位 1..4 排列。
struct LegFeedback {
    std::array<JointFeedback, 4> joints{};

    JointFeedback& at(unsigned slot);
    const JointFeedback& at(unsigned slot) const;
};

/// 一条腿在某一拍的中间量：按槽位 1..4 排列。
struct LegTelemetry {
    std::array<JointTelemetry, 4> joints{};

    JointTelemetry& at(unsigned slot);
    const JointTelemetry& at(unsigned slot) const;
};

/**
 * @file leg_controller.h
 * @brief 一条腿臂的聚合封装：1 条 CAN 总线 + 4 个关节（Y1/P1/P2/Y2）。
 *
 * 职责边界（刻意的设计选择）：
 *   - 拥有并管理自己的 `CanBus`（= 一条物理总线上的唯一接收线程）；
 *   - 拥有 4 个 `JointController`，按槽位 1..4 索引；
 *   - **不拥有定时循环**。`step()` 只推进一拍，由主程序统一节拍调用。
 *
 * 为什么不在这里内置 200Hz 定时器：4 条腿共 16 个关节必须严格同拍，
 * 若每条腿各跑一个线程，16 个关节的发送相位会随机漂移，互相的扰动不可复现。
 * 统一由主程序一个循环驱动，采样与下发天然同拍，也便于日志对齐。
 *
 * 关节 ID 与槽位的强绑定（P1=2、P2=3、Y1=1、Y2=4）在 `joint_params` 加载期
 * 已经校验过，这里不再重复判断。
 */
class LegController {
public:
    /// @param params 该腿的 4 关节参数
    /// @param bitrate CAN 位率，默认 1 Mbps（与 4 个 demo 一致）
    explicit LegController(const LegParams& params, int bitrate = 1000000);
    ~LegController();

    LegController(const LegController&) = delete;
    LegController& operator=(const LegController&) = delete;

    const LegParams& params() const { return params_; }
    const std::string& name() const { return params_.name; }
    const std::string& canInterface() const { return params_.can_interface; }

    /// 4 个关节的名字，顺序 Y1/P1/P2/Y2。
    std::vector<std::string> jointNames() const;

    /// @param slot 槽位 1..4；越界返回 nullptr
    JointController* joint(unsigned slot);
    const JointController* joint(unsigned slot) const;

    /// 关节名 → 槽位（"A2" 这种全局名或 "2"/"P1" 这类局部写法都接受）；失败返回 0。
    unsigned slotOf(const std::string& joint_name) const;

    /**
     * @brief 把 4 个关节的编码器串口切到外部共享层（多颗编码器挂同一物理总线）。
     *
     * 必须在 `selfCheck()` 之前调用。多个腿共用一个 `SharedRs485Port` 时，
     * 各腿的 P 关节才不会各自 open 同一个 `/dev/ttyUSB0` 互相偷字节。
     * 未调用则维持原行为（每个 P 关节独占一个串口）。
     */
    void setSharedRs485Port(SharedRs485Port* shared);

    /**
     * @brief 第一段：打开 CAN 总线 + 4 个关节逐个自检（不解抱闸、不出力）。
     *
     * 总线必须先起来，否则 0x71 的读回复核收不到应答。
     * 任一关节自检失败即回滚（关掉全部关节 + 关总线），不留半开状态。
     */
    struct PrepareOptions {
        /// 4 个关节各自的轨迹首点（弧度），顺序 Y1/P1/P2/Y2。
        /// 不能用一个共享标量：多关节轨迹里各关节首点通常不同，共用同一个值
        /// 会让启动对齐校验对其中 3 个关节误判。
        std::array<double, 4> start_position_rad{};
        bool zero_encoder = false; ///< P 关节是否重新标零（写编码器 Flash）
        bool enable_probe = true;  ///< 是否做通道自检探针
        /// 跳过 0x1C 电流=0 解抱闸，只用 MIT 力矩帧（A/B 对照用）。
        /// 仅用于把「0x1C 把驱动器切出可控状态」与「本来就无输出」区分开，不是正常路径。
        bool skip_unlock = false;

        /// 从「按关节顺序排列的位置表」填充；少于 4 个则剩余保持 0。
        void setStartPositions(const std::vector<double>& positions);
    };
    bool selfCheck(const PrepareOptions& options, std::string* out_error);

    /// 回 0 位进度回调：(已用秒数, 规划总秒数, 4 个关节各自进度 0~1)。
    using HomingProgressCallback =
        std::function<void(double, double, const std::array<double, 4>&)>;

    /// 第二段：4 个关节统一解抱闸。只松抱闸，不下发力矩帧，关节不会主动运动。
    /// 调用前必须已 selfCheck 通过；调用前请务必人工确认，因为解抱闸后腿可以手动推动。
    /// @param skip_unlock 跳过 0x1C（对照实验用），只复核 0x71=0
    bool releaseBrake(std::string* out_error, bool skip_unlock = false);

    /// 第三段（前置）：4 个关节统一规划回 0 位，不推进运动。
    /// 任一关节拒绝规划（例如当前位置已越界）即整腿回滚。
    bool planHoming(std::string* out_error);

    /// 本腿回 0 规划的总时长（取 4 个关节里最长的）。未规划时为 0。
    double homingDuration() const;

    /// 第三段：4 个关节同步走回 0 位轨迹，阻塞到全部到 0 或失败。
    /// 内部按 control_hz 逐拍推进，保证 4 个关节同拍；每拍回调 progress 供主程序打印。
    bool returnToZero(const HomingProgressCallback& progress, std::string* out_error);

    /// 逐关节预热反馈流（补发零力矩帧直到收到新鲜反馈）。不发力矩，关节不会动。
    /// 用于每道人工确认门之后重新进入控制环之前的衔接。
    bool warmUpFeedbackStream(std::string* out_error);

    /// 第三段（后置）：4 个关节统一上电（复核 MIT 模式 + 出力自检 + 启动对齐）。
    /// 调用前必须已 selfCheck + releaseBrake + returnToZero 通过。
    bool energize(const PrepareOptions& options, std::string* out_error);

    /// 便利入口（无人确认路径）：selfCheck → releaseBrake → energize。
    /// 注意它不做回 0 位：回 0 必须人工确认，不能出现在便利路径里。
    bool prepare(const PrepareOptions& options, std::string* out_error);

    /// 4 个关节统一切到 Running。任一关节未 Ready 则整体失败且不发帧；
    /// 切 Running 前先预热反馈流（零力矩帧，不出力），避免人工停顿后首拍误判反馈超时。
    bool start(std::string* out_error);

    /// 推进一拍：依次调用 4 个关节的 step()。
    /// @return 全部成功返回 true；任一失败则本腿已整腿停机
    bool step(const LegTarget& target, double loop_dt, LegFeedback* feedback,
              LegTelemetry* telemetry);

    /// 只读快照，不发帧。日志线程用。
    LegFeedback snapshot() const;

    /// 任一关节处于 Faulted 返回 true，并给出原因。
    bool faulted(std::string* out_reason) const;

    /// 整腿停机（4 个关节全部发 0x02）。
    void stop(const std::string& reason);

    /// 收尾：关 4 个关节 + 关总线。可重复调用。
    void shutdown();

    const CanBus& bus() const { return bus_; }
    CanBus& bus() { return bus_; }

private:
    /// 解抱闸后的出力探针（内部用）。probe_enabled_ 为 false 时直接放行。
    bool verifyTorqueChannel(JointController& joint, std::string* out_error);

    LegParams params_;
    CanBus bus_;
    std::array<std::unique_ptr<JointController>, 4> joints_{};
    /// 由 selfCheck() 的 PrepareOptions.enable_probe 决定，releaseBrake() 复用。
    bool probe_enabled_ = true;
};

} // namespace legs_single

#endif // LEGS_SINGLE_LEG_CONTROLLER_H