#ifndef LEGS_SINGLE_JOINT_PARAMS_H
#define LEGS_SINGLE_JOINT_PARAMS_H

#include <string>
#include <vector>

namespace legs_single {

/**
 * @file joint_params.h
 * @brief 单关节 / 单腿 / 整机的全部可调参数，以及从 JSON 文档加载的入口。
 *
 * 设计约束（来自现场需求）：
 *   - 所有可调量都必须落在这个结构体里，改参数只改 JSON，不动控制代码；
 *   - 命名规范为「腿字母 + 电机 CAN ID」，例如 A 腿 P1 关节 = A2，C 腿 Y2 = C4；
 *   - 单腿的 4 个关节固定是 Y1(1) / P1(2) / P2(3) / Y2(4)，与
 *     taihu::mitLegJointConfig() 的约定一致。
 *
 * 单位统一约定：
 *   - 位置/角度：内部一律弧度，参数文档里凡是带 `_deg` 后缀的都是度；
 *   - 力矩：`*_joint_nm` 是关节端，`*_motor_torque_nm` 是电机减速箱输出端；
 *   - 增益：`kp_joint` / `kd_joint` 是关节端外环增益（不是驱动器内部 MIT 的 Kp/Kd，
 *     本工程一律发 Kp=Kd=0 的纯力矩帧）。
 */
struct JointParams {
    // ── 标识 ────────────────────────────────────────────────────────────
    std::string name;        ///< 关节名，如 "A2"
    std::string joint_type;  ///< "P" 或 "Y"
    unsigned leg_index = 0;  ///< 腿序号 0=A 1=B 2=C 3=D
    unsigned joint_slot = 0; ///< 腿内槽位 1=Y1 2=P1 3=P2 4=Y2

    // ── 总线与电机 ──────────────────────────────────────────────────────
    std::string can_interface;   ///< SocketCAN 设备名，如 "can0"
    unsigned motor_id = 0;       ///< 电机 CAN ID
    std::string motor_model;     ///< "3040" 或 "5060"
    std::string trajectory_name; ///< 轨迹文件名（不含扩展名）
    std::string log_name;        ///< 日志文件名（不含扩展名）

    // ── 关节端 / 电机端换算 ─────────────────────────────────────────────
    /// 电机减速箱输出端角度 / 关节端角度。Y=1，P 锥齿轮 1:2 → 2。
    double motor_output_per_joint = 1.0;
    /// 关节端力矩 → 电机端力矩的方向符号（虚功原理决定）。安装镜像时取 -1。
    double joint_to_motor_sign = 1.0;
    /// 编码器正方向 → 关节正方向。仅 P 关节有外挂编码器，Y 关节忽略此值。
    double encoder_direction = 1.0;

    // ── 关节端编码器（仅 P 关节使用）─────────────────────────────────────
    bool has_encoder = false;
    std::string encoder_device;       ///< 如 "/dev/ttyUSB0"
    int encoder_baud = 2500000;
    unsigned encoder_address = 0x1F;  ///< BUS 协议设备地址，出厂 0x1F
    double encoder_hz = 200.0;
    int encoder_receive_timeout_ms = 6;
    int max_consecutive_encoder_errors = 10;
    /// 编码器单帧角度跳变合理性检查的安全裕度：单帧上限 =
    /// (max_feedback_motor_speed_rad_s / motor_output_per_joint) × dt × 本值。
    /// 超限帧按坏帧丢弃（保持上一有效样点），走既有连续失败保护。
    double encoder_max_step_margin = 2.0;
    double feedback_timeout_s = 0.05; ///< 编码器样点最大允许年龄
    double zero_tolerance_deg = 2.0;  ///< 标零后读回允许残余

    // ── 外环 PD（关节端单位）─────────────────────────────────────────────
    double kp_joint = 0.0; ///< Nm/rad
    double kd_joint = 0.0; ///< Nm·s/rad

    // ── 摩擦/重力前馈模型 tau_ff(q,v) ────────────────────────────────────
    /// 一元：tau_ff = A*cos(q) + B*sin(q) + C + Fc*latch_sign + b*v
    /// 二元（P 关节）：在上面基础上再加 ff_couple_nm * sin(q + q_couple)
    ///   G_2 = a*sin(q2) + b*sin(q2+q3)   ← a 进 ff_B、b 进 ff_couple_nm
    ///   G_3 =         b*sin(q2+q3)       ← b 进 ff_couple_nm
    /// P1/P2 的辨识是"另一个关节抱闸锁死"的单关节实验，一元参数只在那个锁定
    /// 角度下成立；补上耦合项后在整个 q2×q3 平面上都成立（2026-12-08 改）。
    double ff_A = 0.0;  ///< 重力 cos 分量 (Nm)
    double ff_B = 0.0;  ///< 重力 sin 分量 (Nm)
    double ff_C = 0.0;  ///< 重力常数分量 (Nm)
    double ff_Fc = 0.0; ///< 库仑摩擦 (Nm)
    double ff_b = 0.0;  ///< 粘滞阻尼 (Nm·s/rad)
    double ff_couple_nm = 0.0; ///< sin(q + q_couple) 耦合系数 (Nm)；0 = 退化为纯一元
    int ff_couple_slot = 0;    ///< 耦合关节槽位 1..4（同一条腿内）；0 = 不耦合
    double ff_velocity_deadband = 0.005; ///< rad/s，死区内 Fc 锁存到达方向
    double ff_latch_realign_deg = 0.5;   ///< 误差超过此值才按误差符号重对齐
    double feedforward_joint_nm = 0.0;   ///< 附加的经验常值偏置

    // ── 安全 ────────────────────────────────────────────────────────────
    double safety_scale = 1.0;                ///< 整体缩放有效刚度
    double max_command_motor_torque_nm = 0.0; ///< 发送侧力矩钳位（电机端）
    double max_feedback_current_a = 0.0;      ///< 反馈电流门限
    double max_feedback_motor_torque_nm = 0.0;
    double max_feedback_motor_speed_rad_s = 0.0;
    double joint_position_min_deg = -130.0;
    double joint_position_max_deg = 130.0;
    double max_tracking_error_deg = 10.0;
    double motor_feedback_timeout_s = 0.15;
    double startup_align_tolerance_deg = 15.0;
    double startup_timeout_s = 1.0;

    // ── 速度滤波 ────────────────────────────────────────────────────────
    /// P 关节编码器差分已降噪 → 50 Hz；Y 关节靠电机反馈 → 10 Hz。
    double velocity_filter_cutoff_hz = 10.0;

    // ── 调度 ────────────────────────────────────────────────────────────
    double control_hz = 200.0;
    double print_hz = 20.0;

    // ── 通道自检探针 ────────────────────────────────────────────────────
    double probe_motor_torque_nm = 0.20; ///< 不乘 safety_scale，低于起动摩擦
    double probe_window_s = 0.6;
    double probe_snr_threshold = 6.0;

    // ── 回 0 位（homing）────────────────────────────────────────────────
    /// 关节端角速度上限。轨迹按「最慢也不超过它」规划，实际峰值即此值。
    double homing_velocity_deg_per_s = 10.0;
    /// 判定「已到 0 位」的残余角度误差。
    double homing_tolerance_deg = 1.0;
    /// 整段回 0 的硬超时，超时立即判失败并停机。
    double homing_max_duration_s = 120.0;
    /// 五次多项式的最短时长。速度很慢时用它兜底，避免 s'(u) 过小导致
    /// 启动/收尾段加速度被无限拉长。
    double homing_min_duration_s = 0.5;
    /// 回 0 期间放开的跟踪误差门限。慢速时 PD 出力很小，正常也可能有
    /// 数十度误差（例如负载侧摩擦大），沿用 step() 的 10° 会误报。
    double homing_tracking_error_deg = 180.0;
    /// 回 0 期间位置限位的放宽量。关节常常正好停在机械限位上（例如 P2 停在
    /// 下限 −170°），编码器噪声会让严格比较误判「超出许可区间」。
    /// 回 0 的起点允许在 [min−margin, max+margin] 内，轨迹本身仍单调收敛到 0。
    double homing_position_margin_deg = 5.0;

    /// P 关节与 Y 关节的必填/互斥字段差异较大，这里做一次统一自检。
    /// 失败时抛 std::runtime_error，消息里带上关节名，便于定位。
    void validate() const;
};

/// 一条腿的 4 个关节。顺序固定为 Y1 / P1 / P2 / Y2。
struct LegParams {
    std::string name; ///< 腿名，如 "A"
    unsigned leg_index = 0;
    std::string can_interface;
    std::vector<JointParams> joints; ///< 必须 4 个，顺序 Y1/P1/P2/Y2

    void validate() const;
};

/// 整机配置：4 条腿 × 4 关节 = 16 个关节。
struct LegsConfig {
    /// 关节端编码器串口的默认值（参数文档顶层 `encoder_defaults`）。
    /// 同一时刻只调试一条腿，因此整机共用一个默认设备路径，运行时可覆盖。
    std::string default_encoder_device = "/dev/ttyUSB0";
    int default_encoder_baud = 2500000;
    unsigned default_encoder_address = 0x1F;

    std::vector<LegParams> legs; ///< 必须 4 条

    /// 按关节名（如 "A2"）查参数；找不到返回 nullptr。
    const JointParams* findJoint(const std::string& name) const;

    /// 展平成 16 个关节，顺序为 A/B/C/D × Y1/P1/P2/Y2。
    std::vector<const JointParams*> allJoints() const;

    /// 校验整机：4 条腿、每条 4 个关节、名字与腿/槽位一致、CAN 总线不冲突。
    void validate() const;

    /// 编码器串口独占性检查。
    ///
    /// 腿臂上每个 P 关节都有自己的外挂编码器。单关节调试时两个 P 关节都写
    /// `/dev/ttyUSB0` + 地址 `0x1F` 是正常的（同一时刻只接一个）。但若要在同一条腿上
    /// 同时闭环 P1 与 P2，两个编码器必须挂在同一 RS485 总线的不同地址上。
    /// 这里不做硬校验（否则单关节调试的配置无法加载），只把冲突列出来，
    /// 由主程序在真正同时启动多个 P 关节前打印/拦截。
    std::vector<std::string> encoderSharingConflicts() const;
};

/// 从 JSON 参数文档加载。任何缺失/类型错误/自检失败都抛 std::runtime_error。
LegsConfig loadLegsConfig(const std::string& path);

/// 参数文档相对当前工作目录的四级回退候选（按顺序）：
///   1. legs_joint_params.json                       —— 已 cd 到 params/joint
///   2. params/joint/legs_joint_params.json          —— 从项目根运行
///   3. ../params/joint/legs_joint_params.json       —— 从 build/ 运行
///   4. ../../params/joint/legs_joint_params.json    —— 从 build/bin/ 运行
const std::vector<std::string>& paramsFileCandidates();

/// 按 paramsFileCandidates() 顺序找第一个存在的参数文档。
/// 找不到返回空串（由调用方决定如何报错），成功时返回实际命中的候选路径。
std::string locateParamsFile();

/// 把 paramsFileCandidates() 拼成一行可读文本，供「找不到参数文档」时报错用。
std::string describeParamsSearch();

/// 把单个关节的关键参数格式化成一行可读文本，供启动时打印核对。
std::string describeJoint(const JointParams& params);

} // namespace legs_single

#endif // LEGS_SINGLE_JOINT_PARAMS_H