// P2 关节「纯电机端反馈」闭环测试（B 方案，用于完全排除编码器对闭环的影响）。
//
// 与 tests/p_joint_mit_test_P2.cpp 的唯一实质差别是【反馈来源】：
//   - 原程序：外环 PD 的 (q, dq) 取自关节端 MPT 编码器；
//   - 本程序：外环 PD 的 (q, dq) 由电机 MIT 反馈帧的 position/speed 经
//             「符号 × 1/2 减速比」折算得到，编码器【不进入控制环】。
//
// 折算关系（与 P2 的指令换算互为逆运算，务必保持方向一致）：
//   theta_joint   = joint_to_motor_sign * motor_pos_rad     / motor_output_per_joint
//   dtheta_joint  = joint_to_motor_sign * motor_speed_rad_s / motor_output_per_joint
//   tau_joint     = joint_to_motor_sign * motor_torque_nm   * motor_output_per_joint
//   ↑ 位置/速度是「缩小」（÷2），力矩是「放大」（×2）：减速器降速增矩，由
//     虚功原理 tau_motor*dphi = tau_joint*dtheta 且 dphi = 2*dtheta 必然推出。
//
// 编码器默认全程读取，但只用于「对照与告警」，任何异常都不再中止运动测试：
//   - 记录 encoder_joint_pos / vel，与电机折算值同图对比；
//   - 记录 res_compare = encoder - motor_folded，用于直接观察回差/stick-slip；
//   - 编码器掉线、超时、error 位、与电机折算值偏离过大 → 只打印告警。
//
// 编码器可完全关闭（--no-encoder，或把 settings::enable_encoder 置 false）：
// 此时不打开串口、不标零、不启动采集线程，日志中 5 个编码器列写 nan，
// 用于「把编码器挪到另一台设备上位机单独监测」的实验。
//
// 流程：
//   1. 打开 MPT 编码器（标零 ZERO / 沿用 SKIP），此时编码器仅作对照；
//      —— --no-encoder 时整段跳过；
//   2. 打开单电机 CAN，校验 PT/MIT 模式 0x71=0，读母线电压/错误位/原生位置；
//   3. 通道自检（解抱闸前后各一次探针力矩）；
//   4. 启动对齐校验（用电机折算角，不再用编码器）；
//   5. 200 Hz 控制环：外环 PD 用电机折算 (q, dq) → 关节力矩 → ÷2 → 电机端力矩；
//   6. 日志在原有 15 列后追加 5 列对照数据，供 Draw/plot_p2_motor_feedback.py 绘图。

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <csignal>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>

#include "experiment_io.h"
#include "taihu/motor_controller.h"
#include "taihu/mit_protocol.h"
#include "taihu/mpt_encoder.h"
#include "taihu/log_paths.h"
#include "taihu/socket_can.h"

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

namespace settings
{
    // ===== 现场实验参数：修改后重新编译 =====
    // CAN 接口可用 --can 覆盖（默认 can0）
    const std::string can_interface = "can0";
    // ===== 编码器启用开关 =====
    // true ：编码器全程读取，仅作对照（原行为）。
    // false：完全不碰编码器——不打开串口、不标零、不起采集线程、不参与任何
    //        判据，日志里 5 个编码器列写 nan。用于「把编码器挪到另一台设备
    //        的上位机上单独监测」这类实验，此时 /dev/ttyUSB0 通常已被拔走，
    //        若仍尝试打开会直接抛异常退出。
    // 运行期可用 --no-encoder 覆盖（见 usage），不必为此改源码重编译。
    constexpr bool enable_encoder = true;
    const std::string encoder_device = "/dev/ttyUSB0";
    // 固定轨迹：与原 P2 程序共用同一条 52 s 轨迹（只读，不写）
    const std::string trajectory_name = "p_joint_trajectory_P2";
    // 固定日志：data_logger/measurements/p2_motor_feedback_log.csv（每次覆盖）。
    // 刻意与原程序 p_joint_mit_test_log_P2 区分开，避免互相覆盖对方数据。
    const std::string log_name = "p2_motor_feedback_log";
    constexpr unsigned motor_id = 3; // P2：电机 CAN ID 3
    constexpr int encoder_baud = 2500000;
    // 0x1F = 31 是编码器出厂默认地址；P1/P2 目前都用出厂默认值。
    // 接线时编码器总线上只挂一台，因此两台共用同一地址不冲突。
    constexpr uint8_t encoder_address = 31;
    // 电机减速箱输出端角度 / 关节端角度（P 锥齿轮 1:2）。
    // 本程序把它用于【两个方向】的换算：
    //   关节指令 -> 电机端：tau_motor = sign * tau_joint / ratio（同原程序）
    //   电机端 -> 关节反馈：q_joint = sign * motor_pos / ratio、
    //                       dq_joint = sign * motor_speed / ratio（新增，本程序核心）
    constexpr double motor_output_per_joint = 2.0; // P 锥齿轮 1:2
    // 电机输出端转角与关节端转角的符号关系。
    // P 关节是 1:2 锥齿轮换向副，实测「电机端 +60° -> 关节端 -30°」，
    // 即 theta_joint = -phi_motor / 2。由虚功原理 tau_motor * dphi =
    // tau_joint * dtheta 得 tau_motor = -tau_joint / 2，负号是物理必然。
    // 输出端力矩 = joint_to_motor_sign * 关节端力矩 / motor_output_per_joint。
    // 反过来的电机反馈折算必须用同一符号，否则外环立即变成正反馈。
    constexpr double joint_to_motor_sign = -1.0;
    // 编码器装在关节端，读数就是真实关节角；这里取 +1 表示程序内关节角
    // 与真实机械正方向一致（正指令 = 机械正向 = 编码器读数增大）。
    // 注意：判据不是「电机转正、编码器变小」——那是 P 关节的固有几何，
    // P1 和 P2 都这样。改这个常数必须同步核对 joint_to_motor_sign，
    // 两者符号不一致会形成正反馈，一解抱闸就飞车。
    //
    // ★ 本程序中编码器【不参与控制环】，只用于对照：encoder_direction 仅影响
    //   日志里 encoder_joint_pos/vel 两列的符号，写错不会导致飞车，但会让
    //   res_compare（编码器 − 电机折算）多出一个恒定 2× 偏差，务必保持 +1。
    constexpr double encoder_direction = +1.0;
    // ===== 启动对齐校验 =====
    // 控制环第一拍直接把轨迹首点当作目标发出去（见下方控制循环的
    // rows.front().pos），没有 ramp 也没有软启动。若标零位置与轨迹首点
    // 不一致，第一拍跟踪误差就等于这段偏差，而 max_tracking_error_deg
    // 从第一拍就生效，结果是刚解抱闸就立刻保护停机。
    // 因此进入控制环之前必须先核对「实际关节角」与「轨迹首点」：
    // 超差就直接拒绝运动（此时尚未解抱闸，机器不会被推动）。
    constexpr double startup_align_tolerance_deg = 15.0;
    // ★ 本程序的启动对齐用【电机折算角】判断，不用编码器：用户已确认启动前会
    //   手动把编码器与电机都放到 0 点，因此电机折算角就是关节角的直接度量。
    //   容差仍取 15°，一旦超差就拒绝运动（此时尚未解抱闸，不会推动机器）。
    // 外环参数与电机内部 MIT Kp/Kd 不是同一量纲；这里全部使用关节端单位。
    // 10 s 慢轨迹峰值速度仅 0.589 rad/s（电机端 911 rpm，远低于内部限速），
    // 因此可以把外环刚度提上来；先不加前馈，纯靠 PD 观察跟随能力。
    //
    // 现场实测（kp=32/kd=6）：MIT 力矩字段是模组输出端力矩，关节端 = 输出 × 2。
    // 指令 3.2 Nm 输出对应实测电流 0.411 A，反算转子力矩 0.0366 Nm、经 81:1 得
    // 2.96 Nm 输出，与指令自洽；即驱动器确实出了 6.4 Nm 关节力矩，只是推不动。
    //
    // ===== 分级调参（每级只改下面三个数，重编译后跑一轮）=====
    // 纯 PD 无力矩前馈时，稳态静差 = 静摩擦 Tf / 有效刚度 kp_eff。
    // Tf 已由实测反算确定为 2.31 Nm 关节端（早期按 1.4 Nm 估算偏低 39%，
    // 对应静差律 err[deg] = 132.4 / kp_eff，与 2.31 Nm 精确自洽）。
    // 因此 kp 越大静差越小，但手拨同样角度产生的力矩也越大，越容易撞 6.60 Nm 钳位。
    // 分级推进顺序（kp_joint / kd_joint / safety_scale = kp_eff）：
    //   第1级   5 /  0.5 / 1.0 → kp_eff   5，静差 26.5°，安全余量最大，只做方向与噪声观测
    //   第2级  15 /  1.5 / 1.0 → kp_eff  15，静差  8.8°
    //   第3级  30 /  2.0 / 1.0 → kp_eff  30，静差  4.4°
    //   第4级  60 /  4.0 / 1.0 → kp_eff  60，静差  2.2°
    //   第5级 120 /  8.0 / 1.0 → kp_eff 120，静差  1.1°
    //   第6级 200 / 12.0 / 1.0 → kp_eff 200，静差  0.66°
    // 真实 Tf 由日志反算：Tf = kp_eff * 静差_rad（静差 = |encoder_joint_pos_rad| 稳态值）。
    //
    // ===== 力矩门限放到 6.60 Nm 之后的重新推导（已用实测标定）=====
    // 用两次实测标定出峰值误差模型（精确通过两个实测点，见下）：
    //   e_peak[deg] = 239.1 / kp_eff + 0.331          (R²=1，两点确定)
    //   等效写成功矩：S_P[Nm] = 4.173 + 0.00578 × kp_eff
    // 截距 4.173 Nm 是「不随刚度缩小的固定扰动」（摩擦 2.31 + 重力偏置 0.97
    // + 粘滞 b·ω 在峰值速度处约 0.9），斜率 0.00578 Nm/kp 是回差项贡献。
    // 标定数据：
    //   第5级 kp=120 kd=8 （500 Hz，0→60°→0，11 s）→ 峰值误差 2.323°，
    //         P 峰实测 4.866 Nm，模型 4.173+0.694=4.867 → 误差 0.01%
    //   第6级 kp=200 kd=12（100 Hz 旧日志）      → 峰值误差 1.526°，
    //         P 峰实测 5.268 Nm，模型 4.173+1.156=5.329 → 误差 1.2%
    //
    // 结论一：峰值力矩随 kp 增长很慢（每 +1000kp 仅 +5.8 Nm 的理论斜率下，
    // 实测两点只差 0.039 Nm）。线性外推到 13.2 Nm 需 kp≈1563，远高于
    // 旧设计律 1.10×(2.31+0.01257·kp) 给出的 771。故 771 仍可当作保守上限。
    //
    // 结论二：真正的工程上限由「静差收益递减」决定，约在 320：
    //   120→200 误差 2.32→1.53°（−0.80°）
    //   200→240 误差 1.53→1.33°（−0.20°）
    //   240→320 误差 1.33→1.08°（−0.25°）
    //   320→400 误差 1.08→0.93°（−0.15°）
    //   400→500 误差 0.93→0.81°（−0.12°）
    // 320 之后每级改善已接近编码器噪声与回差的本底，性价比骤降。
    //
    //   第7级 240 / 13.0 / 1.0 → kp_eff 240，静差 0.55°，峰值误差 1.33°，峰值力矩 5.56+0.52=6.08 Nm（46%）
    //   第8级 320 / 15.0 / 1.0 → kp_eff 320，静差 0.41°，峰值误差 1.08°，峰值力矩 6.02+0.60=6.62 Nm（50%）
    //   第9级 400 / 17.0 / 1.0 → kp_eff 400，静差 0.33°，峰值误差 0.93°，峰值力矩 6.48+0.68=7.16 Nm（54%）
    // 第7~9 级的 kd 按「恒定阻尼比」取 kd = 12·√(kp/200)，而不是历史沿用的
    // kd = kp/15。理由：kd/kp 固定时阻尼比 ζ ∝ 1/√kp 会持续下降，kp 越大越振；
    // 恒定 ζ 才是物理正确的标度。按 kd=kp/15，kp=400 时 kd 高达 26.7，
    // D 项噪声力矩 0.13 Nm 尚可，但实测峰值速度误差 0.10 rad/s 会贡献 2.67 Nm，
    // 与 P 项同量级，容易把窄脉冲扰动放大成尖峰。恒定 ζ 方案在 kp=400 给 17。
    //
    // 位置门禁交叉点（撞 13.2 Nm 所需误差 = 13.2/kp_eff）：
    //   kp_eff 240 → 3.15°，320 → 2.36°，400 → 1.89°，全部远小于 10° 门禁，
    //   即力矩钳位永远先触发，max_tracking_error_deg=10 在 ≥76 时已让位于力矩判据。
    // 电流永远不是瓶颈：峰值 7.16 Nm 关节端 = 3.58 Nm 电机端 = 0.50 A，
    // 只占 1.80 A 门限的 28%。
    //
    // 当前处于第 5 级。
    constexpr double kp_joint = 100.0;           // 关节端外环 Kp (Nm/rad)
    constexpr double kd_joint = 0.0;            // 关节端外环 Kd (Nm·s/rad)

    // ===== 关节端摩擦/重力前馈模型（机构物理量，不随轨迹变化）=====
    // 由 tools/compute_feedforward.py 对 v7 辨识轨迹的实测日志做「平台级全局
    // 联合拟合 + 交替迭代」得到，形式为
    //   tau_ff(q, v) = G(q) + Fc0 * sgn(v) + b * v
    //   G(q)         = ff_A*cos(q) + ff_B*sin(q) + ff_C        （重力/不平衡力矩）
    // 拟合质量：重力项 rms 0.0705 Nm，摩擦项 rms 0.0164 Nm（平台均值级），
    // 20 个平台双向实测残差最大 0.176 Nm，说明这组数是逐点成立的物理模型，
    // 而不是把某条轨迹的时间平均折成一个常数。
    //
    // 为什么不填一个标量：常数前馈只在「单向点到点」上有效（改善 76%），
    // 一旦轨迹含换向，Fc0*sgn(v) 两个方向正负抵消、G(q) 的 1.34 Nm 跨度
    // 也跟不住，最优常数退化到 ≈0（实测改善 0.1%，等于没做）。本模型在
    // 同一条往返日志上仍有 35% 改善，且单向段 73.7%。
    //
    // 逐样点残差地板 1.8 Nm（0.32°）不是模型误差，是系统里 4~5 Hz 的机械
    // 极限环（巡航段速度纹波占均值 38%、力矩纹波 24%），任何静态前馈都消
    // 不掉，需要靠增加阻尼或改机械/传动才能改善。
    //
    // 外推边界：辨识数据轨迹速度上限 0.2400 rad/s、位置 ±72°。
    // b*v 是唯一需要外推的项；0°->60°/5s 的峰值速度 0.3927（1.6 倍），
    // 0°->60°/3s 则达 0.6545（2.7 倍），后者建议先不要用。
    // >>> P2 尚未辨识：五项前馈常数必须全部为 0.0 <<<
    // 辨识的前提是前馈力为 0，即控制环里只有 PD 在出力。
    // 若这里填入非零值，跑辨识轨迹时 PD 之外还有模型项在出力，
    // 拟合出来的参数就不是机构本身的物理量。P2 辨识完成后，由 UI 的
    // 「从文档写入」按钮或手工把结果填回这五行。
    constexpr double ff_A = 0.0;   // 重力 cos 分量 (Nm)
    constexpr double ff_B = 0.0;   // 重力 sin 分量 (Nm)
    constexpr double ff_C = 0.0;   // 重力常数分量 (Nm)
    constexpr double ff_Fc = 0.0;  // 库仑摩擦 (Nm)
    constexpr double ff_b = 0.0;   // 粘滞阻尼 (Nm·s/rad)
    // 速度死区 + 到向锁存（latch）。
    // 轨迹速度 |vd| >= 该值时，用它决定库仑项符号；进入死区后不再把库仑项
    // 置零，而是「锁存到达方向」——见 jointFeedforwardTorque 里的实现。
    //
    // 旧实现是死区内把库仑项直接归零，其依据「静止时没有库仑摩擦的符号可判」
    // 是错的：静止时库仑摩擦依然存在，符号由最后一次运动方向决定。归零的
    // 直接后果是驻留段少了整整 ±Fc 的支撑力，静差反而变大。用 P2 的
    // 50/6.0 实测日志（45609 样点、8801 个驻留样点）离线回算：
    //   无前馈          驻留段 mean|e| 3.0505°
    //   死区归零（旧）   驻留段 mean|e| 3.1331°   ← 比不接前馈还差 2.7%
    //   到向锁存（新）   驻留段 mean|e| 0.4518°   ← 改善 85.2%
    // P1 真值前馈同样回算（kp=320）：0.3977° → 0.1076°，改善 73.0%。
    //
    // 死区本身仍必需：五次多项式在起终点 v 恰为 0，若直接 sgn(vd) 会在
    // 噪声驱动下来回翻转 ±Fc，产生 ±5 Nm 方波。锁存把符号冻结在来向上，
    // 同时拿到「无抖振」和「静止不丢库仑支撑」两个好处。
    //
    // 注意：P2 这五项前馈常数现在是 0.0，因此本段逻辑对当前跑测不产生任何
    // 效果（Fc=0 ⇒ 锁存项恒为 0），它纯粹是为辨识完成后填回真值准备的。
    constexpr double ff_velocity_deadband = 0.005; // rad/s
    // 锁存回退判据：进入死区后若跟踪误差超过该值，说明锁存的符号与实际
    // 受力方向不符（典型场景是上电第一拍、或从外部被推动后残留大误差），
    // 此时改用误差符号重新对齐，避免带着错误方向一直顶下去。
    // 0.5° 远大于正常静差（P1 实测 0.11°），因此正常驻留绝不会触发回退，
    // 只在真正的方向性偏差上生效。
    constexpr double ff_latch_realign_deg = 0.5;

    // 旧的手动常数前馈，保留为叠加在模型之上的额外偏置旋钮（默认 0）。
    // 注意它不是「本机构的物理量」，而是针对某条轨迹的经验补偿，
    // 换轨迹必须重调；真正的物理前馈见上面 ff_* 五项。
    constexpr double feedforward_joint_nm = 0.0;
    // ===== 安全执行参数 =====
    // raw_* 是程序按轨迹和反馈计算出的原始值；只有 safe_* 会发送给电机。
    // safety_scale 只作用于控制循环的输出力矩，不作用于 channel 自检探针
    // （探针力矩由 probe_motor_torque_nm 独立给定，见下）。
    // 分级调参时它随 kp_joint 一起配置，用于把有效刚度压到目标值。
    constexpr double safety_scale = 1.00;
    constexpr double max_command_motor_torque_nm = 10.56; // 5060 ±13.2 Nm 的 80%
    // 电流门限故意不跟随力矩门限一起放开，它保持 ±9 A 的 20%。
    // 1.80 A × Kt × 减速比 = 1.80 × 7.209 = 12.98 Nm，恰好等于减速箱额定
    // 13.2 Nm，因此它是「减速箱不会被推坏」的物理兜底。
    // 若按 50% 放到 4.5 A，等效力矩 32.4 Nm = 额定的 2.45 倍，这层兜底就失效了。
    // 与 80% 力矩门限（10.56 Nm 电机端）并存时，10.56 Nm 只需 1.465 A，
    // 仍低于 1.80 A，因此力矩门限先到，电流兜底保持有效（余量 1.23 倍）。
    constexpr double max_feedback_current_a = 1.80; // PT 电流 ±9 A 的 20%
    // 回馈力矩门限必须与发送门限同步：motor_feedback.torque_nm 由实测电流
    // 反算（current_a × 7.209），只要它超限就 sendStop 抱闸。
    // 实测回馈力矩约为指令力矩的 97%，因此若只把发送门限放到 10.56 而这里
    // 仍留 6.60，指令一旦超过 6.80 就会被这道门禁拦下，发送门限的修改完全无效。
    constexpr double max_feedback_motor_torque_nm = 10.56;
    constexpr double max_feedback_motor_speed_rad_s = 9.00; // MIT 速度 ±18 rad/s 的 50%
    // 关节端位置软限位（外环保护）。改成分量形式是为了让 P1/P2 两个程序
    // 共用完全相同的判定代码，只有这里的常数不同。
    // 关节端位置软限位，越界即触发抱闸。
    // 2026-12-06 用户统一口径：P2 机械 -180°~+60°，软限位 -170°~+50°（各内收 10°）。
    // 旧值 -190°~+70°（机械外扩 10°）作废——软限位必须在机械之内，不再外扩。
    constexpr double joint_position_min_deg = -170.0; // 软限位（机械 -180°）
    constexpr double joint_position_max_deg = +50.0;  // 软限位（机械 +60°）
    constexpr double control_hz = 200.0;
    // 编码器轮询是独立线程，按 encoder_hz 跑；控制环仍按 control_hz 跑，
    // 每拍从共享 EncoderState 拷一份最新值（信箱模式，不是队列也不是抽取），
    // 因此「200 Hz 采、200 Hz 用」无需任何额外的分发代码。
    //
    // 注意这里采样率与控制率相同，两个线程各自 sleep_until 自己的 tick，
    // 相位不锁定：控制拍拿到的样点年龄在 0 ~ 5 ms 之间随相位漂移摆动，
    // 而不是像 500 Hz 采样时那样稳定 ≤ 2 ms。这是 500→200 Hz 的主要代价，
    // 换来的是采样率与控制率 1:1，消除了 500/200 = 2.5:1 的分频伪迹
    // （实测偶数拍力矩效率 0.8136 / 奇数拍 1.1951，比值 ≈ 1.5，相位全程锁定）。
    //
    // 历史对照（100 Hz 采样 / 200 Hz 控制，2:1）实测 1870 条日志里关节位置
    // 只有 761 个不同值，即 59.3% 的控制拍拿到的是上一拍的旧样点。
    constexpr double encoder_hz = 200.0;
    constexpr double print_hz = 20.0;
    // ===== 速度估计：相邻帧差分 + 3 点中值 + 一阶 IIR =====
    // 编码器速度由差分得到，噪声随差分基线缩短而放大：σ_v = σ_θ / dt。
    // 实测静止段角度噪声约 1.4e-4 rad，比 24 bit 的 LSB（3.7e-7 rad）大 370 倍，
    // 说明噪声来自传感器与机械振动而非量化，因此「缩短 dt」必然放大噪声。
    // 这里当前基线就是相邻帧（200 Hz 下 dt = 5 ms），不再跨帧拉长：
    // 200 Hz 下若仍跨 3 帧，基线会变成 15 ms，速度滞后多出 5 ms，
    // 而 kd 通道对相位滞后比对方差敏感得多（见下）。
    // 12 组随机种子、σ_θ=1.4e-4 rad 的仿真结果（噪声 RMS / kd=15 力矩抖动）：
    //   相邻帧 @100Hz（最早一版）        0.0053 rad/s   0.079 Nm
    //   跨3帧   @500Hz（上一版）         0.0045 rad/s   0.067 Nm
    //   相邻帧 @200Hz（当前实现）        0.0080 rad/s   0.120 Nm
    // 噪声比上一版高 78%，但力矩抖动仍只有 0.12 Nm（关节端），
    // 相对 13.2 Nm 的力矩门限可以忽略；反过来说 200 Hz 下跨 3 帧虽然
    // 能把噪声压到 0.0033 rad/s，却要多付 5 ms 滞后，不划算。
    // 这里的截止频率是一阶 IIR 的时间常数，始终等于 1/(2*pi*fc)，
    // 与采样率无关（alpha 由 lowPassAlpha(dt, fc) 按实际 dt 现算），
    // 所以变采样率不需要改这个数（200 Hz 下 fc=50 时 alpha≈0.6110）。
    //
    // 10 Hz → 50 Hz 的依据（本机 P2 实测日志 10401 帧 / 52 s 离线复算）。
    // 方法：日志列 5 是控制器真实输出，用 alpha(10) 反解出 IIR 前的中值序列，
    // 再用 alpha(50) 正向重滤（反解→重滤回 10 Hz 的保真度 1.1e-16 rad/s，
    // 即无实现差异）。静止判据为「连续 30 帧编码器峰峰值 < 0.022°」，n=1288。
    //   fc    alpha    理论群延迟  静止std     kd=8抖动   运动偏差RMS   |τ|峰值  |τ|>6
    //   10   0.2391    15.92 ms   0.0716°/s   0.01000 Nm   3.1620°/s   18.156    231
    //   30   0.4852     5.31 ms   0.1081°/s   0.01509 Nm   1.4758°/s   18.133    225
    //   50   0.6110     3.18 ms   0.1226°/s   0.01712 Nm   0.9799°/s   18.123    222
    // 提高截止频率会让静止噪声变大（+71%），但绝对量只有 0.01712 Nm，
    // 占 13.2 Nm 关节端钳位的 0.13%，可以忽略；换来的却是中值+IIR 两级
    // 纯滤波滞后从 20.0 ms 降到 8.2 ms，运动段速度偏差 RMS 降到 31%。
    // 轨迹主频只有 0.133 Hz，IIR 在 10 Hz 时对该频率幅值衰减仅 0.009%、
    // 纯粹白亏 15.9 ms 相位，因此压低截止频率在本项目里没有任何收益。
    //
    // 注意：力矩尖峰与速度滞后无关。10 Hz → 50 Hz 只把 |τ| 峰值从 18.156
    // 改到 18.123（降 0.18%），尖峰的根因是传动链滑移（见滑移门禁），
    // 不要指望调这个参数能压掉尖峰。
    // 2026-12-06：50 → 10 Hz，同步 params/legs_joint_params.json 的
    // 2026-12-05 抖动事故整改（压制 9~13Hz 振荡频段的 kd 能量注入）。
    // 上方 10→50 的离线复算结论保留作历史依据；现场安全整改优先。
    constexpr double velocity_filter_cutoff_hz = 10.0;
    // 编码器每帧 5 ms（200 Hz）。单次接收预算仍取 6 ms 没有改：
    // 固定帧数间隔的旧依据是「3 个 500 Hz 周期」，在 200 Hz 下 6 ms 只等于
    // 1.2 个周期，余量从 3 倍降到 1.2 倍；但实测单次事务 RTT max = 0.82 ms
    // （10 s 长跑 79,832 次），6 ms 仍有 7 倍绝对余量，够用。
    // 旧值 50 ms 是按 100 Hz 定的，会把编码器线程的长阻塞直接转成控制环的
    // 陈旧反馈（100 Hz 时实测 74 次 >15 ms 卡顿、累计阻塞 1.80 s / 9.35 s =
    // 19.3%，正是这个超时造成的），因此保持收紧后的 6 ms。
    // 缩短超时不会残留半帧：sendReadRequest() 内部先 port_.drain() 清空 RX。
    constexpr int encoder_receive_timeout_ms = 6;
    // 样点年龄门限。200 Hz 下正常年龄 ≤ 5 ms（两个线程同频但相位不锁定，
    // 最坏情况就是整整一帧；编码器线程一旦被阻塞，年龄会立刻涨到
    // 单次超时 6 ms + 下一帧 5 ms ≈ 11 ms，仍远低于本门限）。
    // 取 50 ms = 10 个编码器周期，与下面 max_consecutive_encoder_errors 的
    // 「容忍 50 ms 瞬态」是同一把尺子：两者谁先到都是 50 ms 停一次。
    // 旧值 0.5 s 等于容忍 100 帧坏样点，属于「电机早就该停却还在按陈旧角度
    // 算力矩」，因此按时间尺度收紧到 50 ms。
    constexpr double feedback_timeout_s = 0.05;
    // MPT 偶发单帧状态错误时保留上一有效样点；连续错误达到该数量才停机。
    // 该门限要按「容忍时长」而不是「帧数」来定：200 Hz 下必须收到 10 帧
    // 才是同样的 50 ms，否则同样的瞬态错误会被提前触发停机。
    constexpr int max_consecutive_encoder_errors = 10;
    // 保护的是轨迹跟踪误差 |期望关节位置 - 实际关节位置|，不是实际位置相对零位的绝对值。
    // 分级调参时逐步收紧；当前第 5 级仍保留 10° 门禁。
    // 注意它与力矩钳位谁先触发：手拨误差 e 时关节力矩 = kp_eff * e，
    // 撞 6.60 Nm 电机端（= 13.2 Nm 关节端）所需误差 = 13.2 / kp_eff。
    //   第1级 kp_eff=  5 → 需 151°，位置门禁 10° 永远先触发，物理上不可能动关节
    //   第3级 kp_eff= 30 → 需 25.2°，位置门禁 10° 仍先触发
    //   第5级 kp_eff=120 → 需  6.3°，力矩钳位先触发
    //   第6级 kp_eff=200 → 需  3.8°，力矩钳位先触发
    //   第8级 kp_eff=320 → 需  2.4°，力矩钳位先触发
    // 因此现有 10° 门禁在 kp_eff ≥ 76 时由力矩钳位接管，不需要随门限放宽而改动。
    // 但要注意：正常跟踪峰值力矩实测仅 5.25 Nm，撞 13.2 Nm 需要 2.5 倍扰动，
    // 所以第 7 级以上的 10° 门禁实际保护的是「轨迹丢失/编码器假值」这类
    // 会让误差瞬间跑到几十度的故障，而不是常规超调。
    constexpr double max_tracking_error_deg = 10.0;
    // 电机反馈走 CAN 且与控制同频，几乎每帧都能收到，保持严格阈值。
    constexpr double motor_feedback_timeout_s = 0.15;
    constexpr double startup_timeout_s = 1.0;
    constexpr double zero_tolerance_deg = 2.0;

    // ===== 通道自检探针（与 safety_scale 解耦）=====
    // 探针只用来确认"给力矩能不能测到电流"，它是诊断而不是控制指令，
    // 因此不乘 safety_scale——否则调大的 safety_scale 会连带把探针力矩放大。
    //
    // 取 0.20 Nm 模组端 = 0.40 Nm 关节端，低于静摩擦起动阈值（实测 Tf = 2.31 Nm），
    // 自检期间关节不会动（旧版取 1.0 Nm/2.0 Nm 会真的带动关节几度）。
    // 判定改用均值差分：先零力矩空采一个基线窗口，再施加探针力矩，
    // 比较两窗均值差。噪声按 1/sqrt(N) 收敛，用本轮真实日志重算：120 点时
    // SE=0.00083 A，0.20 Nm 预期 0.0277 A → 33σ、超 6σ 门限 5.6 倍；
    // 而旧版"单点峰值 > 0.02 A"会被实测 0.033 A 的噪声直接淹没、永远误报通过。
    constexpr double probe_motor_torque_nm = 0.20;
    constexpr double probe_window_s = 0.6;      // 基线窗与探针窗各 0.6 s
    constexpr double probe_snr_threshold = 6.0; // 判据：均值差 > 6 × 均值标准误
}

namespace
{
    volatile std::sig_atomic_t stop_requested = 0;
    void onSignal(int) { stop_requested = 1; }

    constexpr double kPi = 3.14159265358979323846;

    // 关节端摩擦/重力前馈的实时计算。逐拍用轨迹的位置与速度算，因此换任何
    // 轨迹都自动适配，不需要重新辨识（这是「辨识机构物理量」的意义所在）。
    // 库仑项符号用到向锁存：速度在死区外时用速度定号，进入死区后保持上一次
    // 的运动方向不变（静止时库仑摩擦仍然存在，符号由来向决定），只有当跟踪
    // 误差大到超过 ff_latch_realign_deg 时才按误差符号重新对齐。
    double jointFeedforwardTorque(double target_pos, double target_vel,
                                  double error_rad = 0.0)
    {
        static double latch_sign = +1.0;
        if (target_vel >= settings::ff_velocity_deadband)
        {
            latch_sign = +1.0;
        }
        else if (target_vel <= -settings::ff_velocity_deadband)
        {
            latch_sign = -1.0;
        }
        else if (std::abs(error_rad) > settings::ff_latch_realign_deg * kPi / 180.0)
        {
            latch_sign = (error_rad > 0.0) ? +1.0 : -1.0;
        }
        return settings::ff_A * std::cos(target_pos) +
               settings::ff_B * std::sin(target_pos) +
               settings::ff_C +
               settings::ff_Fc * latch_sign +
               settings::ff_b * target_vel;
    }

    struct EncoderState
    {
        bool valid = false;
        bool error = false;
        double angle_rad = 0.0;      // 解包后的关节端连续角度
        double velocity_rad_s = 0.0; // 由编码器样点差分得到
        double raw_angle_deg = 0.0;
        uint8_t status = 0;
        Clock::time_point stamp{};
        int consecutive_failures = 0; // 连续读取失败次数，用于区分掉线与偶发抖动
        int consecutive_errors = 0;   // 编码器返回 error 位的连续次数
        std::string last_error;
    };

    // 编码器运行时容器：把「串口 / 驱动对象 / 信箱 / 采集线程」打包，
    // 由 enabled 决定整体是否存在。
    //
    // 这样做的唯一目的是让 --no-encoder 时【完全不存在】线程对象：
    // std::thread 未 joinable 时 join()/析构都不会有副作用，但若把
    // 「是否启动」散落在 20 多处 if 里，很容易漏掉某个提前 return 路径
    // 而去 join 一个从未启动的线程。这里 join() 内部自带 joinable 判定，
    // 调用点不需要关心是否启用。
    bool readEncoderLoop(taihu::MptEncoder &encoder, std::mutex &mutex,
                         EncoderState &state, std::atomic<bool> &stop);

    struct EncoderRuntime
    {
        bool enabled = false;
        // 串口与驱动必须在 join() 之前析构，而线程又必须在它们之前停下，
        // 因此用 optional + 明确的 stopAndJoin() 顺序管理生命周期。
        std::optional<taihu::Rs485Port> port;
        std::optional<taihu::MptEncoder> encoder;
        std::mutex mutex;
        EncoderState state{};
        std::thread thread;

        bool start(std::string *error)
        {
            port.emplace();
            if (!port->open(settings::encoder_device, settings::encoder_baud, error))
            {
                port.reset();
                return false;
            }
            encoder.emplace(*port, taihu::MptEncoder::Protocol::BUS,
                            settings::encoder_address,
                            taihu::MptEncoder::Output::Single24);
            enabled = true;
            return true;
        }

        /// 启动采集线程。必须在 start() 成功、标零完成之后调用。
        void startSampling(std::atomic<bool> &stop)
        {
            if (!enabled || thread.joinable())
                return;
            thread = std::thread(readEncoderLoop, std::ref(*encoder),
                                 std::ref(mutex), std::ref(state), std::ref(stop));
        }

        /// 幂等：未启用、未启动、已 join 过都安全。
        void join()
        {
            if (thread.joinable())
                thread.join();
        }
    };

    // 电机端反馈折算到关节端的统一载体（本程序的控制环反馈源）。
    // 与 EncoderState 保持同构，便于控制环里两路数据写法一致、便于对照。
    struct MotorFoldedState
    {
        bool valid = false;
        double angle_rad = 0.0;      // sign * motor.position_rad / ratio
        double velocity_rad_s = 0.0; // sign * motor.speed_rad_s / ratio（滤波后）
        double raw_velocity_rad_s = 0.0;   // 滤波前的原始折算速度
        double torque_nm = 0.0;      // sign * motor.torque_nm * ratio（观测用）
        double motor_position_rad = 0.0; // 原始电机输出端位置，便于日志核对
        double motor_speed_rad_s = 0.0;  // 原始电机输出端速度
        Clock::time_point stamp{};
    };

    // 电机反馈 → 关节端折算。
    // 位置/速度除以减速比（2.0），力矩乘以减速比，三者再统一乘 joint_to_motor_sign。
    // 力矩之所以反向乘，是因为减速器「降速增矩」：tau_motor * dphi =
    // tau_joint * dtheta，而 dphi = 2 * dtheta，故 tau_joint = 2 * tau_motor。
    MotorFoldedState foldMotorToJoint(const taihu::MitFeedback &fb,
                                      Clock::time_point stamp)
    {
        MotorFoldedState s;
        s.valid = true;
        s.angle_rad = settings::joint_to_motor_sign * fb.position_rad /
                      settings::motor_output_per_joint;
        s.raw_velocity_rad_s = settings::joint_to_motor_sign * fb.speed_rad_s /
                               settings::motor_output_per_joint;
        s.velocity_rad_s = s.raw_velocity_rad_s; // 由调用方按需滤波后覆盖
        s.torque_nm = settings::joint_to_motor_sign * fb.torque_nm *
                      settings::motor_output_per_joint;
        s.motor_position_rad = fb.position_rad;
        s.motor_speed_rad_s = fb.speed_rad_s;
        s.stamp = stamp;
        return s;
    }

    double wrapRad(double x)
    {
        constexpr double pi = 3.14159265358979323846;
        constexpr double two_pi = 2.0 * pi;
        x = std::fmod(x + pi, two_pi);
        if (x < 0.0)
            x += two_pi;
        return x - pi;
    }

    // 3 点中值：去掉单帧跳变尖刺，不影响常值斜率。
    double median3(double a, double b, double c)
    {
        return std::max(std::min(a, b), std::min(std::max(a, b), c));
    }

    // 一阶 IIR 低通系数：alpha = dt / (RC + dt)，RC = 1/(2*pi*fc)。
    // 用实际 dt 计算而不是固定 alpha，采样周期抖动时等效截止频率保持不变。
    double lowPassAlpha(double dt, double cutoff_hz)
    {
        if (dt <= 0.0 || cutoff_hz <= 0.0)
            return 1.0;
        const double rc = 1.0 / (2.0 * kPi * cutoff_hz);
        return std::clamp(dt / (rc + dt), 0.0, 1.0);
    }

    bool read8ByteMode(taihu::CanInterface &can, unsigned id, uint32_t &mode)
    {
        can.drain();
        taihu::CanFrame q{};
        q.id = id;
        q.dlc = 1;
        q.data[0] = 0x71;
        if (!can.send(q))
            return false;
        const auto deadline = Clock::now() + std::chrono::milliseconds(500);
        while (Clock::now() < deadline && !stop_requested)
        {
            taihu::CanFrame f{};
            if (!can.receive(f, 20))
                continue;
            if (f.id == id && !f.is_extended && f.dlc == 5 && f.data[0] == 0x71)
            {
                mode = static_cast<uint32_t>(f.data[1]) |
                       (static_cast<uint32_t>(f.data[2]) << 8) |
                       (static_cast<uint32_t>(f.data[3]) << 16) |
                       (static_cast<uint32_t>(f.data[4]) << 24);
                return true;
            }
        }
        return false;
    }

    // 协议设置项规定：0x71=0 为人型接口 PT/MIT，0x71=1 为轮廓位置。
    // 写入没有应答，因此发送后必须再读回确认。
    bool setMitMode(taihu::CanInterface &can, unsigned id)
    {
        can.drain();
        taihu::CanFrame w{};
        w.id = id;
        w.dlc = 5;
        w.data[0] = 0x71;
        w.data[1] = 0;
        if (!can.send(w))
            return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        uint32_t mode = 0;
        return read8ByteMode(can, id, mode) && mode == 0;
    }

    void sendStop(taihu::CanInterface &can, unsigned id)
    {
        taihu::CanFrame f{};
        f.id = id;
        f.dlc = 1;
        f.data[0] = 0x02;
        if (!can.send(f))
            std::cerr << "停止帧发送失败，请使用现场急停\n";
    }

    bool readMotorFeedback(taihu::CanInterface &can, unsigned id,
                           const taihu::MitModel &model,
                           taihu::MitFeedback &latest,
                           Clock::time_point &stamp)
    {
        bool got = false;
        taihu::CanFrame f{};
        for (int i = 0; i < 32 && can.receive(f, 0); ++i)
        {
            if (f.id != id || f.is_extended || f.dlc != 8 || f.data[0] != 1)
                continue;
            taihu::MitFeedback decoded{};
            if (taihu::unpackMitFeedback(model, f, decoded))
            {
                latest = decoded;
                stamp = Clock::now();
                got = true;
            }
        }
        return got;
    }

    // 结论性自检：给一个已知能产生电流的小力矩，用反馈电流判断驱动器输出级是否真的在工作。
    //
    // 这比"看 0x71 回读"可靠得多——0x71 只是 8 字节模式选择，与使能无关；
    // 去使能时命令照常被接收、反馈照常回读，唯一能区分的是电流有没有真的流出。
    // 0x0A 错误位定义，来源：docs/腿臂状态反馈与状态码说明.md 附录 A（出自官方协议表）。
    // 只列已定义的位，未定义位按原始十六进制显示。
    std::string decodeErrorBits(uint32_t bits)
    {
        std::string text;
        struct Entry
        {
            uint32_t mask;
            const char *name;
        };
        static const Entry kTable[] = {
            {0x00000001u, "内部软件错误"},
            {0x00000002u, "过压"},
            {0x00000004u, "欠压"},
            {0x00000010u, "启动错误"},
            {0x00000020u, "速度反馈错误"},
            {0x00000040u, "过流"},
            {0x00000080u, "软件错误"},
            {0x00010000u, "编码器通讯错误"},
            {0x00020000u, "电机温度过高"},
            {0x00040000u, "电路板温度过高"},
            {0x00080000u, "驱动芯片错误"},
        };
        uint32_t covered = 0;
        for (const auto &e : kTable)
        {
            if ((bits & e.mask) == 0)
                continue;
            covered |= e.mask;
            if (!text.empty())
                text += ", ";
            text += e.name;
        }
        const uint32_t unknown = bits & ~covered;
        if (unknown != 0)
        {
            char tail[48];
            std::snprintf(tail, sizeof(tail), "%s未定义位 0x%08X",
                          text.empty() ? "" : ", ", unknown);
            text += tail;
        }
        if (text.empty())
            text = "无";
        return text;
    }

    // 标定来自现场 run5 实测：0.386 Nm(模组端) → 0.0505 A，即 I ≈ tau / (81×0.089)。
    //
    // 判据说明（为什么不能再用"单点峰值 > 固定门限"）：
    //   实测电流噪声峰值 0.033 A、标准差 0.0091 A，而旧门限只有 0.02 A，
    //   噪声必然越过门限 → 无论驱动器是否出力都报"通过"，自检形同虚设。
    // 现改为均值差分：同一窗口内电流是白噪声，均值标准误 = std / sqrt(N)。
    //   0.6 s @200 Hz = 120 点 → SE ≈ 0.00083 A（实测单点 std 0.00910 A）
    //   0.20 Nm 探针预期电流 0.0277 A → 信噪比 33σ，超 6σ 门限 5.6 倍
    //   判据取 6×SE；离线蒙试 2000 次零力矩双窗假阳性为 0。
    struct PowerProbe
    {
        bool alive = false;
        double base_mean = 0.0;  // 零力矩基线窗电流均值（含驱动器 DC 偏置）
        double probe_mean = 0.0; // 施加探针力矩窗电流均值
        double delta = 0.0;      // probe_mean - base_mean
        double std_error = 0.0;  // 均值差的标准误
        double threshold = 0.0;  // delta 需要超过的门限
        double expected = 0.0;   // 按探针力矩换算的预期电流增量
        double snr = 0.0;        // delta / std_error
    };

    // 在一个窗口内以 hz 频率发送固定力矩并采集电流，返回均值与标准差。
    bool collectCurrentWindow(taihu::CanInterface &can, unsigned id, const taihu::MitModel &model,
                              double torque_nm, double seconds, double hz,
                              double &mean_a, double &std_a, std::size_t &count)
    {
        const auto period = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(1.0 / hz));
        taihu::MitFeedback feedback{};
        auto stamp = Clock::now();
        auto tick = Clock::now();
        const auto deadline = tick + std::chrono::duration_cast<Clock::duration>(
                                         std::chrono::duration<double>(seconds));
        double sum = 0.0;
        double sum_sq = 0.0;
        count = 0;
        while (Clock::now() < deadline && !stop_requested)
        {
            const auto frame = taihu::packMitCommand(model, id, 0.0, 0.0, 0.0, 0.0, torque_nm);
            if (!can.send(frame))
                break;
            if (readMotorFeedback(can, id, model, feedback, stamp))
            {
                sum += feedback.current_a;
                sum_sq += feedback.current_a * feedback.current_a;
                ++count;
            }
            tick += period;
            if (tick < Clock::now())
                tick = Clock::now() + period;
            std::this_thread::sleep_until(tick);
        }
        if (count == 0)
            return false;
        const double n = static_cast<double>(count);
        mean_a = sum / n;
        // 总体方差；单点噪声的 std 同时用于估计均值标准误。
        const double var = std::max(0.0, sum_sq / n - mean_a * mean_a);
        std_a = std::sqrt(var);
        return true;
    }

    PowerProbe probeTorque(taihu::CanInterface &can, unsigned id, const taihu::MitModel &model,
                           double torque_nm, double seconds, double hz)
    {
        PowerProbe result;
        result.expected = std::abs(torque_nm) / (model.gear_ratio * model.kt_nm_per_a);

        double base_mean = 0.0;
        double base_std = 0.0;
        double probe_mean = 0.0;
        double probe_std = 0.0;
        std::size_t base_count = 0;
        std::size_t probe_count = 0;
        if (!collectCurrentWindow(can, id, model, 0.0, seconds, hz,
                                  base_mean, base_std, base_count) ||
            !collectCurrentWindow(can, id, model, torque_nm, seconds, hz,
                                  probe_mean, probe_std, probe_count))
        {
            return result; // 一帧反馈都没收到 → alive 保持 false
        }

        result.base_mean = base_mean;
        result.probe_mean = probe_mean;
        result.delta = probe_mean - base_mean;
        // 两窗独立，均值差方差 = 各自方差之和，再除样本数。
        const double var_diff = base_std * base_std / static_cast<double>(base_count) +
                                probe_std * probe_std / static_cast<double>(probe_count);
        result.std_error = std::sqrt(std::max(0.0, var_diff));
        result.threshold = settings::probe_snr_threshold * result.std_error;
        result.snr = (result.std_error > 0.0) ? result.delta / result.std_error : 0.0;
        // 三重判据：均值差超过噪声门限、方向与探针力矩同号、且不低于预期值的 25%。
        // 25% 的下限挡住"噪声偶然同向"的情况，又不把驱动器的力矩标定误差当故障。
        result.alive = result.delta > result.threshold && result.delta > 0.0 &&
                       result.delta > 0.25 * result.expected;
        return result;
    }

    bool readEncoderLoop(taihu::MptEncoder &encoder, std::mutex &mutex,
                         EncoderState &state, std::atomic<bool> &stop)
    {
        bool initialized = false;
        double previous_wrapped = 0.0;
        double unwrapped = 0.0;
        Clock::time_point previous_stamp{};
        // ===== 速度估计：相邻帧差分 + 3 点中值 + 一阶 IIR =====
        // 只保存最近 kVelocityHistory 个「已解缠」角度，差分跨 kVelocityBaselineFrames
        // 帧进行。基线固定为 1 帧（相邻帧差分），原因见
        // settings::velocity_filter_cutoff_hz 处的推导：200 Hz 下相邻帧的 dt 已经是
        // 5 ms，再跨帧拉长基线只会多付相位滞后，而 kd 通道对方差远不如对滞后敏感。
        constexpr int kVelocityBaselineFrames = 1;
        constexpr int kVelocityHistory = kVelocityBaselineFrames + 1;
        // 角度与时间戳成对保存，基线时间用两端样点的真实时间差，
        // 不用「最近一帧 dt × 帧数」估算——偶发慢帧会让后者把速度算小。
        double angle_history[kVelocityHistory] = {};
        Clock::time_point stamp_history[kVelocityHistory] = {};
        int angle_history_count = 0;
        int angle_history_head = 0; // 指向最新一个元素
        double raw_velocity_prev1 = 0.0;
        double raw_velocity_prev2 = 0.0;
        int raw_velocity_count = 0;
        double filtered_velocity = 0.0;
        const auto period = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(1.0 / settings::encoder_hz));
        auto tick = Clock::now();

        while (!stop.load() && !stop_requested)
        {
            taihu::MptEncoder::Sample sample{};
            // 接收预算与采样周期绑定（见 settings::encoder_receive_timeout_ms）。
            // 必须分开调用：sendReadRequest() 成功时才把 pending_ 置位，而
            // receiveSample() 的第一句就会清 pending_。若写成 && 短路，发送失败时
            // 本次 receiveSample 不会执行，但 pending_ 本就没被置位，因此不会永久
            // 卡死；真正需要避免的是发送失败后把 last_error 当成"帧错误"记下。
            const bool sent = encoder.sendReadRequest();
            const bool received = sent && encoder.receiveSample(
                                              sample, settings::encoder_receive_timeout_ms);
            if (received && sample.error)
            {
                // 错误帧的角度数据不可信：保留上一有效位置、速度和时间戳，
                // 只累计错误次数。控制线程会在连续错误达到门限后停机。
                std::lock_guard<std::mutex> lock(mutex);
                state.error = true;
                state.status = sample.status;
                ++state.consecutive_errors;
                state.consecutive_failures = 0;
                state.last_error = "编码器状态错误";
            }
            else if (received)
            {
                const double wrapped = wrapRad(sample.angle_deg * kPi / 180.0);
                if (!initialized)
                {
                    initialized = true;
                    previous_wrapped = wrapped;
                    unwrapped = wrapped;
                    previous_stamp = sample.stamp;
                    // 初始时把所有历史槽都填成同一个角度和同一时间戳，
                    // 等效速度为 0，且基线时间不会退化为 0 导致除零。
                    for (int i = 0; i < kVelocityHistory; ++i)
                    {
                        angle_history[i] = unwrapped;
                        stamp_history[i] = sample.stamp;
                    }
                    angle_history_count = 1;
                    angle_history_head = 0;
                }
                else
                {
                    const double dt = std::chrono::duration<double>(sample.stamp - previous_stamp).count();
                    const double delta = wrapRad(wrapped - previous_wrapped);
                    unwrapped += delta;
                    previous_wrapped = wrapped;
                    previous_stamp = sample.stamp;
                    // 先把这个新样点推入环形缓冲，再按固定基线回看。
                    angle_history_head = (angle_history_head + 1) % kVelocityHistory;
                    angle_history[angle_history_head] = unwrapped;
                    stamp_history[angle_history_head] = sample.stamp;
                    if (angle_history_count < kVelocityHistory)
                        ++angle_history_count;
                    if (dt > 1e-3 && angle_history_count == kVelocityHistory)
                    {
                        // 编码器直接安装在关节端，读数本身就是关节角，不能再除 1:2 锥齿轮比。
                        // motor_output_per_joint 只用于「关节指令 -> 电机输出端」的幅值换算，
                        // 坐标系符号由 encoder_direction 与 joint_to_motor_sign 两个常数承担。
                        // 用固定帧数间隔而不是固定时间来取基线：帧数固定则每次差分的
                        // 噪声抑制程度一致，不会因为偶发慢帧让速度突然变毛刺。
                        const int oldest_index =
                            (angle_history_head + kVelocityHistory - kVelocityBaselineFrames) %
                            kVelocityHistory;
                        const double baseline_delta =
                            settings::encoder_direction *
                            (unwrapped - angle_history[oldest_index]);
                        const double baseline_dt =
                            std::chrono::duration<double>(sample.stamp - stamp_history[oldest_index]).count();
                        // baseline_dt 为 0 说明这批样点时间戳相同（适配器批量送达），
                        // 此时差分没有意义，跳过本次速度更新、保留上一有效值。
                        if (baseline_dt > 1e-4)
                        {
                            const double raw_velocity = baseline_delta / baseline_dt;
                            const bool first_sample = (raw_velocity_count == 0);
                            // 窗口未填满时直接用最新值，避免起步阶段被 0 拉偏。
                            double denoised = raw_velocity;
                            if (raw_velocity_count >= 2)
                                denoised = median3(raw_velocity_prev2, raw_velocity_prev1, raw_velocity);
                            raw_velocity_prev2 = raw_velocity_prev1;
                            raw_velocity_prev1 = raw_velocity;
                            if (raw_velocity_count < 2)
                                ++raw_velocity_count;
                            // IIR 的时间步长必须用「滤波器实际更新间隔」，也就是每帧一次的 dt，
                            // 不能用 baseline_dt：两者长度不同时（例如跨帧差分），若按 baseline_dt
                            // 取 alpha 再按每帧迭代，等效截止频率会漂走，滤波变弱、噪声反而更大。
                            // 当前基线等于相邻帧，两者数值相同，这一区分仍要保留以防日后改动。
                            filtered_velocity =
                                first_sample
                                    ? denoised
                                    : filtered_velocity +
                                          lowPassAlpha(dt, settings::velocity_filter_cutoff_hz) *
                                              (denoised - filtered_velocity);
                            std::lock_guard<std::mutex> lock(mutex);
                            state.velocity_rad_s = filtered_velocity;
                        }
                    }
                }
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    state.valid = true;
                    state.error = sample.error;
                    state.angle_rad = settings::encoder_direction * unwrapped;
                    state.raw_angle_deg = sample.angle_deg;
                    state.status = sample.status;
                    state.stamp = sample.stamp;
                    state.consecutive_failures = 0;
                    state.consecutive_errors = 0;
                    state.last_error.clear();
                }
            }
            else
            {
                std::lock_guard<std::mutex> lock(mutex);
                // 保留上一次的 angle/velocity/stamp，只累计失败次数并记录原因；
                // 由控制循环用 stamp 年龄判定是否真的掉线，避免单次抖动就中止。
                ++state.consecutive_failures;
                state.last_error = sent ? encoder.lastError() : "发送读取请求失败：" + encoder.lastError();
            }
            tick += period;
            if (tick < Clock::now())
                tick = Clock::now() + period;
            std::this_thread::sleep_until(tick);
        }
        return initialized;
    }

    std::string nextLogPath()
    {
        return taihu::experiment::overwrite(
                   taihu::log_paths::mitMeasurementFile(settings::log_name))
            .string();
    }

    void usage()
    {
        std::cout
            << "P关节编码器 + MIT 联调测试\n"
            << "默认参数在源文件顶部 settings 中修改，可用下列参数覆盖。\n"
            << "不加 --execute 时只检查轨迹，不访问编码器/CAN。\n"
            << "--execute       实机：先确认是否重新标零，再输入 RUN 开始运动\n"
            << "--can <iface>   覆盖 CAN 接口名（默认 " << settings::can_interface << "）\n"
            << "--id <1-127>    覆盖电机 CAN ID（默认 " << settings::motor_id << "）\n"
            << "--no-zero       跳过编码器标零（沿用已有零点，不写编码器 Flash）\n"
            << "--no-encoder    完全不访问编码器：不开串口、不标零、不启动采集线程，\n"
            << "                日志中 5 个编码器列写 nan。用于把编码器挪到另一台\n"
            << "                设备上位机单独监测的实验。与 --zero-only 互斥。\n"
            << "--zero-only     只执行编码器标零和读回，不解抱闸运动\n"
            << "--skip-unlock   跳过 0x1C 电流=0 解抱闸，仅用 MIT 力矩帧（A/B 对照用）\n"
            << "\n通道自检：解抱闸前后各做一次。零力矩基线窗与探针窗各 "
            << settings::probe_window_s << " s，\n"
            << "探针力矩固定 " << settings::probe_motor_torque_nm
            << " Nm 模组端（不乘 safety_scale，低于关节静摩擦，不会带动关节），\n"
            << "判据为两窗电流均值差 > " << settings::probe_snr_threshold << " 倍均值标准误。\n"
            << "\n分级调参：改源文件顶部 kp_joint / kd_joint / max_tracking_error_deg 后重编译。\n";
    }
}

int main(int argc, char **argv)
{
    bool execute = false;
    bool zero_only = false;
    bool skip_unlock = false;
    bool zero_motor = true;
    bool encoder_on = settings::enable_encoder;
    std::string can_interface = settings::can_interface;
    unsigned motor_id = settings::motor_id;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        auto next = [&]() -> std::string
        {
            if (++i >= argc)
                throw std::runtime_error("缺少参数值：" + arg);
            return argv[i];
        };
        if (arg == "--execute")
            execute = true;
        else if (arg == "--zero-only")
            zero_only = true;
        else if (arg == "--skip-unlock")
            skip_unlock = true;
        else if (arg == "--no-zero")
            zero_motor = false;
        else if (arg == "--no-encoder")
            encoder_on = false;
        else if (arg == "--can")
            can_interface = next();
        else if (arg == "--id")
        {
            unsigned parsed = 0;
            try
            {
                parsed = static_cast<unsigned>(std::stoul(next()));
            }
            catch (const std::exception &)
            {
                std::cerr << "--id 需要 1~127 的整数\n";
                return 2;
            }
            if (parsed < 1 || parsed > 127)
            {
                std::cerr << "--id 超出 1~127：" << parsed << "\n";
                return 2;
            }
            motor_id = parsed;
        }
        else if (arg == "--help" || arg == "-h")
        {
            usage();
            return 0;
        }
        else
        {
            std::cerr << "未知参数：" << arg << "\n";
            usage();
            return 2;
        }
    }

    // --zero-only 的唯一作用是给编码器标零；关掉编码器后它没有任何可做的事，
    // 静默忽略会让人误以为标零成功了，因此直接拒绝。
    if (zero_only && !encoder_on)
    {
        std::cerr << "--zero-only 只用于编码器标零，与 --no-encoder 冲突；请去掉其中一个。\n";
        return 2;
    }

    try
    {
        const auto model = taihu::mitModel("5060");
        const double torque_per_amp = model.gear_ratio * model.kt_nm_per_a;
        const std::string trajectory_path =
            taihu::log_paths::mitTrajectoryFile(settings::trajectory_name);
        const auto rows = taihu::experiment::load(trajectory_path, torque_per_amp);
        double min_target = rows.front().pos;
        double max_target = rows.front().pos;
        for (const auto &row : rows)
        {
            min_target = std::min(min_target, row.pos);
            max_target = std::max(max_target, row.pos);
        }
        std::cout << "P2关节轨迹：" << trajectory_path << "，时长 "
                  << rows.back().t << " s，目标范围 "
                  << min_target * 180.0 / kPi << "°~" << max_target * 180.0 / kPi
                  << "°，起点 " << rows.front().pos * 180.0 / kPi
                  << "°，终点 " << rows.back().pos * 180.0 / kPi << "°\n";
        std::cout << "P2关节总减速比：81×2=162；控制反馈：电机端折算到关节；编码器仅作对照；CAN="
                  << can_interface << " ID=" << motor_id << "\n";
        std::cout << "安全配置：系数=" << settings::safety_scale
                  << "，发送力矩上限=±" << settings::max_command_motor_torque_nm
                  << " Nm，反馈电流上限=±" << settings::max_feedback_current_a
                  << " A，反馈力矩上限=±" << settings::max_feedback_motor_torque_nm
                  << " Nm，反馈速度上限=±" << settings::max_feedback_motor_speed_rad_s
                  << " rad/s，关节位置许可区间=["
                  << settings::joint_position_min_deg << "°, "
                  << settings::joint_position_max_deg << "°]\n";
        std::cout << "外环参数：kp=" << settings::kp_joint << " Nm/rad，kd=" << settings::kd_joint
                  << " Nm·s/rad，前馈偏置=" << settings::feedforward_joint_nm
                  << " Nm，有效刚度=" << settings::kp_joint * settings::safety_scale
                  << "，跟踪误差中止门禁=±" << settings::max_tracking_error_deg << "°\n";
        std::cout << "前馈模型：tau = G(q) + Fc*latch(v) + b*v\n";
        std::cout << "          G(q) = " << settings::ff_A << "*cos(q) "
                  << (settings::ff_B < 0.0 ? "- " : "+ ") << std::abs(settings::ff_B)
                  << "*sin(q) " << (settings::ff_C < 0.0 ? "- " : "+ ")
                  << std::abs(settings::ff_C) << "\n";
        std::cout << "          Fc=" << settings::ff_Fc << " Nm，b=" << settings::ff_b
                  << " Nm·s/rad，速度死区=±" << settings::ff_velocity_deadband
                  << " rad/s（死区内 Fc 锁存到达方向，仅当 |误差|>"
                  << settings::ff_latch_realign_deg << "° 时按误差符号重新对齐）\n";
        std::cout << "          起点 tau=" << jointFeedforwardTorque(
                                                 rows.front().pos, rows.front().vel)
                  << " Nm，终点 tau=" << jointFeedforwardTorque(
                                                 rows.back().pos, rows.back().vel)
                  << " Nm\n";
        std::cout << "通道自检：探针=" << settings::probe_motor_torque_nm << " Nm 模组端（不乘系数）"
                  << "，窗口=" << settings::probe_window_s << " s，判据="
                  << settings::probe_snr_threshold << "σ\n";
        std::cout << "控制反馈源：电机端折算（位置/速度 ÷" << settings::motor_output_per_joint
                  << "，力矩 ×" << settings::motor_output_per_joint
                  << "，符号 " << settings::joint_to_motor_sign
                  << "）；"
                  << (encoder_on ? "编码器仅作对照，不参与闭环\n"
                                 : "编码器本次完全禁用（日志编码器列写 nan）\n");
        if (!execute)
        {
            std::cout << "dry-run：未打开 CAN、未标零、未运动\n";
            return 0;
        }

        EncoderRuntime enc{};
        enc.enabled = encoder_on;
        std::string error;
        if (!enc.enabled)
        {
            std::cout << "编码器：已禁用（--no-encoder / settings::enable_encoder=false）。\n"
                      << "  不打开串口、不标零、不启动采集线程；日志中 5 个编码器列写 nan。\n";
        }
        else if (!enc.start(&error))
        {
            throw std::runtime_error("打开编码器串口失败：" + error);
        }

        if (enc.enabled)
        {
            std::cout << "编码器设备=" << settings::encoder_device
                      << "，BUS 地址=0x" << std::hex << int(settings::encoder_address)
                      << std::dec << "，波特率=" << settings::encoder_baud << "\n";
        }
        std::string confirm;
        if (enc.enabled && zero_motor)
        {
            std::cout << "是否需要重新标定编码器 0 点？标零会写入编码器 Flash。\n"
                      << "输入 ZERO=重新标零，输入 SKIP=沿用已有零点（不写 Flash）："
                      << std::flush;
            std::getline(std::cin, confirm);
            if (confirm == "SKIP")
            {
                zero_motor = false;
            }
            else if (confirm != "ZERO")
            {
                std::cout << "已取消，未标零、未运动。\n";
                return 2;
            }
        }
        if (enc.enabled && !zero_motor)
        {
            taihu::MptEncoder::Sample current{};
            if (!enc.encoder->readPosition(current) || current.error)
            {
                throw std::runtime_error("沿用已有零点时读取编码器失败，拒绝继续");
            }
            std::cout << "跳过标零，沿用已有零点；当前角度 " << current.angle_deg
                      << " deg，状态 0x" << std::hex << int(current.status)
                      << std::dec << "\n";
        }
        else if (enc.enabled)
        {
            if (!enc.encoder->setZero())
                throw std::runtime_error("编码器标零失败：" + enc.encoder->lastError());

            taihu::MptEncoder::Sample zero_sample{};
            if (!enc.encoder->readPosition(zero_sample) || zero_sample.error ||
                std::abs(wrapRad(zero_sample.angle_deg * kPi / 180.0)) >
                    settings::zero_tolerance_deg * kPi / 180.0)
            {
                throw std::runtime_error("编码器标零后读回不在零位，拒绝继续");
            }
            std::cout << "编码器标零成功，读回角度 " << zero_sample.angle_deg
                      << " deg，状态 0x" << std::hex << int(zero_sample.status)
                      << std::dec << "\n";
        }
        if (zero_only)
        {
            std::cout << (zero_motor ? "仅完成编码器标零，未打开 CAN，未解抱闸运动。\n"
                                     : "仅完成编码器读数，未标零、未打开 CAN。\n");
            return 0;
        }

        taihu::SocketCanInterface can;
        if (!can.open(can_interface.c_str(), 1000000))
            throw std::runtime_error("打开 CAN 失败：" + can_interface);
        if (!setMitMode(can, motor_id))
            throw std::runtime_error("写入 0x71=0（PT/MIT）后读回不一致，拒绝运动");

        std::cout << "即将解抱闸运动：CAN=" << can_interface
                  << " ID=" << motor_id
                  << "，输入 RUN 开始；其他输入取消：" << std::flush;
        confirm.clear();
        std::getline(std::cin, confirm);
        if (confirm != "RUN")
        {
            std::cout << "已取消，编码器已标零，但未解抱闸运动。\n";
            return 2;
        }

        const std::string log_path = nextLogPath();
        errno = 0;
        std::ofstream log(log_path);
        if (!log)
        {
            // 最常见的失败原因是「上一份日志属主不是当前用户」（例如上次用 sudo
            // 跑过），此时目录可写、文件不可写，std::ofstream 直接打不开。
            // 只报「无法创建」等于没说，这里把路径、errno 和修复命令一起打出来。
            const int err = errno;
            std::error_code ec;
            const auto st = fs::status(log_path, ec);
            std::ostringstream msg;
            msg << "无法创建测试日志：" << log_path << "（" << std::strerror(err) << "）";
            if (!ec && fs::exists(st))
            {
                msg << "\n  该文件已存在（可能是上一份日志，本次会被覆盖），权限 "
                    << std::oct << static_cast<int>(st.permissions()) << std::dec
                    << "。最常见原因是上一份由 root/sudo 创建，属主不是当前用户。\n"
                       "  修复：sudo chown $USER:$USER \""
                    << log_path
                    << "\"（或先 sudo rm 掉它，或备份后重命名再重跑）";
            }
            else
            {
                msg << "\n  父目录不可写或磁盘已满，请检查 " << log_path
                    << " 所在目录的写权限。";
            }
            throw std::runtime_error(msg.str());
        }
        log << "time_s,target_joint_pos_rad,target_joint_vel_rad_s,encoder_joint_pos_rad,"
               "encoder_joint_vel_rad_s,raw_joint_torque_cmd_nm,safe_joint_torque_cmd_nm,"
               "raw_motor_torque_cmd_nm,safe_motor_torque_cmd_nm,"
               "motor_pos_rad,motor_vel_rad_s,motor_current_a,motor_torque_nm,encoder_status,"
               "feedforward_joint_cmd_nm,"
               // ===== 新增 6 列：电机端反馈折算（控制环实际反馈源）+ 对照 =====
               "motor_folded_pos_rad,motor_folded_vel_rad_s,motor_folded_torque_nm,"
               "fold_vs_encoder_deg,motor_folded_vel_raw_rad_s,encoder_age_ms\n";
        log << std::fixed << std::setprecision(9);

        std::signal(SIGINT, onSignal);
        std::signal(SIGTERM, onSignal);
        std::atomic<bool> stop{false};
        enc.startSampling(stop);

        // 只用于发送 0 电流解抱闸；正式控制帧仍由 MIT 协议打包函数发送。
        taihu::MotorController motor(can, motor_id, motor_id);

        // 使能（解抱闸）必须可验证，不能"发出去就算成功"。项目文档记载：
        // 上电默认去使能、抱闸锁死，此时命令照常写入、反馈照常回读，但电机不动。
        // 之前的版本只发一次 0x1C 就往下走，一旦这一帧丢失或被驱动器忽略，
        // 后续 10 s 会全程对着锁死的抱闸发满 13.2 Nm，而电流恒为 0。
        //
        // ===== 诊断信息（母线电压）=====
        // 必须先于错误位判断：欠压会置 bit2，若先看错误位就会带着"故障"结论退出，
        // 而真正的原因（电压多少、阈值多少）反而没打印出来，无法诊断。
        // 驱动器欠压保护会静默关闭输出级：此时命令照常写入、反馈照常回读、
        // error_bits 也可能为 0，但电流恒为量化零。故自检前必须先看母线电压。
        int32_t bus_voltage_v = 0;
        int32_t low_threshold_v = 0;
        const bool has_voltage = motor.readBusVoltage(bus_voltage_v);
        const bool has_threshold = motor.readLowVoltageThreshold(low_threshold_v);
        if (has_voltage)
        {
            std::cout << "母线电压：0x14 = " << bus_voltage_v << " V";
            if (has_threshold)
            {
                std::cout << "（低压阈值 0x8C = " << low_threshold_v << " V）";
                if (bus_voltage_v < low_threshold_v)
                {
                    std::cout << " → 低于低压阈值，驱动器会闭锁输出级";
                }
                else
                {
                    std::cout << " → 高于阈值，余量 " << (bus_voltage_v - low_threshold_v)
                              << " V";
                }
            }
            std::cout << "\n";
            if (!has_threshold)
            {
                std::cout << "低压阈值：0x8C 读取失败，无法判断是否活动欠压；"
                             "继续按错误位判断\n";
            }
        }
        else
        {
            std::cout << "母线电压：0x14 读取失败（驱动器可能未供电）\n";
        }
        if (has_voltage && has_threshold && bus_voltage_v < low_threshold_v)
        {
            // 电压真的低于阈值时清错毫无意义：驱动器会在十几毫秒内重新置位。
            stop.store(true);
            enc.join();
            throw std::runtime_error("母线电压低于低压阈值，属活动欠压，清错无意义；"
                                     "请先修正供电再重试");
        }

        uint32_t error_bits = 0;
        if (!motor.readErrorState(error_bits))
        {
            stop.store(true);
            enc.join();
            throw std::runtime_error("读取电机错误状态(0x0A)失败，无法确认是否允许使能");
        }
        if (error_bits != 0)
        {
            // 0x0A 的位是锁存的：原因消失后位仍为 1，必须 0x0B 才清得掉。
            // 但存在持续性故障时会被立刻重新置位，所以清错后必须等一段再重读，
            // 只凭"清错帧发出去了"就认为正常是不可靠的（见 docs 状态码说明 L0 章节）。
            std::cout << "电机报告故障：error_bits=0x" << std::hex << std::uppercase
                      << error_bits << std::nouppercase << std::dec << "（"
                      << decodeErrorBits(error_bits) << "）\n";
            std::cout << "错误位是锁存的，原因消失后仍会保持为 1。清除后会等待 100 ms 重读，"
                         "若仍置位说明是活动故障。\n";
            std::cout << "请清错后重试？输入 CLEAR 发送 0x0B 清除（其他输入取消）：";
            std::cout.flush();
            std::string answer;
            if (!std::getline(std::cin, answer))
                answer.clear();
            if (answer != "CLEAR")
            {
                stop.store(true);
                enc.join();
                throw std::runtime_error("已取消：错误位未清除，拒绝使能");
            }
            if (!motor.clearError())
            {
                stop.store(true);
                enc.join();
                throw std::runtime_error("发送清除错误命令(0x0B)失败");
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            uint32_t after = 0;
            if (!motor.readErrorState(after))
            {
                stop.store(true);
                enc.join();
                throw std::runtime_error("清错后读取错误状态(0x0A)失败，无法确认结果");
            }
            if (after != 0)
            {
                stop.store(true);
                enc.join();
                char buf[192];
                std::snprintf(buf, sizeof(buf),
                              "清错后 error_bits 仍为 0x%08X（%s），属活动故障；"
                              "请先排除供电/温度/编码器问题，不要强行使能",
                              after, decodeErrorBits(after).c_str());
                throw std::runtime_error(buf);
            }
            std::cout << "清错成功：error_bits 已归零（0x0B → 100 ms → 0x0A 复查通过）\n";
        }
        double native_pos = 0.0;
        if (!motor.readPosition(native_pos) || !std::isfinite(native_pos) ||
            std::abs(native_pos) > 12.45)
        {
            stop.store(true);
            enc.join();
            throw std::runtime_error("读取电机原生位置(0x08)失败或超出 MIT 范围，拒绝使能");
        }
        std::cout << "电机诊断：error_bits=0x0 正常，原生位置 " << std::fixed
                  << std::setprecision(5) << native_pos << " rad\n";

        // ===== 通道自检（解抱闸前）=====
        // 抱闸此时应锁死，但只要驱动器输出级在工作，给力矩仍会流出电流
        // （run5 实测 0.386 Nm 模组端 → 0.0505 A）。故"有电流"只证明输出级在出力，
        // 不证明抱闸已松；反之"无电流"才是输出级真的没工作的铁证。
        //
        // 探针力矩固定 0.20 Nm 模组端 = 0.40 Nm 关节端，低于静摩擦起动阈值
        // （实测 Tf = 2.31 Nm 关节端）：自检期间关节不会被动。0.20 Nm 能分辨，靠的是均值差分而不是幅值：
        // 零力矩基线窗与探针窗各 0.6 s（120 点），噪声按 1/sqrt(N) 收敛到 0.0008 A，
        // 而预期电流增量 0.0277 A，信噪比 33σ。旧版单点峰值门限 0.02 A 会被
        // 实测 0.033 A 的噪声直接淹没，永远误报通过。
        constexpr double probe_torque_nm = settings::probe_motor_torque_nm;
        constexpr double probe_seconds = settings::probe_window_s;
        const auto probe_before = probeTorque(can, motor_id, model,
                                              probe_torque_nm, probe_seconds, settings::control_hz);
        std::cout << "通道自检-解抱闸前：" << std::fixed << std::setprecision(4)
                  << probe_torque_nm << " Nm（不乘 safety_scale）→ 基线 "
                  << probe_before.base_mean << " A，探针 " << probe_before.probe_mean
                  << " A，Δ=" << probe_before.delta << " A，门限 "
                  << probe_before.threshold << " A（" << probe_before.snr << "σ）→ "
                  << (probe_before.alive ? "输出级在工作" : "无电流") << "\n";

        if (!skip_unlock)
        {
            if (!motor.setTargetCurrent(0))
            {
                stop.store(true);
                enc.join();
                throw std::runtime_error("解抱闸发送失败");
            }
            // 给驱动器留出切换状态的时间。
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            if (!setMitMode(can, motor_id))
            {
                stop.store(true);
                enc.join();
                sendStop(can, motor_id);
                throw std::runtime_error("解抱闸后写入 0x71=0（PT/MIT）复核失败");
            }
            // 0x71 选择 PT/MIT 帧格式；它不是使能状态反馈。
            std::cout << "已发送 0x1C 电流=0 解抱闸；已写入并确认 0x71=0（PT/MIT）\n";
        }
        else
        {
            std::cout << "--skip-unlock：跳过 0x1C 电流=0，只用 MIT 力矩帧\n";
        }

        // ===== 通道自检（解抱闸后）=====
        // 这是判断"能否出力"的唯一可靠依据。true 才允许进入轨迹跟踪。
        const auto probe_after = probeTorque(can, motor_id, model,
                                             probe_torque_nm, probe_seconds, settings::control_hz);
        std::cout << "通道自检-解抱闸后：" << std::fixed << std::setprecision(4)
                  << probe_torque_nm << " Nm（不乘 safety_scale）→ 基线 "
                  << probe_after.base_mean << " A，探针 " << probe_after.probe_mean
                  << " A，Δ=" << probe_after.delta << " A，门限 "
                  << probe_after.threshold << " A（" << probe_after.snr << "σ）→ "
                  << (probe_after.alive ? "输出级在工作" : "无电流") << "\n";

        if (!probe_after.alive)
        {
            stop.store(true);
            enc.join();
            sendStop(can, motor_id);
            std::ostringstream msg;
            msg << "驱动器不出力：MIT 力矩帧 " << probe_torque_nm << " Nm 未产生可分辨的电流增量"
                << "（基线 " << probe_after.base_mean << " A → 探针 " << probe_after.probe_mean
                << " A，Δ=" << probe_after.delta << " A，门限 " << probe_after.threshold
                << " A，预期约 " << probe_after.expected << " A）。";
            if (probe_before.alive)
            {
                msg << "解抱闸前同一力矩有电流、解抱闸后没有，说明 0x1C 电流=0 把驱动器"
                       "切出了力矩可控状态，请用 --skip-unlock 重试。";
            }
            else
            {
                msg << "解抱闸前后都无电流。母线电压 0x14 = "
                    << (bus_voltage_v > 0 ? std::to_string(bus_voltage_v) + " V"
                                          : std::string("读取失败"))
                    << "；若电压为 0 或低于低压阈值，属供电/欠压闭锁；"
                       "若电压正常，请查急停回路、抱闸是否卡死、驱动器参数是否被改。";
            }
            throw std::runtime_error(msg.str());
        }
        std::cout << "通道自检通过：驱动器响应 MIT 力矩帧，进入轨迹跟踪\n";

        // 编码器线程刚启动时首个样点尚未产出（约一个往返时延，2.5M 下约 20ms）。
        // 若直接进入控制循环，首轮必然读到 valid=false 而误判反馈超时。
        // 这里先等首个有效样点；超时则重新抱闸并放弃运动。
        bool encoder_ready = false;
        if (enc.enabled)
        {
            const auto deadline = Clock::now() +
                                  std::chrono::duration_cast<Clock::duration>(
                                      std::chrono::duration<double>(settings::startup_timeout_s));
            while (!stop_requested)
            {
                {
                    std::lock_guard<std::mutex> lock(enc.mutex);
                    if (enc.state.valid)
                    {
                        encoder_ready = true;
                        break;
                    }
                }
                if (Clock::now() >= deadline)
                    break;
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }
        if (enc.enabled && !encoder_ready)
        {
            stop.store(true);
            enc.join();
            sendStop(can, motor_id);
            throw std::runtime_error("等待编码器首个有效样点超时，已重新抱闸");
        }

        // ===== 电机端反馈预热 =====
        // 控制环第一拍就要用电机折算角算力矩，而 motor_feedback 默认构造时
        // position_rad = 0。若叠加在非零位置启动，第一拍会被误判成巨大误差。
        // 这里先发 0 力矩帧把真实反馈读回来（此时已解抱闸、力矩为 0，不会推动关节）。
        taihu::MitFeedback motor_feedback{};
        auto motor_feedback_stamp = Clock::now();
        {
            taihu::MitFeedback warmup{};
            auto warmup_stamp = Clock::now();
            bool got = false;
            const auto deadline = Clock::now() +
                                  std::chrono::duration_cast<Clock::duration>(
                                      std::chrono::duration<double>(settings::startup_timeout_s));
            while (!stop_requested && Clock::now() < deadline)
            {
                const auto zero_frame = taihu::packMitCommand(model, motor_id,
                                                              0.0, 0.0, 0.0, 0.0, 0.0);
                can.send(zero_frame);
                if (readMotorFeedback(can, motor_id, model, warmup, warmup_stamp))
                {
                    got = true;
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            if (!got)
            {
                stop.store(true);
                enc.join();
                sendStop(can, motor_id);
                throw std::runtime_error("等待电机首个反馈帧超时（未收到 MIT 反馈），已重新抱闸");
            }
            motor_feedback = warmup;
            motor_feedback_stamp = warmup_stamp;
            std::cout << "电机反馈预热：motor_pos_rad=" << warmup.position_rad
                      << "（折算关节端 " << foldMotorToJoint(warmup, warmup_stamp).angle_rad *
                                                 180.0 / kPi
                      << "°），motor_speed_rad_s=" << warmup.speed_rad_s
                      << "，motor_torque_nm=" << warmup.torque_nm << "\n";
        }

        // ===== 启动对齐校验（必须在进入控制环之前）=====
        // 控制环第一拍的目标就是轨迹首点，且 max_tracking_error_deg 从第一拍
        // 立即生效。若此刻实际关节角与轨迹首点相差过大，解抱闸后的第一拍
        // 就会被判成跟踪超差而保护停机，表现为「一启动就抱闸」。
        // 这里提前核对并给出可读的原因，而不是让用户去看保护触发的堆栈。
        //
        // ★ 本程序用电机折算角判断（编码器不参与闭环）；同时把编码器读数与
        //   折算角一起打印出来，方便用户核对「启动前手动对零」是否到位。
        {
            double startup_angle = 0.0;
            double encoder_angle = 0.0;
            bool encoder_ok = false;
            if (enc.enabled)
            {
                std::lock_guard<std::mutex> lock(enc.mutex);
                encoder_ok = enc.state.valid;
                encoder_angle = enc.state.angle_rad;
            }
            startup_angle = foldMotorToJoint(motor_feedback, motor_feedback_stamp).angle_rad;
            const double start_angle = rows.front().pos;
            const double align_error_deg =
                std::abs(startup_angle - start_angle) * 180.0 / kPi;
            std::cout << "启动对齐（反馈源=电机折算）：当前关节角 "
                      << startup_angle * 180.0 / kPi << "°，轨迹首点 "
                      << start_angle * 180.0 / kPi << "°，偏差 " << align_error_deg
                      << "°（容差 " << settings::startup_align_tolerance_deg << "°）\n";
            if (encoder_ok)
            {
                std::cout << "  对照：编码器关节角 " << encoder_angle * 180.0 / kPi
                          << "°，与电机折算相差 "
                          << (encoder_angle - startup_angle) * 180.0 / kPi
                          << "°（此差值即零点/回差偏差，不参与控制）\n";
            }
            else
            {
                std::cout << "  对照：未启用编码器（--no-encoder），无对照数据\n";
            }
            if (align_error_deg > settings::startup_align_tolerance_deg)
            {
                stop.store(true);
                enc.join();
                sendStop(can, motor_id);
                throw std::runtime_error(
                    "启动对齐校验失败：电机折算关节角与轨迹首点偏差 " +
                    std::to_string(align_error_deg) + "° 超过容差 " +
                    std::to_string(settings::startup_align_tolerance_deg) +
                    "°。请先在轨迹首点位置手动对零后再运行，已重新抱闸。");
            }
        }

        const auto control_period = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(1.0 / settings::control_hz));
        auto tick = Clock::now();
        auto begin = tick;
        double next_print = 0.0;
        bool failed = false;
        // 用关节端实际位置范围与峰值跟踪误差，客观判断是否真的跟上了轨迹。
        double joint_min = 0.0;
        double joint_max = 0.0;
        double tracking_err_max = 0.0;
        double peak_joint_torque = 0.0;
        bool joint_range_initialized = false;
        long long unpowered_frames = 0;
        double peak_motor_current = 0.0;

        // ===== 电机端反馈折算状态（本程序的控制环反馈源）=====
        // 电机 speed 字段是 12 bit 解码（量程 ±18 rad/s，1 LSB = 8.79e-3 rad/s），
        // 量化台阶比编码器差分噪声大一个数量级，因此必须走与编码器侧完全相同的
        // 「3 点中值 + 一阶 IIR」链路，且截止频率同为 velocity_filter_cutoff_hz，
        // 这样两边的相位滞后可比，对照结果才有意义。
        MotorFoldedState mf{};
        bool fb_stamp_prev_valid = false;
        Clock::time_point fb_stamp_prev{};
        double motor_vel_filtered = 0.0;
        double motor_vel_raw_prev1 = 0.0;
        double motor_vel_raw_prev2 = 0.0;
        int motor_vel_raw_count = 0;
        // 编码器故障在本程序里只告警不停机，因此必须节流，
        // 否则编码器一旦掉线会以 200 Hz 刷屏并严重拖慢控制环。
        double next_encoder_warn = 0.0;
        double encoder_warn_max_res_deg = 0.0;

        while (!stop_requested)
        {
            const double elapsed = std::chrono::duration<double>(Clock::now() - begin).count();
            const double t = std::min(elapsed, rows.back().t);
            const auto target = taihu::experiment::sample(rows, t);

            EncoderState e;
            double encoder_age = 1e9;
            if (enc.enabled)
            {
                std::lock_guard<std::mutex> lock(enc.mutex);
                e = enc.state;
                if (e.valid)
                    encoder_age =
                        std::chrono::duration<double>(Clock::now() - e.stamp).count();
            }

            // ===== 反馈源：电机端折算（本程序核心）=====
            // motor_feedback 是本拍【上一拍】发完命令后读回的最新帧，其位置即
            // 本拍的实际关节角近似。折算后用 median3 + IIR 复原速度，
            // 与编码器侧链路完全对称，便于公平对照。
            mf = foldMotorToJoint(motor_feedback, motor_feedback_stamp);
            {
                const double raw_v = mf.raw_velocity_rad_s;
                double denoised = raw_v;
                if (motor_vel_raw_count >= 2)
                    denoised = median3(motor_vel_raw_prev2, motor_vel_raw_prev1, raw_v);
                motor_vel_raw_prev2 = motor_vel_raw_prev1;
                motor_vel_raw_prev1 = raw_v;
                if (motor_vel_raw_count < 3)
                    ++motor_vel_raw_count;
                const double dt =
                    fb_stamp_prev_valid
                        ? std::chrono::duration<double>(motor_feedback_stamp - fb_stamp_prev).count()
                        : 1.0 / settings::control_hz;
                fb_stamp_prev = motor_feedback_stamp;
                fb_stamp_prev_valid = true;
                motor_vel_filtered =
                    (motor_vel_raw_count <= 1)
                        ? denoised
                        : motor_vel_filtered +
                              lowPassAlpha(dt, settings::velocity_filter_cutoff_hz) *
                                  (denoised - motor_vel_filtered);
                mf.velocity_rad_s = motor_vel_filtered;
            }

            // 跟踪误差与位置软限位改用【电机折算角】判定——它们是控制环自身的
            // 保护，必须与被控量一致，否则会出现「编码器说没到、电机说到了」的矛盾判据。
            const double tracking_error = std::abs(target.pos - mf.angle_rad);
            const bool tracking_error_limit =
                tracking_error > settings::max_tracking_error_deg * kPi / 180.0;
            const bool joint_position_limit =
                mf.angle_rad < settings::joint_position_min_deg * kPi / 180.0 ||
                mf.angle_rad > settings::joint_position_max_deg * kPi / 180.0;

            // ===== 编码器：只告警，不停机 =====
            // 本程序的全部意义就是「把编码器从闭环里摘出去」，因此它的任何
            // 异常都不允许中止运动；但必须打印出来，否则用户无法判断
            // 「是机械真的没动」还是「编码器挂了」。
            if (enc.enabled)
            {
                const double res_deg = (e.angle_rad - mf.angle_rad) * 180.0 / kPi;
                encoder_warn_max_res_deg =
                    std::max(encoder_warn_max_res_deg, std::abs(res_deg));
                const bool enc_bad = !e.valid || encoder_age > settings::feedback_timeout_s ||
                                     e.consecutive_errors >=
                                         settings::max_consecutive_encoder_errors;
                // 编码器 − 电机折算 的偏差就是「回差 + stick-slip 储能」的直接度量。
                // 原 P2 程序中它被当作 10° 跟踪误差门禁的间接证据；本程序把它显式打出来。
                constexpr double kCompareWarnDeg = 3.0;
                const bool res_bad = e.valid && std::abs(res_deg) > kCompareWarnDeg;
                if ((enc_bad || res_bad) && elapsed >= next_encoder_warn)
                {
                    next_encoder_warn = elapsed + 0.5; // 每 0.5 s 最多一条
                    std::cerr << "\n[编码器告警·不停机] ";
                    if (!e.valid)
                        std::cerr << "无有效样点";
                    else if (encoder_age > settings::feedback_timeout_s)
                        std::cerr << "样点过旧 " << encoder_age * 1000.0 << " ms";
                    else if (e.consecutive_errors >=
                             settings::max_consecutive_encoder_errors)
                        std::cerr << "连续错误 " << e.consecutive_errors
                                  << " 帧 status=0x" << std::hex
                                  << static_cast<int>(e.status) << std::dec;
                    if (res_bad)
                        std::cerr << "编码器−电机折算 偏差 " << res_deg
                                  << "° (>3°)，累计最大 "
                                  << encoder_warn_max_res_deg << "°";
                    std::cerr << "（本程序不因此停机）\n"
                              << std::flush;
                }
            }

            if (tracking_error_limit || joint_position_limit)
            {
                sendStop(can, motor_id);
                std::cerr << "轨迹保护触发，立即抱闸并停止发送（反馈源=电机折算）\n";
                if (tracking_error_limit)
                {
                    std::cerr << "  原因：轨迹跟踪误差 " << tracking_error * 180.0 / kPi
                              << "° 超过保护阈值 " << settings::max_tracking_error_deg
                              << "°（期望 " << target.pos * 180.0 / kPi
                              << "°，电机折算实际 " << mf.angle_rad * 180.0 / kPi
                              << "°）\n";
                }
                else
                {
                    std::cerr << "  原因：关节位置（电机折算）"
                              << mf.angle_rad * 180.0 / kPi
                              << "° 超出许可区间 ["
                              << settings::joint_position_min_deg << "°, "
                              << settings::joint_position_max_deg << "°]\n";
                }
                failed = true;
                break;
            }

            // 外环使用【电机端反馈折算】得到的关节角与关节角速度；
            // MIT 帧使用 Kp=Kd=0，把外环 PD 结果作为力矩发送。
            // 前馈逐拍按轨迹的 pos/vel 实时计算（见 jointFeedforwardTorque），
            // 而不是加一个固定常数；feedforward_joint_nm 只作为额外的经验偏置。
            // error_rad 传给前馈是为了让库仑项的到向锁存在符号失配时能自我纠正。
            const double feedforward_joint =
                jointFeedforwardTorque(target.pos, target.vel,
                                       target.pos - mf.angle_rad) +
                settings::feedforward_joint_nm;
            const double raw_joint_torque =
                settings::kp_joint * (target.pos - mf.angle_rad) +
                settings::kd_joint * (target.vel - mf.velocity_rad_s) +
                feedforward_joint;
            const double raw_motor_torque =
                settings::joint_to_motor_sign * raw_joint_torque /
                settings::motor_output_per_joint;
            if (!std::isfinite(raw_motor_torque))
            {
                std::cerr << "外环力矩非有限值，停止发送\n";
                failed = true;
                break;
            }
            const double safe_motor_torque = raw_motor_torque * settings::safety_scale;
            const double safe_joint_torque =
                settings::joint_to_motor_sign * safe_motor_torque *
                settings::motor_output_per_joint;
            if (std::abs(safe_motor_torque) > settings::max_command_motor_torque_nm)
            {
                sendStop(can, motor_id);
                std::cerr << "安全力矩阈值触发，立即抱闸：raw_motor_torque="
                          << raw_motor_torque << " Nm，safe_motor_torque="
                          << safe_motor_torque << " Nm，阈值 ±"
                          << settings::max_command_motor_torque_nm << " Nm\n";
                failed = true;
                break;
            }
            const double motor_torque = safe_motor_torque;
            const auto frame = taihu::packMitCommand(model, motor_id,
                                                     0.0, 0.0, 0.0, 0.0, motor_torque);
            if (!can.send(frame))
            {
                failed = true;
                break;
            }
            readMotorFeedback(can, motor_id, model, motor_feedback,
                              motor_feedback_stamp);
            const double motor_age = std::chrono::duration<double>(
                                         Clock::now() - motor_feedback_stamp)
                                         .count();
            if (motor_age > settings::motor_feedback_timeout_s)
            {
                std::cerr << "电机反馈超时，停止发送\n";
                sendStop(can, motor_id);
                failed = true;
                break;
            }
            if (std::abs(motor_feedback.current_a) > settings::max_feedback_current_a ||
                std::abs(motor_feedback.torque_nm) > settings::max_feedback_motor_torque_nm ||
                std::abs(motor_feedback.speed_rad_s) > settings::max_feedback_motor_speed_rad_s)
            {
                sendStop(can, motor_id);
                std::cerr << "电机反馈安全阈值触发，立即抱闸：current="
                          << motor_feedback.current_a << " A torque="
                          << motor_feedback.torque_nm << " Nm speed="
                          << motor_feedback.speed_rad_s << " rad/s\n";
                failed = true;
                break;
            }

            const double now = std::chrono::duration<double>(Clock::now() - begin).count();
            // 前 15 列与原 P2 程序完全一致（便于沿用原有分析脚本），
            // 后 6 列是本程序新增的「电机折算 / 编码器对照」量。
            // --no-encoder 时 5 个编码器列（3/4/13/18/20）写 nan，列数保持 21，
            // 分析脚本无需改列索引。
            const double nan = std::numeric_limits<double>::quiet_NaN();
            log << now << ',' << target.pos << ',' << target.vel << ','
                << (enc.enabled ? e.angle_rad : nan) << ','
                << (enc.enabled ? e.velocity_rad_s : nan) << ',' << raw_joint_torque << ','
                << safe_joint_torque << ','
                << raw_motor_torque << ',' << motor_torque << ','
                << motor_feedback.position_rad << ',' << motor_feedback.speed_rad_s << ','
                << motor_feedback.current_a << ',' << motor_feedback.torque_nm << ',';
            // status 是整数字段，单独写，避免受上面的 fixed/setprecision 影响
            if (enc.enabled)
                log << int(e.status);
            else
                log << "nan";
            log << ',' << feedforward_joint << ','
                << mf.angle_rad << ',' << mf.velocity_rad_s << ',' << mf.torque_nm << ','
                << (enc.enabled ? (e.angle_rad - mf.angle_rad) * 180.0 / kPi : nan) << ','
                << mf.raw_velocity_rad_s << ','
                << (enc.enabled ? encoder_age * 1000.0 : nan) << '\n';
            // 统计跟随质量：判断"关节有没有真的动"不能只看单帧打印。
            if (!joint_range_initialized)
            {
                joint_range_initialized = true;
                joint_min = mf.angle_rad;
                joint_max = mf.angle_rad;
            }
            joint_min = std::min(joint_min, mf.angle_rad);
            joint_max = std::max(joint_max, mf.angle_rad);
            tracking_err_max = std::max(tracking_err_max, std::abs(target.pos - mf.angle_rad));
            peak_joint_torque = std::max(peak_joint_torque, std::abs(raw_joint_torque));
            peak_motor_current = std::max(peak_motor_current, std::abs(motor_feedback.current_a));

            // 未使能检测：这是"命令满力矩、电流恒为零"的判别式。
            // 驱动器去使能时命令照常写入、反馈照常回读，但 FOC 不输出电流，
            // 因此电流与力矩反馈长期贴在 0 附近。持续 0.5 s 就足以排除起动瞬态。
            if (std::abs(motor_torque) > 0.5 && std::abs(motor_feedback.current_a) < 0.05)
            {
                ++unpowered_frames;
            }
            else if (std::abs(motor_torque) > 2.0)
            {
                unpowered_frames = 0;
            }
            if (unpowered_frames > static_cast<long long>(settings::control_hz * 0.5))
            {
                std::cerr << "\n电机疑似未使能：已连续 " << unpowered_frames << " 帧命令 "
                          << motor_torque << " Nm 力矩，但反馈电流仅 "
                          << motor_feedback.current_a << " A。\n"
                          << "  抱闸可能仍处于锁死状态。请确认：驱动器供电、使能(0x1C)是否生效、"
                          << "是否有故障锁存。\n";
                failed = true;
                break;
            }
            if (now >= next_print || t >= rows.back().t)
            {
                std::cout << "\r[P关节] t=" << std::setw(5) << std::fixed << std::setprecision(2)
                          << t << " / " << rows.back().t
                          << "  q_d=" << std::setw(7) << target.pos * 180.0 / kPi
                          << "°  q=" << std::setw(7) << mf.angle_rad * 180.0 / kPi
                          << "°";
                if (enc.enabled)
                    std::cout << "  q_enc=" << std::setw(7) << e.angle_rad * 180.0 / kPi
                              << "°";
                std::cout << "  dq=" << std::setw(7) << mf.velocity_rad_s
                          << "  tau_raw=" << std::setw(7) << raw_joint_torque
                          << " Nm  tau_safe=" << std::setw(7) << safe_joint_torque
                          << " Nm" << std::flush;
                next_print += 1.0 / settings::print_hz;
            }
            if (elapsed >= rows.back().t)
                break;
            tick += control_period;
            if (tick < Clock::now())
                tick = Clock::now() + control_period;
            std::this_thread::sleep_until(tick);
        }

        stop.store(true);
        enc.join();
        sendStop(can, motor_id);
        std::cout << "\n测试结束，日志已保存：" << log_path << "；"
                  << (failed ? "检测到故障" : "轨迹完成")
                  << "；安全系数 " << settings::safety_scale
                  << "；发送力矩上限 ±" << settings::max_command_motor_torque_nm
                  << " Nm\n";
        std::cout << std::fixed << std::setprecision(3);
        std::cout << "控制反馈源：电机端折算（位置/速度 ÷" << settings::motor_output_per_joint
                  << "，力矩 ×" << settings::motor_output_per_joint
                  << "，符号 " << settings::joint_to_motor_sign
                  << "）；"
                  << (enc.enabled ? "编码器仅作对照，未参与闭环\n"
                                  : "编码器本次完全禁用，无对照数据\n");
        if (enc.enabled)
            std::cout << "编码器−电机折算 最大偏差：" << encoder_warn_max_res_deg << "°\n";
        else
            std::cout << "编码器：未启用（--no-encoder），本次无对照数据\n";
        if (joint_range_initialized)
        {
            const double span = joint_max - joint_min;
            std::cout << "关节端位移范围：" << joint_min * 180.0 / kPi << "° ~ "
                      << joint_max * 180.0 / kPi << "°，跨度 " << span * 180.0 / kPi
                      << "°；峰值跟踪误差 " << tracking_err_max * 180.0 / kPi
                      << "°；关节端峰值力矩 " << peak_joint_torque << " Nm\n";
            // 编码器噪声在 ±0.1° 量级，跨度低于 0.5° 即可判定"一点没动"。
            if (span * 180.0 / kPi < 0.5)
            {
                // 必须区分"没出力"和"出了力但推不动"，两者处置完全不同。
                if (unpowered_frames > 0 || peak_motor_current < 0.05)
                {
                    std::cout << "判定：关节未移动，且全程几乎无电流（峰值 "
                              << peak_motor_current << " A）。这不是增益问题，"
                                                       "而是电机未使能/抱闸未松开。\n";
                }
                else
                {
                    std::cout << "判定：关节未移动，但电流峰值达 " << peak_motor_current
                              << " A（已出力）。增益不是主因，请检查机械卡死与抱闸。\n";
                }
            }
        }
        return failed ? 1 : 0;
    }
    catch (const std::exception &e)
    {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
