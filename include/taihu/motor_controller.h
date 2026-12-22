#ifndef TAIHU_MOTOR_CONTROLLER_H
#define TAIHU_MOTOR_CONTROLLER_H

#include <cstdint>
#include <string>
#include <vector>

#include "taihu/can_interface.h"
#include "experiment_io.h"
#include "taihu/mit_protocol.h"
#include "taihu/socket_can.h"

namespace taihu {

/**
 * @brief 钛虎 CRA 系列关节模组统一控制类。
 *
 * 一个类同时提供三种控制方式，按具体调用选择，互不干扰：
 *
 *   1. 位置模式 / 速度模式 / 电流模式（5 字节请求-应答）
 *      [功能码(1B)][数据(4B 小端 Int32)] = 5 字节写帧
 *      [功能码(1B)] = 1 字节读帧，电机回 5 字节
 *      位置: 双编码器 262144 cnt = 360°（输出端）；速度: 0.01 Hz（电机端）
 *      使用方式：借用外部 CanInterface 构造，由调用方负责 open/close。
 *
 *   2. MIT / PT 力位混合模式（8 字节控制帧，200 Hz）
 *      使用方式：Config 构造，类自己持有 SocketCanInterface，
 *      在 runMitTrajectory() 内部完成 open → 使能 → 发帧 → 停止 → close。
 *
 *   3. 关节端闭环（编码器反馈）
 *      本类只负责电机侧；关节端编码器由 MptEncoder 负责，
 *      在 tests/ 里的测试程序中分别调用两者组合实现。
 *
 * 目标型号: CRA-RI50-60-PRO-2-81-B-2E-EC / CRA-RI30-40-PRO
 * 通讯方式: CAN，波特率 1 Mbps
 *
 * @warning 所有写帧方法（位置/速度/电流/MIT/标零/改 ID）都会让电机实际动作，
 *          调用前务必确认机械安全。
 */
class MotorController {
public:
    /**
     * @brief 反馈源选择。
     *
     * Motor         —— 电机自身 MIT 反馈（当前唯一已实现）
     * JointEncoder  —— 关节端编码器反馈（需调用方在测试程序里自行组合）
     */
    enum class FeedbackSource {
        Motor,
        JointEncoder,
    };

    /**
     * @brief 电机配置。
     *
     * 同一个结构既覆盖 5 字节请求-应答模式（can_id / gear_ratio），
     * 也覆盖 MIT 200 Hz 模式（其余字段）。
     */
    struct Config {
        // —— 位置 / 速度 / 电流模式 ——
        uint32_t can_id = 1;          ///< 电机 CAN ID（收发同 ID）
        double gear_ratio = 81.0;     ///< 电机自身减速比，速度换算用

        // —— MIT / PT 力位混合模式 ——
        std::string can_interface = "can0";   ///< SocketCAN 接口名
        std::string motor_model = "3040";     ///< "3040" 或 "5060"
        double motor_output_per_joint = 1.0;  ///< 电机输出端角度 / 关节端角度
        double send_hz = 200.0;               ///< 指令发送频率
        double log_hz = 100.0;                ///< 日志采样频率，必须 <= send_hz
        double feedback_timeout_s = 0.15;     ///< MIT 反馈超时判定
        double command_scale = 1.0;           ///< 指令缩放，范围 (0, 1]
        FeedbackSource feedback_source = FeedbackSource::Motor;

        /// P 关节预设：CRA-RI50-60（减速比 81），外部锥齿轮 1:2，CAN ID = 2。
        static Config pJoint();

        /// Y 关节预设：CRA-RI30-40（减速比 101），直连，CAN ID = 1。
        static Config yJoint();
    };

    /// 关节端轨迹：每行含 t / pos / vel / torque / kp / kd。
    using Trajectory = std::vector<experiment::Row>;

    // =====================================================================
    // 构造 / 析构
    // =====================================================================

    /// 借用外部 CAN，按 Config 里的 can_id / gear_ratio 工作。
    MotorController(CanInterface& can, const Config& config);

    /**
     * @brief 借用外部 CAN，只做 5 字节请求-应答模式。
     * @param can    CAN 接口实例，由调用方负责 open/close
     * @param tx_id  发送给电机的 CAN 标识符（默认 = 电机 ID，即 1）
     * @param rx_id  接收电机反馈的 CAN 标识符（默认 = 电机 ID，即 1）
     */
    explicit MotorController(CanInterface& can, uint32_t tx_id = 1, uint32_t rx_id = 1);

    /// 自持 CAN（MIT 200 Hz 模式），CAN 由 runMitTrajectory() 内部 open/close。
    explicit MotorController(const Config& config);

    /// 只有「自持 CAN 且已打开」时才收尾（发 0x02 并 close），借用模式不做任何事。
    ~MotorController();

    MotorController(const MotorController&) = delete;
    MotorController& operator=(const MotorController&) = delete;

    const Config& config() const { return config_; }
    const MitModel& model() const { return model_; }
    bool ownsCan() const { return owns_can_; }

    // =====================================================================
    // MIT / PT 力位混合模式（8 字节控制帧）
    // =====================================================================

    /**
     * @brief 读取关节端轨迹 CSV，换算成电机端 MIT 指令并校验量程。
     *
     * 换算关系（motor_output_per_joint = 电机输出端角度 / 关节端角度）：
     *   电机位置 = 关节位置 × motor_output_per_joint
     *   电机速度 = 关节速度 × motor_output_per_joint
     *   电机力矩 = 关节力矩 / motor_output_per_joint
     *
     * @note 仅支持 FeedbackSource::Motor；关节端编码器反馈需在测试程序里自行组合。
     */
    Trajectory loadTrajectory(const std::string& path) const;

    /**
     * @brief 按轨迹跑一遍 MIT/PT 力位混合控制。
     *
     * 流程：打开 CAN → 查故障 → 读位置 → 写 0x71=0 确认 PT 模式 → 发 0x1C=0 解抱闸
     *       → 补发零力矩 MIT 帧预热反馈流（最多 0.5 s）→ 200 Hz 循环发 8 字节 MIT 帧
     *       + 收反馈 + 写日志 → 结束发 0x02 并 close。
     *
     * @note 预热这一步不可省：驱动器是纯请求-应答的，在此之前一帧 MIT 指令都没发过，
     *       驱动器不会主动上报。若直接进主循环，第一拍收不到反馈就会误判成反馈超时。
     *       预热拿不到首帧时直接失败，且预热耗时不计入轨迹时间轴。
     *
     * @param trajectory 已换算成电机端的轨迹（loadTrajectory 的返回值）
     * @param log_path   日志文件路径（父目录需已存在）
     * @param execute    false = 只校验参数，不打开 CAN、不发任何帧
     * @param error      失败时写入原因
     */
    bool runMitTrajectory(const Trajectory& trajectory,
                          const std::string& log_path,
                          bool execute,
                          std::string* error = nullptr);

    // =====================================================================
    // 基本控制
    // =====================================================================

    /// 停止电机：发 1 字节 0x02，立即去使能并抱死刹车（cmd=0x02）。
    /// 自持 CAN 模式下会顺带 close 掉自己打开的接口。
    bool stop();

    /// 清除锁存的电机错误，如欠压/过流等（cmd=0x0B）。
    bool clearError();

    // =====================================================================
    // 参数管理
    // =====================================================================

    /**
     * @brief 修改电机 CAN ID（cmd=0x2E），范围 1~127，设置后立刻生效。
     * @note  如需掉电保留，请随后调用 saveParams()。
     */
    bool setMotorId(uint32_t new_id);

    /// 保存用户参数到 Flash（cmd=0x0E），掉电后仍保留。需在电机停止时操作。
    bool saveParams();

    /// 恢复出厂设置（cmd=0x0F）。文档注明恢复后需再调用 saveParams() 保存。
    bool resetFactory();

    // =====================================================================
    // 编码器零点（双编码器标零）
    // =====================================================================

    /// 编码器归零：标记当前位置为零点（cmd=0x50）。需随后 saveParams() 掉电保留。
    bool setZeroPosition();

    /// 设置位置偏移值（cmd=0x53），软标零：目标位置 = 编码器位置 - 偏移值。
    bool setPositionOffset(int32_t offset_cnt);

    /// 读取当前位置偏移值（cmd=0x54）。
    bool readPositionOffset(int32_t& offset_cnt);

    /// 读取原始编码器位置 cnt（cmd=0x08，不转换为弧度）。
    bool readPositionCnt(int32_t& cnt);

    // =====================================================================
    // 位置 / 速度 / 电流控制
    // =====================================================================

    /**
     * @brief 位置模式：设置目标位置（cmd=0x1E），自动进入位置模式。
     * @param position_rad 目标角度（输出端），单位弧度。
     */
    bool setTargetPosition(double position_rad);

    /// 速度模式：设置目标速度（cmd=0x1D）。
    bool setTargetVelocity(double velocity_rad_s);

    /// 电流模式：设置目标电流（cmd=0x1C），单位 mA。
    /// 电流设为 0 即「使能但无转矩输出」，用于解除抱闸（打开刹车）让电机可自由旋转。
    bool setTargetCurrent(int32_t current_ma);

    /// 设置 8 字节控制帧模式选择（cmd=0x71）：0=PT/MIT，1=轮廓位置。
    bool setEightByteMode(uint32_t mode);

    /// 读取 8 字节控制帧模式选择（cmd=0x71）。
    bool readEightByteMode(uint32_t& mode);

    /// 设置位置环比例增益 KP（cmd=0x2B）。
    bool setPositionKp(int32_t kp);

    /// 设置位置环微分增益 KD（cmd=0x2D）。
    bool setPositionKd(int32_t kd);

    /// 设置速度环比例/积分/微分增益（cmd=0x29 / 0x2A / 0x33）。
    bool setVelocityKp(int32_t kp);
    bool setVelocityKi(int32_t ki);
    bool setVelocityKd(int32_t kd);

    // =====================================================================
    // 状态读取
    // =====================================================================

    /// 读取当前位置（cmd=0x08），输出单位为弧度（输出端）。
    bool readPosition(double& position_rad);

    /// 读取当前速度（cmd=0x06），输出单位为 rad/s（输出端）。
    bool readVelocity(double& velocity_rad_s);

    /// 读取当前电流（cmd=0x04），单位 mA。
    bool readCurrent(int32_t& current_ma);

    /// 一次性读取电流+速度+位置（cmd=0x41，8 字节回复），用于高频采样减少读次数。
    /// @param current_ma     输出：电流 (mA)
    /// @param velocity_rad_s 输出：速度 (rad/s，输出端)
    /// @param position_rad   输出：位置 (rad，输出端)
    bool readCurrentVelocityPosition(int32_t& current_ma,
                                     double& velocity_rad_s,
                                     double& position_rad);

    /// 读取错误状态位（cmd=0x0A）。
    bool readErrorState(uint32_t& error_bits);

    /// 读取母线电压（cmd=0x14），单位 V。
    bool readBusVoltage(int32_t& voltage_v);

    /// 读取低压阈值（cmd=0x8C），单位 V。
    bool readLowVoltageThreshold(int32_t& voltage_v);

    /// 设置低压阈值（cmd=0x89），单位 V，重启生效。
    bool setLowVoltageThreshold(int32_t voltage_v);

    /// 设置减速比（默认 81，来自型号 "2-81"）。
    void setGearRatio(double ratio) { gear_ratio_ = ratio; }

private:
    // —— 协议换算常量 ——
    static constexpr double kPi = 3.14159265358979323846; ///< 圆周率
    static constexpr double kTwoPi = 2.0 * kPi;           ///< 2π
    static constexpr double kEncoderCpr = 262144.0;       ///< 双编码器一圈 cnt 数
    static constexpr double kDefaultGearRatio = 81.0;     ///< 默认减速比

    Config config_;                  ///< 配置快照
    MitModel model_;                 ///< 由 config_.motor_model 解析出的型号参数

    CanInterface* can_ = nullptr;    ///< 实际使用的 CAN（借用或自持）
    SocketCanInterface owned_can_;   ///< 自持模式下真实持有的接口
    bool owns_can_ = false;          ///< true = 自持，runMitTrajectory 负责 open/close
    bool can_open_ = false;          ///< 自持模式下当前是否已打开

    uint32_t tx_id_ = 1;                     ///< 发送 CAN ID
    uint32_t rx_id_ = 1;                     ///< 接收 CAN ID
    double gear_ratio_ = kDefaultGearRatio;  ///< 速度换算用减速比

    /// 最近一次甄别成功的电机响应帧（receiveMotorFrame 填写）。
    /// 引入它是为了在「总线上混有扭矩传感器等其它节点帧」时，
    /// 先按 rx_id_ + 功能码甄别、再把结果交给各读函数解析。
    CanFrame last_rx_;

    /// 发送 5 字节写命令: [cmd][int32 小端数据]。
    bool sendWriteCmd(uint8_t cmd, int32_t data);

    /// 发送 1 字节读命令，接收 5 字节返回并解析出 int32。
    bool readInt32(uint8_t cmd, int32_t& value);

    /// 逐帧接收并甄别，直到匹配本电机（rx_id_）的响应帧或超时。
    bool receiveMotorFrame(bool want_cmd_echo, uint8_t expected_cmd);

    /// 弧度（输出端）-> 编码 cnt（双编码器）。
    static int32_t radToCnt(double rad);

    /// 编码 cnt -> 弧度（输出端）。
    static double cntToRad(int32_t cnt);

    /// 输出端速度 (rad/s) -> 电机端 0.01 Hz 编码。
    int32_t radPerSToVel(double rad_s) const;

    /// 电机端 0.01 Hz 编码 -> 输出端速度 (rad/s)。
    double velToRadPerS(int32_t vel) const;
};

} // namespace taihu

#endif // TAIHU_MOTOR_CONTROLLER_H