#include "Motorctl_CAN/mit_protocol.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace taihu {

namespace {
constexpr double kPosMin = -12.5;
constexpr double kPosMax = 12.5;
constexpr double kSpeedMin = -18.0;
constexpr double kSpeedMax = 18.0;
constexpr double kKpMin = 0.0;
constexpr double kKpMax = 1000.0;
constexpr double kKdMin = 0.0;
constexpr double kKdMax = 30.0;

// 当前单腿实际电机配置：Y=CRA-RI30-40，电机自身减速比 101。
const MitModel k3040{"3040", "CRA-RI30-40-PRO", 101.0, 0.024, -3.3, 3.3, -2.0, 2.0};
// 当前单腿实际电机配置：P=CRA-RI50-60，电机自身减速比 81，Kt=0.089 Nm/A，
// 电流 ±9 A，扭矩 ±(6.6*2) Nm。当前现场测试型号为 3040/5060。
const MitModel k5060{"5060", "CRA-RI50-60-PRO", 81.0, 0.089, -13.2, 13.2, -9.0, 9.0};

const MitJointConfig kYJoint{"Y", "Y", "3040", 101.0, 1.0};
const MitJointConfig kPJoint{"P", "P", "5060", 81.0, 2.0};

double clamp(double v, double lo, double hi) {
    return std::max(lo, std::min(hi, v));
}
}

const MitModel& mitModel(const std::string& key) {
    if (key == "3040") return k3040;
    if (key == "5060") return k5060;
    throw std::invalid_argument("MIT 型号必须是 3040 或 5060");
}

const MitJointConfig& mitJointConfig(const std::string& key) {
    if (key == "Y" || key == "y") return kYJoint;
    if (key == "P" || key == "p") return kPJoint;
    throw std::invalid_argument("关节类型必须是 Y 或 P");
}

const MitJointConfig& mitLegJointConfig(unsigned joint_index) {
    switch (joint_index) {
        case 1:
        case 4:
            return kYJoint;
        case 2:
        case 3:
            return kPJoint;
        default:
            throw std::out_of_range("单腿关节序号必须是 1~4");
    }
}

uint16_t mitFloatToUint(double value, double low, double high, int bits) {
    if (!std::isfinite(value)) value = 0.0;
    value = clamp(value, low, high);
    const double scaled = (value - low) * ((1u << bits) - 1u) / (high - low);
    return static_cast<uint16_t>(scaled);
}

double mitUintToFloat(uint16_t value, double low, double high, int bits) {
    return static_cast<double>(value) * (high - low) / ((1u << bits) - 1u) + low;
}

CanFrame packMitCommand(const MitModel& model, uint32_t can_id,
                        double kp, double kd, double position_rad,
                        double speed_rad_s, double torque_nm) {
    const uint16_t kp_i = mitFloatToUint(kp, kKpMin, kKpMax, 12);
    const uint16_t kd_i = mitFloatToUint(kd, kKdMin, kKdMax, 9);
    const uint16_t pos_i = mitFloatToUint(position_rad, kPosMin, kPosMax, 16);
    const uint16_t spd_i = mitFloatToUint(speed_rad_s, kSpeedMin, kSpeedMax, 12);
    const uint16_t tor_i = mitFloatToUint(torque_nm, model.torque_min_nm,
                                          model.torque_max_nm, 12);
    CanFrame frame;
    frame.id = can_id;
    frame.dlc = 8;
    frame.data[0] = static_cast<uint8_t>(kp_i >> 7);
    frame.data[1] = static_cast<uint8_t>(((kp_i & 0x7F) << 1) | ((kd_i >> 8) & 1));
    frame.data[2] = static_cast<uint8_t>(kd_i & 0xFF);
    frame.data[3] = static_cast<uint8_t>(pos_i >> 8);
    frame.data[4] = static_cast<uint8_t>(pos_i & 0xFF);
    frame.data[5] = static_cast<uint8_t>(spd_i >> 4);
    frame.data[6] = static_cast<uint8_t>(((spd_i & 0x0F) << 4) | ((tor_i >> 8) & 0x0F));
    frame.data[7] = static_cast<uint8_t>(tor_i & 0xFF);
    return frame;
}

bool unpackMitFeedback(const MitModel& model, const CanFrame& frame,
                       MitFeedback& feedback) {
    if (frame.dlc < 8) return false;
    const uint16_t pos_i = static_cast<uint16_t>((frame.data[1] << 8) | frame.data[2]);
    const uint16_t spd_i = static_cast<uint16_t>((frame.data[3] << 4) | (frame.data[4] >> 4));
    const uint16_t cur_i = static_cast<uint16_t>(((frame.data[4] & 0x0F) << 8) | frame.data[5]);
    feedback.error_code = static_cast<int>(frame.data[0]) - 1;
    feedback.position_rad = mitUintToFloat(pos_i, kPosMin, kPosMax, 16);
    feedback.speed_rad_s = mitUintToFloat(spd_i, kSpeedMin, kSpeedMax, 12);
    feedback.current_a = mitUintToFloat(cur_i, model.current_min_a, model.current_max_a, 12);
    feedback.torque_nm = feedback.current_a * model.kt_nm_per_a * model.gear_ratio;
    feedback.coil_temp_c = (static_cast<double>(frame.data[6]) - 50.0) / 2.0;
    feedback.board_temp_c = (static_cast<double>(frame.data[7]) - 50.0) / 2.0;
    return true;
}

} // namespace taihu
