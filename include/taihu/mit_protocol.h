#ifndef TAIHU_MIT_PROTOCOL_H
#define TAIHU_MIT_PROTOCOL_H

#include <cstdint>
#include <string>

#include "taihu/can_interface.h"

namespace taihu {

struct MitModel {
    std::string key;
    std::string name;
    // CRA 电机自身减速比。这里不包含单腿 P 关节外部的 1:2 锥齿轮副。
    double gear_ratio;
    double kt_nm_per_a;
    double torque_min_nm;
    double torque_max_nm;
    double current_min_a;
    double current_max_a;
};

const MitModel& mitModel(const std::string& key);

/// 单腿关节装配参数。
///
/// motor_output_per_joint 表示“电机减速箱输出端角度 / 关节端角度”：
/// Y 关节为 1，P 关节因 1:2 锥齿轮副为 2。
/// jointGearRatio() 是速度、力矩换算使用的关节端总减速比：
/// Y = 101，P = 81 * 2 = 162。
struct MitJointConfig {
    std::string key;
    std::string axis;
    std::string motor_model;
    double motor_gear_ratio;
    double motor_output_per_joint;

    double jointGearRatio() const {
        return motor_gear_ratio * motor_output_per_joint;
    }
};

/// 按关节类型取得单腿装配参数（"Y" 或 "P"）。
const MitJointConfig& mitJointConfig(const std::string& key);

/// 按单腿关节序号取得配置：1/4 为 Y，2/3 为 P。
const MitJointConfig& mitLegJointConfig(unsigned joint_index);

struct MitFeedback {
    int error_code = 0;
    double position_rad = 0.0;
    double speed_rad_s = 0.0;
    double current_a = 0.0;
    double torque_nm = 0.0;
    double coil_temp_c = 0.0;
    double board_temp_c = 0.0;
};

uint16_t mitFloatToUint(double value, double low, double high, int bits);
double mitUintToFloat(uint16_t value, double low, double high, int bits);

CanFrame packMitCommand(const MitModel& model, uint32_t can_id,
                        double kp, double kd, double position_rad,
                        double speed_rad_s, double torque_nm);

bool unpackMitFeedback(const MitModel& model, const CanFrame& frame,
                       MitFeedback& feedback);

} // namespace taihu

#endif
