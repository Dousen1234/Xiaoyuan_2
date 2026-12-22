#include "joint_params.h"

#include <cmath>
#include <filesystem>
#include <sstream>
#include <stdexcept>

#include "json_lite.h"

namespace legs_single {

namespace {

[[noreturn]] void fail(const std::string& where, const std::string& message) {
    throw std::runtime_error("参数文档 [" + where + "] " + message);
}

/// 返回指针而不是引用：这些辅助函数都带 `const std::string&` 形参，
/// 返回引用会让 -Wdangling-reference 认为可能悬垂到临时 std::string 上。
const JsonValue* requireMember(const JsonValue& object, const std::string& where,
                               const std::string& key) {
    if (!object.isObject())
        fail(where, "必须是对象");
    const JsonValue* member = object.find(key);
    if (member == nullptr)
        fail(where, "缺少必填字段 \"" + key + "\"");
    return member;
}

double requireNumber(const JsonValue& object, const std::string& where,
                     const std::string& key) {
    const JsonValue* member = requireMember(object, where, key);
    if (!member->isNumber())
        fail(where, "字段 \"" + key + "\" 必须是数字，实际是 " +
                        std::string(member->typeName()));
    return member->number_value;
}

double optionalNumber(const JsonValue& object, const std::string& where,
                      const std::string& key, double fallback) {
    const JsonValue* member = object.find(key);
    if (member == nullptr)
        return fallback;
    if (!member->isNumber())
        fail(where, "字段 \"" + key + "\" 必须是数字，实际是 " +
                        std::string(member->typeName()));
    return member->number_value;
}

std::string requireString(const JsonValue& object, const std::string& where,
                          const std::string& key) {
    const JsonValue* member = requireMember(object, where, key);
    if (!member->isString())
        fail(where, "字段 \"" + key + "\" 必须是字符串，实际是 " +
                        std::string(member->typeName()));
    return member->string_value;
}

std::string optionalString(const JsonValue& object, const std::string& where,
                           const std::string& key, const std::string& fallback) {
    const JsonValue* member = object.find(key);
    if (member == nullptr)
        return fallback;
    if (!member->isString())
        fail(where, "字段 \"" + key + "\" 必须是字符串，实际是 " +
                        std::string(member->typeName()));
    return member->string_value;
}

unsigned requireUint(const JsonValue& object, const std::string& where,
                     const std::string& key) {
    const double v = requireNumber(object, where, key);
    if (v < 0.0 || std::floor(v) != v)
        fail(where, "字段 \"" + key + "\" 必须是非负整数");
    return static_cast<unsigned>(v);
}

unsigned optionalUint(const JsonValue& object, const std::string& where,
                      const std::string& key, unsigned fallback) {
    const JsonValue* member = object.find(key);
    if (member == nullptr)
        return fallback;
    if (!member->isNumber())
        fail(where, "字段 \"" + key + "\" 必须是数字，实际是 " +
                        std::string(member->typeName()));
    const double v = member->number_value;
    if (v < 0.0 || std::floor(v) != v)
        fail(where, "字段 \"" + key + "\" 必须是非负整数");
    return static_cast<unsigned>(v);
}

int optionalInt(const JsonValue& object, const std::string& where,
                const std::string& key, int fallback) {
    const double v = optionalNumber(object, where, key, static_cast<double>(fallback));
    if (std::floor(v) != v)
        fail(where, "字段 \"" + key + "\" 必须是整数");
    if (v < -2147483648.0 || v > 2147483647.0)
        fail(where, "字段 \"" + key + "\" 超出 int32 范围");
    return static_cast<int>(v);
}

/// 关节名 = 腿字母 + 电机 CAN ID，例如 A2 / C4。
std::string jointName(unsigned leg_index, unsigned motor_id) {
    static const char kLegLetters[] = "ABCD";
    if (leg_index >= 4)
        fail("joints", "腿序号必须在 0~3");
    return std::string(1, kLegLetters[leg_index]) + std::to_string(motor_id);
}

std::string toHex(unsigned value) {
    static const char kDigits[] = "0123456789ABCDEF";
    if (value == 0)
        return "0";
    std::string out;
    while (value > 0) {
        out.insert(out.begin(), kDigits[value & 0xF]);
        value >>= 4;
    }
    return out;
}

JointParams parseJoint(const JsonValue& object, const std::string& where,
                       unsigned leg_index, unsigned joint_slot,
                       const std::string& can_interface,
                       const LegsConfig& defaults) {
    JointParams p;
    p.leg_index = leg_index;
    p.joint_slot = joint_slot;

    p.joint_type = requireString(object, where, "joint_type");
    if (p.joint_type != "P" && p.joint_type != "Y")
        fail(where, "joint_type 必须是 \"P\" 或 \"Y\"，实际是 \"" + p.joint_type + "\"");

    p.motor_id = requireUint(object, where, "motor_id");
    if (p.motor_id == 0 || p.motor_id > 0x7FF)
        fail(where, "motor_id 必须是 1~2047 的标准帧 ID");

    p.name = jointName(leg_index, p.motor_id);
    p.can_interface = can_interface;

    // 槽位与电机 ID 的对应关系必须自洽，否则后面按「腿内顺序 Y1/P1/P2/Y2」
    // 装配时会把 P 关节当成 Y 关节处理，属于静默错误，必须当场拒绝。
    static const unsigned kExpectedId[5] = {0, 1, 2, 3, 4};
    if (p.motor_id != kExpectedId[joint_slot]) {
        std::ostringstream message;
        message << "槽位 " << joint_slot << "（"
                << (joint_slot == 1 || joint_slot == 4 ? "Y" : "P")
                << " 关节）要求 motor_id = " << kExpectedId[joint_slot]
                << "，实际是 " << p.motor_id
                << "。若要改电机 ID，必须同时改参数文档的槽位顺序。";
        fail(where, message.str());
    }
    const bool slot_is_y = (joint_slot == 1 || joint_slot == 4);
    if (slot_is_y != (p.joint_type == "Y")) {
        fail(where, "槽位 " + std::to_string(joint_slot) + " 与 joint_type \"" +
                        p.joint_type + "\" 不一致（1/4 为 Y，2/3 为 P）");
    }

    p.motor_model = requireString(object, where, "motor_model");
    if (p.motor_model != "3040" && p.motor_model != "5060")
        fail(where, "motor_model 必须是 \"3040\" 或 \"5060\"，实际是 \"" +
                        p.motor_model + "\"");
    // 型号与关节类型必须匹配：仓库里 mit_protocol.cpp 的装配表就是 Y=3040、P=5060。
    const std::string expected_model = (p.joint_type == "Y") ? "3040" : "5060";
    if (p.motor_model != expected_model) {
        fail(where, p.joint_type + " 关节的电机应为型号 \"" + expected_model +
                        "\"（见 src/leg/mit_protocol.cpp 的装配表），实际是 \"" +
                        p.motor_model + "\"");
    }

    p.trajectory_name = optionalString(object, where, "trajectory_name",
                                       "trajectory_" + p.name);
    p.log_name = optionalString(object, where, "log_name", "mit_log_" + p.name);

    p.motor_output_per_joint = optionalNumber(
        object, where, "motor_output_per_joint", (p.joint_type == "P") ? 2.0 : 1.0);
    p.joint_to_motor_sign = optionalNumber(object, where, "joint_to_motor_sign", 1.0);
    p.encoder_direction = optionalNumber(object, where, "encoder_direction", 1.0);
    if (p.joint_to_motor_sign == 0.0)
        fail(where, "joint_to_motor_sign 不能为 0");
    if (p.encoder_direction == 0.0)
        fail(where, "encoder_direction 不能为 0");
    if (p.motor_output_per_joint <= 0.0)
        fail(where, "motor_output_per_joint 必须为正");

    // ── 编码器：只有 P 关节有外挂编码器 ──────────────────────────────
    p.has_encoder = (p.joint_type == "P");
    if (p.has_encoder) {
        p.encoder_device = optionalString(object, where, "encoder_device",
                                          defaults.default_encoder_device);
        p.encoder_baud = optionalInt(object, where, "encoder_baud",
                                     defaults.default_encoder_baud);
        p.encoder_address = optionalUint(object, where, "encoder_address",
                                         defaults.default_encoder_address);
        if (p.encoder_device.empty())
            fail(where, "P 关节必须提供 encoder_device");
        if (p.encoder_baud <= 0)
            fail(where, "encoder_baud 必须为正");
        if (p.encoder_address > 31)
            fail(where, "encoder_address 必须在 0~31（BUS 协议 5 位地址）");
    }

    p.encoder_hz = optionalNumber(object, where, "encoder_hz", 200.0);
    p.encoder_receive_timeout_ms = optionalInt(object, where, "encoder_receive_timeout_ms", 6);
    p.max_consecutive_encoder_errors =
        optionalInt(object, where, "max_consecutive_encoder_errors", 10);
    p.encoder_max_step_margin =
        optionalNumber(object, where, "encoder_max_step_margin", 2.0);
    p.feedback_timeout_s = optionalNumber(object, where, "feedback_timeout_s", 0.05);
    p.zero_tolerance_deg = optionalNumber(object, where, "zero_tolerance_deg", 2.0);

    // ── 外环增益与前馈：必填，避免把「忘记写」当成 0 而静默失效 ──────
    p.kp_joint = requireNumber(object, where, "kp_joint");
    p.kd_joint = requireNumber(object, where, "kd_joint");
    p.ff_A = optionalNumber(object, where, "ff_A", 0.0);
    p.ff_B = optionalNumber(object, where, "ff_B", 0.0);
    p.ff_C = optionalNumber(object, where, "ff_C", 0.0);
    p.ff_Fc = optionalNumber(object, where, "ff_Fc", 0.0);
    p.ff_b = optionalNumber(object, where, "ff_b", 0.0);
    p.ff_couple_nm = optionalNumber(object, where, "ff_couple_nm", 0.0);
    p.ff_couple_slot = static_cast<int>(optionalNumber(object, where, "ff_couple_slot", 0.0));
    p.ff_velocity_deadband = optionalNumber(object, where, "ff_velocity_deadband", 0.005);
    p.ff_latch_realign_deg = optionalNumber(object, where, "ff_latch_realign_deg", 0.5);
    p.feedforward_joint_nm = optionalNumber(object, where, "feedforward_joint_nm", 0.0);

    // ── 安全：力矩钳位与反馈门限必填，其余有保守默认 ────────────────
    p.safety_scale = optionalNumber(object, where, "safety_scale", 1.0);
    p.max_command_motor_torque_nm =
        requireNumber(object, where, "max_command_motor_torque_nm");
    p.max_feedback_current_a = requireNumber(object, where, "max_feedback_current_a");
    p.max_feedback_motor_torque_nm =
        requireNumber(object, where, "max_feedback_motor_torque_nm");
    p.max_feedback_motor_speed_rad_s =
        requireNumber(object, where, "max_feedback_motor_speed_rad_s");
    p.joint_position_min_deg = requireNumber(object, where, "joint_position_min_deg");
    p.joint_position_max_deg = requireNumber(object, where, "joint_position_max_deg");
    p.max_tracking_error_deg = optionalNumber(object, where, "max_tracking_error_deg", 10.0);
    p.motor_feedback_timeout_s =
        optionalNumber(object, where, "motor_feedback_timeout_s", 0.15);
    p.startup_align_tolerance_deg =
        optionalNumber(object, where, "startup_align_tolerance_deg", 15.0);
    p.startup_timeout_s = optionalNumber(object, where, "startup_timeout_s", 1.0);

    p.velocity_filter_cutoff_hz =
        optionalNumber(object, where, "velocity_filter_cutoff_hz",
                       (p.joint_type == "P") ? 50.0 : 10.0);
    p.control_hz = optionalNumber(object, where, "control_hz", 200.0);
    p.print_hz = optionalNumber(object, where, "print_hz", 20.0);

    p.probe_motor_torque_nm = optionalNumber(object, where, "probe_motor_torque_nm", 0.20);
    p.probe_window_s = optionalNumber(object, where, "probe_window_s", 0.6);
    p.probe_snr_threshold = optionalNumber(object, where, "probe_snr_threshold", 6.0);

    p.homing_velocity_deg_per_s =
        optionalNumber(object, where, "homing_velocity_deg_per_s", 10.0);
    p.homing_tolerance_deg = optionalNumber(object, where, "homing_tolerance_deg", 1.0);
    p.homing_max_duration_s = optionalNumber(object, where, "homing_max_duration_s", 120.0);
    p.homing_min_duration_s = optionalNumber(object, where, "homing_min_duration_s", 0.5);
    p.homing_tracking_error_deg =
        optionalNumber(object, where, "homing_tracking_error_deg", 180.0);
    p.homing_position_margin_deg =
        optionalNumber(object, where, "homing_position_margin_deg", 5.0);

    p.validate();
    return p;
}

} // namespace

void JointParams::validate() const {
    const std::string where = name.empty() ? std::string("<未命名关节>") : name;

    if (control_hz <= 0.0)
        fail(where, "control_hz 必须为正");
    if (velocity_filter_cutoff_hz <= 0.0)
        fail(where, "velocity_filter_cutoff_hz 必须为正");
    if (velocity_filter_cutoff_hz * 2.0 > control_hz)
        fail(where, "velocity_filter_cutoff_hz 超过奈奎斯特频率（control_hz/2）");
    if (kp_joint < 0.0 || kd_joint < 0.0)
        fail(where, "kp_joint / kd_joint 不能为负");
    if (safety_scale <= 0.0)
        fail(where, "safety_scale 必须为正");
    if (max_command_motor_torque_nm <= 0.0)
        fail(where, "max_command_motor_torque_nm 必须为正，否则任何指令都会被判越限");
    if (max_feedback_current_a <= 0.0)
        fail(where, "max_feedback_current_a 必须为正");
    if (max_feedback_motor_torque_nm <= 0.0)
        fail(where, "max_feedback_motor_torque_nm 必须为正");
    if (max_feedback_motor_speed_rad_s <= 0.0)
        fail(where, "max_feedback_motor_speed_rad_s 必须为正");
    if (joint_position_min_deg >= joint_position_max_deg)
        fail(where, "joint_position_min_deg 必须小于 joint_position_max_deg");
    if (max_tracking_error_deg <= 0.0)
        fail(where, "max_tracking_error_deg 必须为正");
    if (feedback_timeout_s <= 0.0)
        fail(where, "feedback_timeout_s 必须为正");
    if (motor_feedback_timeout_s <= 0.0)
        fail(where, "motor_feedback_timeout_s 必须为正");
    if (startup_timeout_s <= 0.0)
        fail(where, "startup_timeout_s 必须为正");
    if (probe_motor_torque_nm < 0.0)
        fail(where, "probe_motor_torque_nm 不能为负");
    if (probe_motor_torque_nm > max_command_motor_torque_nm)
        fail(where, "probe_motor_torque_nm 超过 max_command_motor_torque_nm，探针不可用");
    if (probe_window_s <= 0.0)
        fail(where, "probe_window_s 必须为正");
    if (probe_snr_threshold <= 0.0)
        fail(where, "probe_snr_threshold 必须为正");
    if (homing_velocity_deg_per_s <= 0.0)
        fail(where, "homing_velocity_deg_per_s 必须为正");
    if (homing_tolerance_deg <= 0.0)
        fail(where, "homing_tolerance_deg 必须为正");
    if (homing_max_duration_s <= 0.0)
        fail(where, "homing_max_duration_s 必须为正");
    if (homing_min_duration_s < 0.0)
        fail(where, "homing_min_duration_s 不能为负");
    if (homing_tracking_error_deg <= 0.0)
        fail(where, "homing_tracking_error_deg 必须为正");
    if (homing_position_margin_deg < 0.0)
        fail(where, "homing_position_margin_deg 不能为负");

    // 力矩钳位与跟踪误差门限的相对关系是现场最常踩的坑：若「误差门限 × kp」
    // 远小于力矩钳位，那么钳位永远等不到触发点，配置看起来有保护实际从不生效。
    if (kp_joint > 0.0) {
        const double torque_at_error_limit = kp_joint * max_tracking_error_deg *
                                             3.14159265358979323846 / 180.0;
        const double joint_torque_limit =
            max_command_motor_torque_nm * motor_output_per_joint;
        if (torque_at_error_limit > joint_torque_limit * 8.0) {
            std::ostringstream message;
            message << "kp_joint × max_tracking_error_deg = " << torque_at_error_limit
                    << " Nm(关节端) 远大于力矩钳位换算的 " << joint_torque_limit
                    << " Nm(关节端)；请确认这是有意为之（力矩钳位会先触发）";
            fail(where, message.str());
        }
    }

    if (has_encoder) {
        if (encoder_hz <= 0.0)
            fail(where, "encoder_hz 必须为正");
        if (encoder_receive_timeout_ms <= 0)
            fail(where, "encoder_receive_timeout_ms 必须为正");
        if (max_consecutive_encoder_errors <= 0)
            fail(where, "max_consecutive_encoder_errors 必须为正");
        if (encoder_max_step_margin < 1.0)
            fail(where, "encoder_max_step_margin 不能小于 1.0（否则物理限速内的正常帧会被误杀）");
        if (zero_tolerance_deg <= 0.0)
            fail(where, "zero_tolerance_deg 必须为正");
        // 单次读取预算超过整个反馈超时窗口时，编码器线程永远来不及产出第二帧，
        // 控制环会一直被判定成「样点过旧」。
        const double budget_s = static_cast<double>(encoder_receive_timeout_ms) / 1000.0;
        if (budget_s > feedback_timeout_s)
            fail(where, "encoder_receive_timeout_ms 超过 feedback_timeout_s，"
                        "编码器线程无法在超时窗口内产出样点");
    }
}

void LegParams::validate() const {
    const std::string where = name.empty() ? std::string("<未命名腿>") : name;
    if (can_interface.empty())
        fail(where, "can_interface 不能为空");
    if (joints.size() != 4)
        fail(where, "一条腿必须恰好 4 个关节（Y1/P1/P2/Y2），实际 " +
                        std::to_string(joints.size()) + " 个");
    for (std::size_t i = 0; i < joints.size(); ++i) {
        const JointParams& j = joints[i];
        if (j.leg_index != leg_index)
            fail(where, "关节 " + j.name + " 的 leg_index 与所属腿不一致");
        if (j.joint_slot != i + 1)
            fail(where, "关节顺序必须是 Y1/P1/P2/Y2，第 " + std::to_string(i + 1) +
                            " 个却是槽位 " + std::to_string(j.joint_slot));
        if (j.can_interface != can_interface)
            fail(where, "关节 " + j.name + " 的 can_interface 与腿不一致");
    }
}

const JointParams* LegsConfig::findJoint(const std::string& name) const {
    for (const LegParams& leg : legs) {
        for (const JointParams& joint : leg.joints) {
            if (joint.name == name)
                return &joint;
        }
    }
    return nullptr;
}

std::vector<const JointParams*> LegsConfig::allJoints() const {
    std::vector<const JointParams*> result;
    result.reserve(legs.size() * 4);
    for (const LegParams& leg : legs) {
        for (const JointParams& joint : leg.joints)
            result.push_back(&joint);
    }
    return result;
}

void LegsConfig::validate() const {
    if (legs.size() != 4)
        throw std::runtime_error("参数文档必须定义 4 条腿（A/B/C/D），实际 " +
                                 std::to_string(legs.size()) + " 条");

    // 每条腿独占一条 CAN 总线，且同一条腿上电机 ID 不能重复。
    for (std::size_t i = 0; i < legs.size(); ++i) {
        if (legs[i].can_interface.empty())
            throw std::runtime_error("腿 " + legs[i].name + " 的 can_interface 为空");
        for (std::size_t k = 0; k < i; ++k) {
            if (legs[k].can_interface == legs[i].can_interface) {
                throw std::runtime_error("腿 " + legs[k].name + " 与腿 " + legs[i].name +
                                         " 占用了同一条总线 " + legs[i].can_interface +
                                         "；每条腿必须独占一条 CAN 总线");
            }
        }
        std::vector<std::string> names;
        for (const JointParams& joint : legs[i].joints) {
            for (const std::string& seen : names) {
                if (seen == joint.name) {
                    throw std::runtime_error("关节名重复：" + joint.name);
                }
            }
            names.push_back(joint.name);
        }
    }

    const auto joints = allJoints();
    if (joints.size() != 16)
        throw std::runtime_error("整机应有 16 个关节，实际 " + std::to_string(joints.size()) +
                                 " 个");

    // 编码器串口冲突不在加载阶段硬拦：单关节调试时两个 P 关节都写
    // /dev/ttyUSB0 + 0x1F 是完全正常的（物理上只插了一个编码器）。
    // 真正同时闭环多个 P 关节时由 encoderSharingConflicts() 报出来。
}

std::vector<std::string> LegsConfig::encoderSharingConflicts() const {
    std::vector<std::string> conflicts;

    // 同一设备 + 同一地址被两个关节同时占用 → 应答会互相踩，必须改地址或分设备。
    for (const LegParams& leg : legs) {
        for (std::size_t i = 0; i < leg.joints.size(); ++i) {
            const JointParams& a = leg.joints[i];
            if (!a.has_encoder)
                continue;
            for (std::size_t k = i + 1; k < leg.joints.size(); ++k) {
                const JointParams& b = leg.joints[k];
                if (!b.has_encoder)
                    continue;
                if (a.encoder_device != b.encoder_device)
                    continue;
                if (a.encoder_address == b.encoder_address) {
                    conflicts.push_back(
                        "关节 " + a.name + " 与 " + b.name + " 共用编码器设备 " +
                        a.encoder_device + " 且地址同为 0x" +
                        toHex(a.encoder_address) +
                        "；同一条腿上要同时闭环这两个关节，必须先把其中一个改成别的地址"
                        "（见 src/mpt/mpt_encoder.cpp 的 setBusAddress）");
                }
            }
        }
    }

    // 跨腿共用同一个设备路径：只有当「同设备 + 同地址」时才会真的串味，
    // 不同地址可以挂同一条 485 总线（BUS 协议靠地址区分，见 docs/mpt_encoder_joint_test.md）。
    for (std::size_t i = 0; i < legs.size(); ++i) {
        for (std::size_t k = i + 1; k < legs.size(); ++k) {
            for (const JointParams& a : legs[i].joints) {
                if (!a.has_encoder)
                    continue;
                for (const JointParams& b : legs[k].joints) {
                    if (!b.has_encoder)
                        continue;
                    if (a.encoder_device != b.encoder_device)
                        continue;
                    if (a.encoder_address != b.encoder_address)
                        continue;
                    conflicts.push_back(
                        "腿 " + legs[i].name + " 的 " + a.name + " 与腿 " + legs[k].name +
                        " 的 " + b.name + " 共用编码器设备 " + a.encoder_device +
                        " 且地址同为 0x" + toHex(a.encoder_address) +
                        "；两条腿同时运行时必须先把其中一个改成别的地址"
                        "（见 src/mpt/mpt_encoder.cpp 的 setBusAddress）");
                }
            }
        }
    }

    return conflicts;
}

const std::vector<std::string>& paramsFileCandidates() {
    static const std::vector<std::string> kCandidates = {
        "legs_joint_params.json",
        "params/joint/legs_joint_params.json",
        "../params/joint/legs_joint_params.json",
        "../../params/joint/legs_joint_params.json",
    };
    return kCandidates;
}

std::string locateParamsFile() {
    namespace fs = std::filesystem;
    for (const std::string& candidate : paramsFileCandidates()) {
        std::error_code ec;
        if (fs::is_regular_file(candidate, ec)) return candidate;
    }
    return std::string();
}

std::string describeParamsSearch() {
    std::string out;
    for (const std::string& candidate : paramsFileCandidates()) {
        if (!out.empty()) out += "、";
        out += candidate;
    }
    return out;
}

LegsConfig loadLegsConfig(const std::string& path) {
    const JsonValue root = loadJsonFile(path);
    if (!root.isObject())
        throw std::runtime_error("参数文档根节点必须是对象：" + path);

    LegsConfig config;
    if (const JsonValue* encoder_defaults = root.find("encoder_defaults")) {
        config.default_encoder_device =
            optionalString(*encoder_defaults, "encoder_defaults", "device",
                           config.default_encoder_device);
        config.default_encoder_baud =
            optionalInt(*encoder_defaults, "encoder_defaults", "baud",
                        config.default_encoder_baud);
        config.default_encoder_address =
            optionalUint(*encoder_defaults, "encoder_defaults", "address",
                         config.default_encoder_address);
    }

    const JsonValue* legs = requireMember(root, "root", "legs");
    if (!legs->isArray())
        fail("root", "字段 \"legs\" 必须是数组");
    if (legs->array_value.empty())
        fail("root", "字段 \"legs\" 不能为空");

    for (std::size_t leg_index = 0; leg_index < legs->array_value.size(); ++leg_index) {
        const JsonValue& leg_json = legs->array_value[leg_index];
        static const char kLegLetters[] = "ABCD";
        const std::string leg_where =
            "legs[" + std::to_string(leg_index) + "]";
        if (!leg_json.isObject())
            fail(leg_where, "必须是对象");

        LegParams leg;
        leg.name = optionalString(leg_json, leg_where, "name",
                                  std::string(1, kLegLetters[leg_index % 4]));
        leg.leg_index = leg_index;

        // 腿级 can_interface 允许写成 "auto"（按 A→can0、B→can1 自动分配），
        // 也允许显式写死，方便现场把某条腿换到别的通道上。
        std::string can_interface = optionalString(leg_json, leg_where, "can_interface", "");
        if (can_interface.empty() || can_interface == "auto")
            can_interface = "can" + std::to_string(leg_index);
        leg.can_interface = can_interface;

        const JsonValue* joints = requireMember(leg_json, leg_where, "joints");
        if (!joints->isArray())
            fail(leg_where, "字段 \"joints\" 必须是数组");
        if (joints->array_value.size() != 4)
            fail(leg_where, "字段 \"joints\" 必须恰好 4 项（Y1/P1/P2/Y2），实际 " +
                                std::to_string(joints->array_value.size()) + " 项");

        for (std::size_t slot = 0; slot < joints->array_value.size(); ++slot) {
            const std::string joint_where =
                leg_where + ".joints[" + std::to_string(slot) + "]";
            leg.joints.push_back(parseJoint(joints->array_value[slot], joint_where, leg_index,
                                            static_cast<unsigned>(slot) + 1, can_interface,
                                            config));
        }

        leg.validate();
        config.legs.push_back(std::move(leg));
    }

    config.validate();
    return config;
}

std::string describeJoint(const JointParams& params) {
    std::ostringstream out;
    out.setf(std::ios::fixed);
    out.precision(3);
    out << params.name << " [" << params.joint_type << "/" << params.motor_model
        << "] " << params.can_interface << " id=" << params.motor_id
        << " kp=" << params.kp_joint << " kd=" << params.kd_joint
        << " sign=" << params.joint_to_motor_sign
        << " ratio=" << params.motor_output_per_joint
        << " limit=[" << params.joint_position_min_deg << ","
        << params.joint_position_max_deg << "]deg"
        << " tau_max=" << params.max_command_motor_torque_nm << "Nm"
        << " home=" << params.homing_velocity_deg_per_s << "deg/s";
    if (params.has_encoder) {
        out << " enc=" << params.encoder_device << "@" << params.encoder_baud
            << "(0x" << toHex(params.encoder_address) << ")"
            << " dir=" << params.encoder_direction;
    }
    return out.str();
}

} // namespace legs_single