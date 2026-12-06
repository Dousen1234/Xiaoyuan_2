#include "can_bus.h"

#include <algorithm>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace ws {

namespace {

int32_t littleEndianInt32(const uint8_t* data) {
    return static_cast<int32_t>(static_cast<uint32_t>(data[1]) |
                                (static_cast<uint32_t>(data[2]) << 8) |
                                (static_cast<uint32_t>(data[3]) << 16) |
                                (static_cast<uint32_t>(data[4]) << 24));
}

} // namespace

CanBus::CanBus(std::string interface_name, int bitrate)
    : interface_(std::move(interface_name)), bitrate_(bitrate) {}

CanBus::~CanBus() { stop(); }

// ---------------------------------------------------------------------------
// 关节登记
// ---------------------------------------------------------------------------

void CanBus::attachJoint(unsigned motor_id, const ws::MitModel& model) {
    if (opened_.load()) {
        throw std::logic_error("CanBus::attachJoint 只能在 start() 之前调用");
    }
    std::lock_guard<std::mutex> lock(slots_mutex_);
    for (const auto& slot : slots_) {
        if (slot.motor_id == motor_id) {
            throw std::runtime_error("CanBus(" + interface_ + ") 重复登记电机 ID " +
                                     std::to_string(motor_id));
        }
    }
    JointSlot slot;
    slot.motor_id = motor_id;
    slot.model = model;
    slots_.push_back(std::move(slot));
    // 保持 ID 升序，分发时可以用二分；ID 数量很少，顺序查找也足够，
    // 这里只为输出稳定。
    std::sort(slots_.begin(), slots_.end(),
              [](const JointSlot& a, const JointSlot& b) { return a.motor_id < b.motor_id; });
}

bool CanBus::hasJoint(unsigned motor_id) const {
    std::lock_guard<std::mutex> lock(slots_mutex_);
    return findSlot(motor_id) != nullptr;
}

std::vector<unsigned> CanBus::jointIds() const {
    std::lock_guard<std::mutex> lock(slots_mutex_);
    std::vector<unsigned> ids;
    ids.reserve(slots_.size());
    for (const auto& slot : slots_) ids.push_back(slot.motor_id);
    return ids;
}

CanBus::JointSlot* CanBus::findSlot(unsigned motor_id) {
    for (auto& slot : slots_) {
        if (slot.motor_id == motor_id) return &slot;
    }
    return nullptr;
}

const CanBus::JointSlot* CanBus::findSlot(unsigned motor_id) const {
    for (const auto& slot : slots_) {
        if (slot.motor_id == motor_id) return &slot;
    }
    return nullptr;
}

// ---------------------------------------------------------------------------
// 生命周期
// ---------------------------------------------------------------------------

void CanBus::start() {
    if (opened_.load()) return;
    {
        std::lock_guard<std::mutex> lock(slots_mutex_);
        if (slots_.empty()) {
            throw std::runtime_error("CanBus(" + interface_ + ") 没有登记任何关节");
        }
    }
    if (!can_.open(interface_.c_str(), bitrate_)) {
        throw std::runtime_error(
            "无法打开 CAN 接口 " + interface_ +
            "。请确认已执行：ip link set " + interface_ + " type can bitrate " +
            std::to_string(bitrate_) + " && ip link set " + interface_ + " up");
    }
    opened_.store(true);
    stop_.store(false);
    receiver_ = std::thread(&CanBus::receiveLoop, this);
}

void CanBus::stop() {
    if (!opened_.load()) return;
    stop_.store(true);
    response_cv_.notify_all();
    if (receiver_.joinable()) receiver_.join();
    can_.close();
    opened_.store(false);
}

// ---------------------------------------------------------------------------
// 接收线程：唯一的 socket 读者
// ---------------------------------------------------------------------------

void CanBus::receiveLoop() {
    ws::CanFrame frame{};
    while (!stop_.load()) {
        // 20 ms 超时：既有足够低的空转占用，又能保证 stop_ 及时生效。
        if (!can_.receive(frame, 20)) continue;
        if (frame.is_extended) {
            // 本工程全部使用标准 11 位 ID，扩展帧只可能来自别的设备。
            bumpUnknown();
            continue;
        }
        bumpReceived();

        // ⓪ 手爪反馈帧（base+1..base+3）：先于 MIT 判定拦截，避免手爪状态帧
        //    data[0]=seq 较小被误认为 MIT 反馈。
        {
            std::lock_guard<std::mutex> lock(claw_mutex_);
            if (claw_.base_id != 0 && frame.id > claw_.base_id &&
                frame.id <= claw_.base_id + 3 && frame.dlc == 8) {
                auto& e = claw_.entries[frame.id - claw_.base_id];
                e.frame = frame;
                e.stamp = Clock::now();
                e.valid = true;
                bumpFeedback();
                continue;
            }
        }

        // ① MIT 反馈帧优先判定：dlc==8 且 data[0] = error_code + 1。
        //    必须先于应答判定，否则 error_code=1 的反馈帧（data[0]==0x02）
        //    会和「0x02 停止命令」的应答混淆。
        if (frame.dlc == 8 && frame.data[0] <= kMaxMitErrorByte) {
            bool delivered = false;
            {
                std::lock_guard<std::mutex> lock(slots_mutex_);
                JointSlot* slot = findSlot(frame.id);
                if (slot != nullptr) {
                    ws::MitFeedback decoded{};
                    if (ws::unpackMitFeedback(slot->model, frame, decoded)) {
                        slot->value = decoded;
                        slot->stamp = Clock::now();
                        slot->valid = true;
                        ++slot->received;
                        delivered = true;
                    }
                }
            }
            // ★ 先释放 slots_mutex_ 再动统计：statsLine() 是「先统计后关节」的
            //   加锁顺序，这里若嵌套持锁就会构成 ABBA 死锁。
            if (delivered) {
                bumpFeedback();
                continue;
            }
        }

        // ② 写命令应答：ID 有挂起请求，且 dlc>=5 且 data[0] 正好是那个命令码。
        bool matched = false;
        {
            std::lock_guard<std::mutex> lock(response_mutex_);
            auto it = responses_.find(frame.id);
            if (it != responses_.end() && !it->second.ready && frame.dlc >= 5 &&
                it->second.cmd == frame.data[0]) {
                it->second.frame = frame;
                it->second.ready = true;
                matched = true;
            }
        }
        if (matched) {
            bumpResponses();
            response_cv_.notify_all();
            continue;
        }

        bumpUnknown();
    }
}

void CanBus::bumpReceived() {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    ++stats_.received;
}

void CanBus::bumpFeedback() {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    ++stats_.feedback;
}

void CanBus::bumpResponses() {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    ++stats_.responses;
}

void CanBus::bumpUnknown() {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    ++stats_.unknown;
}

// ---------------------------------------------------------------------------
// 反馈信箱
// ---------------------------------------------------------------------------

bool CanBus::latestFeedback(unsigned motor_id, ws::MitFeedback* out,
                            Clock::time_point* stamp) const {
    std::lock_guard<std::mutex> lock(slots_mutex_);
    const JointSlot* slot = findSlot(motor_id);
    if (slot == nullptr || !slot->valid) return false;
    if (out != nullptr) *out = slot->value;
    if (stamp != nullptr) *stamp = slot->stamp;
    return true;
}

double CanBus::feedbackAgeSec(unsigned motor_id) const {
    std::lock_guard<std::mutex> lock(slots_mutex_);
    const JointSlot* slot = findSlot(motor_id);
    if (slot == nullptr || !slot->valid) return 1e9;
    return std::chrono::duration<double>(Clock::now() - slot->stamp).count();
}

// ---------------------------------------------------------------------------
// 发送
// ---------------------------------------------------------------------------

void CanBus::attachClaw(unsigned base_id) {
    if (opened_.load()) {
        throw std::logic_error("CanBus::attachClaw 只能在 start() 之前调用");
    }
    std::lock_guard<std::mutex> lock(claw_mutex_);
    claw_.base_id = base_id;
}

bool CanBus::latestClawFrame(unsigned offset, uint8_t data[8], uint8_t* dlc,
                             Clock::time_point* stamp) const {
    if (offset < 1 || offset > 3) return false;
    std::lock_guard<std::mutex> lock(claw_mutex_);
    const auto& e = claw_.entries[offset];
    if (!e.valid) return false;
    std::memcpy(data, e.frame.data, 8);
    *dlc = e.frame.dlc;
    if (stamp) *stamp = e.stamp;
    return true;
}

bool CanBus::sendClawFrame(unsigned base_id, const uint8_t data[8]) {
    ws::CanFrame f;
    f.id = base_id;
    f.dlc = 8;
    std::memcpy(f.data, data, 8);
    return sendFrame(f);
}

bool CanBus::sendFrame(const ws::CanFrame& frame) {
    if (!opened_.load()) return false;
    std::lock_guard<std::mutex> lock(send_mutex_);
    if (can_.send(frame)) return true;
    std::lock_guard<std::mutex> stats_lock(stats_mutex_);
    ++stats_.send_failures;
    return false;
}

bool CanBus::sendMitTorque(unsigned motor_id, double motor_torque_nm) {
    ws::MitModel model{};
    {
        std::lock_guard<std::mutex> lock(slots_mutex_);
        const JointSlot* slot = findSlot(motor_id);
        if (slot == nullptr) return false;
        model = slot->model;
    }
    // 位置/速度/Kp/Kd 全填 0：外环 PD 在关节端按编码器算，驱动器只当力矩源。
    const ws::CanFrame frame =
        ws::packMitCommand(model, motor_id, 0.0, 0.0, 0.0, 0.0, motor_torque_nm);
    return sendFrame(frame);
}

void CanBus::sendStop(unsigned motor_id) {
    ws::CanFrame frame{};
    frame.id = motor_id;
    frame.dlc = 1;
    frame.data[0] = 0x02;
    if (!sendFrame(frame)) {
        std::cerr << "停止帧发送失败（CAN " << interface_ << " ID " << motor_id
                  << "），请使用现场急停\n";
    }
}

// ---------------------------------------------------------------------------
// 同步命令
// ---------------------------------------------------------------------------

bool CanBus::commandRoundTrip(unsigned motor_id, uint8_t cmd, const uint8_t* payload,
                              uint8_t dlc, ws::CanFrame* out, int timeout_ms) {
    if (!opened_.load()) return false;
    if (dlc > 8) return false;

    {
        std::lock_guard<std::mutex> lock(response_mutex_);
        auto it = responses_.find(motor_id);
        if (it != responses_.end()) {
            // 同一个 ID 上不允许两条同步命令叠在一起：应答只能靠命令码区分，
            // 叠起来就会互相吃掉对方的应答。
            return false;
        }
        ResponseSlot slot;
        slot.cmd = cmd;
        responses_[motor_id] = slot;
    }

    ws::CanFrame tx{};
    tx.id = motor_id;
    tx.dlc = dlc;
    if (dlc > 0) tx.data[0] = cmd;
    if (payload != nullptr) {
        for (uint8_t i = 1; i < dlc; ++i) tx.data[i] = payload[i - 1];
    }

    bool ok = false;
    if (sendFrame(tx)) {
        std::unique_lock<std::mutex> lock(response_mutex_);
        auto& slot = responses_[motor_id];
        const bool signalled = response_cv_.wait_for(
            lock, std::chrono::milliseconds(timeout_ms),
            [this, &slot] { return slot.ready || stop_.load(); });
        ok = signalled && slot.ready;
        if (ok && out != nullptr) *out = slot.frame;
    }

    std::lock_guard<std::mutex> lock(response_mutex_);
    responses_.erase(motor_id);
    return ok;
}

bool CanBus::readInt32(unsigned motor_id, uint8_t cmd, int32_t* value, int timeout_ms) {
    ws::CanFrame rx{};
    if (!commandRoundTrip(motor_id, cmd, nullptr, 1, &rx, timeout_ms)) return false;
    if (rx.dlc < 5) return false;
    if (value != nullptr) *value = littleEndianInt32(rx.data);
    return true;
}

bool CanBus::writeInt32(unsigned motor_id, uint8_t cmd, int32_t value) {
    uint8_t payload[4];
    payload[0] = static_cast<uint8_t>(value & 0xFF);
    payload[1] = static_cast<uint8_t>((value >> 8) & 0xFF);
    payload[2] = static_cast<uint8_t>((value >> 16) & 0xFF);
    payload[3] = static_cast<uint8_t>((value >> 24) & 0xFF);
    ws::CanFrame frame{};
    frame.id = motor_id;
    frame.dlc = 5;
    frame.data[0] = cmd;
    for (int i = 0; i < 4; ++i) frame.data[i + 1] = payload[i];
    return sendFrame(frame);
}

bool CanBus::readMitMode(unsigned motor_id, uint32_t* mode) {
    ws::CanFrame rx{};
    if (!commandRoundTrip(motor_id, 0x71, nullptr, 1, &rx, 500)) return false;
    if (rx.dlc < 5) return false;
    const uint32_t value = static_cast<uint32_t>(littleEndianInt32(rx.data));
    if (mode != nullptr) *mode = value;
    return true;
}

bool CanBus::setMitMode(unsigned motor_id) {
    // 0x71=0 表示 8 字节帧走人型接口（PT/MIT）语义。写命令没有应答，
    // 必须再读回复核，否则「模式没设进去」会在后续 MIT 帧上表现为完全不响应。
    if (!writeInt32(motor_id, 0x71, 0)) return false;
    // 原 demo 在此 sleep 20 ms 后用 drain() 清掉残留；共用总线不能 drain，
    // 靠命令码比对来甄别应答即可。
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    uint32_t mode = 0xFFFFFFFFu;
    return readMitMode(motor_id, &mode) && mode == 0;
}

bool CanBus::readBusVoltage(unsigned motor_id, int32_t* voltage_v) {
    return readInt32(motor_id, 0x14, voltage_v);
}

bool CanBus::readLowVoltageThreshold(unsigned motor_id, int32_t* voltage_v) {
    return readInt32(motor_id, 0x8C, voltage_v);
}

bool CanBus::readErrorBits(unsigned motor_id, uint32_t* bits) {
    int32_t value = 0;
    if (!readInt32(motor_id, 0x0A, &value)) return false;
    if (bits != nullptr) *bits = static_cast<uint32_t>(value);
    return true;
}

bool CanBus::clearErrorBits(unsigned motor_id) {
    // 0x0B 是**无参数**写命令，必须 DLC=1。
    // 旧实现借用 writeInt32() 发 DLC=5（多带 4 个 0 字节），驱动器会把整帧丢掉，
    // 现场表现就是「0x0A 读出来有错，清了再读还有」。
    // src/leg/motor_controller.cpp:363 clearError() 与 tests/ 下所有实机验证过的
    // 清错实现都是 DLC=1，这里照抄。
    ws::CanFrame frame{};
    frame.id = motor_id;
    frame.dlc = 1;
    frame.data[0] = 0x0B;
    return sendFrame(frame);
}

bool CanBus::releaseBrake(unsigned motor_id, int attempts) {
    // 0x1C（设置目标电流）写 0 = 目标电流清零，驱动器由此解除抱闸。
    //
    // 该命令没有应答帧，readInt32(id, 0x1C) 永远超时，不能用它验证。可用的唯一
    // 证据链是「0x71 能在写 0x1C 之后正常读回 == 0」——它证明这一路收发仍然通，
    // 否则就是帧根本没到驱动器。真正的出力验证留给关节层的力矩探针。
    if (attempts < 1) attempts = 1;
    for (int i = 0; i < attempts; ++i) {
        if (writeInt32(motor_id, 0x1C, 0)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            if (setMitMode(motor_id)) return true;
        }
        // 失败重试之间留一点间隔，避免与驱动器上电自检的静默窗口重叠。
        if (i + 1 < attempts)
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
    }
    return false;
}

CanBus::Stats CanBus::stats() const {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    return stats_;
}

std::string CanBus::statsLine() const {
    Stats s;
    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        s = stats_;
    }
    std::string text = interface_ + ": 收帧 " + std::to_string(s.received) +
                       "（反馈 " + std::to_string(s.feedback) + "，应答 " +
                       std::to_string(s.responses) + "，未识别 " +
                       std::to_string(s.unknown) + "），发送失败 " +
                       std::to_string(s.send_failures);
    std::lock_guard<std::mutex> lock(slots_mutex_);
    for (const auto& slot : slots_) {
        text += "\n  ID " + std::to_string(slot.motor_id) + " 反馈 " +
                std::to_string(slot.received) + " 帧";
        if (!slot.valid) text += "（从未收到有效帧）";
    }
    return text;
}

} // namespace ws