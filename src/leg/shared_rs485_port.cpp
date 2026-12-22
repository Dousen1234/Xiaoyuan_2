#include "shared_rs485_port.h"

#include <chrono>

namespace legs_single {

bool SharedRs485Port::open(const std::string& device, int baudrate, std::string* err) {
    std::unique_lock<std::timed_mutex> lock(mutex_, std::defer_lock);
    if (!lock.try_lock_for(std::chrono::milliseconds(200))) {
        if (err)
            *err = "打开共享编码器串口时总线被占用";
        return false;
    }
    if (port_.isOpen() && device == device_ && baudrate == baudrate_) {
        return true;
    }
    if (port_.isOpen())
        port_.close();
    std::string error;
    if (!port_.open(device, baudrate, &error)) {
        if (err)
            *err = error;
        device_.clear();
        baudrate_ = 0;
        return false;
    }
    device_ = device;
    baudrate_ = baudrate;
    return true;
}

void SharedRs485Port::close() {
    std::unique_lock<std::timed_mutex> lock(mutex_, std::defer_lock);
    if (!lock.try_lock_for(std::chrono::milliseconds(200)))
        return;
    port_.close();
    device_.clear();
    baudrate_ = 0;
}

bool SharedRs485Port::isOpen() const {
    std::unique_lock<std::timed_mutex> lock(mutex_, std::defer_lock);
    if (!lock.try_lock_for(std::chrono::milliseconds(200)))
        return false;
    return port_.isOpen();
}

std::unique_lock<std::timed_mutex> SharedRs485Port::acquire(int timeout_ms) {
    std::unique_lock<std::timed_mutex> lock(mutex_, std::defer_lock);
    if (timeout_ms > 0) {
        // 等不到就返回未持锁的 unique_lock，由调用方按「总线忙」处理。
        if (!lock.try_lock_for(std::chrono::milliseconds(timeout_ms)))
            lock.unlock();
    } else {
        lock.lock();
    }
    return lock;
}

} // namespace legs_single