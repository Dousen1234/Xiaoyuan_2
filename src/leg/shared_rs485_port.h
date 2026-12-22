#ifndef LEGS_SINGLE_SHARED_RS485_PORT_H
#define LEGS_SINGLE_SHARED_RS485_PORT_H

#include <mutex>
#include <string>

#include "taihu/mpt_encoder.h"

namespace legs_single {

/**
 * @file shared_rs485_port.h
 * @brief 进程内共享一条 RS485 总线（如 /dev/ttyUSB0）上的多颗 MPT 编码器。
 *
 * 为什么需要它：`taihu::Rs485Port` 是裸 fd 封装，既没有互斥也没有 `O_EXCL` /
 * `TIOCEXCL` 之类的独占手段。`JointController` 原本给每个 P 关节各开一个
 * `Rs485Port`，只要两颗编码器挂在同一物理总线上，两个采集线程就会互相偷字节
 * —— 表现为 CRC 错、地址回显不匹配、超时，但没有一处能看出真因。
 *
 * 本类把「一条物理串口」收敛成「一个 fd + 一把锁」，让 N 个
 * `taihu::MptEncoder` 借用同一个 `Rs485Port`，并把
 * `sendReadRequest() + receiveSample()` 这对必须原子的调用交给 `acquire()`
 * 保护。中途被插进别的线程的 `drain()` 会直接丢帧，所以锁必须覆盖整对。
 *
 * 用法（由主程序持有，位置固定，必须在任何 `selfCheck()` 之前注入）：
 * @code
 * legs_single::SharedRs485Port shared;
 * std::string err;
 * shared.open("/dev/ttyUSB0", 2500000, &err);
 * leg_a.setSharedRs485Port(&shared);
 * leg_b.setSharedRs485Port(&shared);
 * // ... 全部 selfCheck / step ...
 * leg_a.shutdown();
 * leg_b.shutdown();
 * shared.close();
 * @endcode
 *
 * 生命周期：本对象必须比所有借用它的 `JointController` 活得久。
 * `JointController::shutdown()` 在共享模式下不会关闭串口。
 */
class SharedRs485Port {
public:
    SharedRs485Port() = default;
    ~SharedRs485Port() { close(); }

    SharedRs485Port(const SharedRs485Port&) = delete;
    SharedRs485Port& operator=(const SharedRs485Port&) = delete;

    /**
     * @brief 打开串口；已按同一设备 + 同一波特率打开过则直接返回 true（幂等）。
     * @return 失败返回 false 并写 err
     */
    bool open(const std::string& device, int baudrate, std::string* err = nullptr);

    /// 关闭串口。调用前必须已停掉所有借用方（`LegController::shutdown()`）。
    void close();

    bool isOpen() const;
    const std::string& device() const { return device_; }
    int baudrate() const { return baudrate_; }

    /**
     * @brief 取一次总线独占权。
     *
     * 返回的锁必须覆盖「请求 + 应答」整对调用，否则会被别的线程的 `drain()`
     * 打断。调用方必须检查 `owns_lock()`：超时说明总线被长时间占用，
     * 按读失败计（计入 `consecutive_failures`），不要当成数据错误。
     *
     * @param timeout_ms 等锁上限，缺省取「编码器接收超时」量级，保证宁可丢
     *                   一帧也不把采集循环卡死
     */
    std::unique_lock<std::timed_mutex> acquire(int timeout_ms = 20);

    /// 给 `taihu::MptEncoder` 构造用的串口引用。只在持有锁时访问。
    taihu::Rs485Port& port() { return port_; }

private:
    taihu::Rs485Port port_;
    mutable std::timed_mutex mutex_;
    std::string device_;
    int baudrate_ = 0;
};

} // namespace legs_single

#endif // LEGS_SINGLE_SHARED_RS485_PORT_H