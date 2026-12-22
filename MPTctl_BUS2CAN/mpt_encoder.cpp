#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

/**
 * @file mpt_encoder.cpp
 * @brief 金钢 MPT 磁编码器 RS485 驱动实现（手册 v0.6）。
 *
 * 串口配置使用内核结构 termios2（<asm/termbits.h>）而非 glibc <termios.h>：
 * 唯有前者支持 BOTHER 任意波特率（2.5M / 5M）。两者互斥，本文件不得再含 glibc termios.h。
 */

#include "MPTctl_BUS2CAN/mpt_encoder.h"

#include <fcntl.h>
#include <sys/select.h>
#include <sys/ioctl.h>
#include <asm/termbits.h>   // struct termios / termios2 / BOTHER / B115200 / CS8 ...
#include <unistd.h>

#include <array>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>

// glibc <termios.h> 才有的清空常量（内核侧等价取值）
constexpr int kTciflush = 0;   // TCIFUSH: 清输入队列
constexpr int kTcioflush = 2;  // TCIOFLUSH: 清收发队列

namespace taihu {

// =====================================================================
// CRC-8 查表（多项式 x8+x7+x4+x2+x+1，来自手册附录）
// =====================================================================
static const std::array<uint8_t, 256> kCrc8Table = {
    0x00, 0x97, 0xB9, 0x2E, 0xE5, 0x72, 0x5C, 0xCB, 0x5D, 0xCA, 0xE4, 0x73, 0xB8, 0x2F, 0x01, 0x96,
    0xBA, 0x2D, 0x03, 0x94, 0x5F, 0xC8, 0xE6, 0x71, 0xE7, 0x70, 0x5E, 0xC9, 0x02, 0x95, 0xBB, 0x2C,
    0xE3, 0x74, 0x5A, 0xCD, 0x06, 0x91, 0xBF, 0x28, 0xBE, 0x29, 0x07, 0x90, 0x5B, 0xCC, 0xE2, 0x75,
    0x59, 0xCE, 0xE0, 0x77, 0xBC, 0x2B, 0x05, 0x92, 0x04, 0x93, 0xBD, 0x2A, 0xE1, 0x76, 0x58, 0xCF,
    0x51, 0xC6, 0xE8, 0x7F, 0xB4, 0x23, 0x0D, 0x9A, 0x0C, 0x9B, 0xB5, 0x22, 0xE9, 0x7E, 0x50, 0xC7,
    0xEB, 0x7C, 0x52, 0xC5, 0x0E, 0x99, 0xB7, 0x20, 0xB6, 0x21, 0x0F, 0x98, 0x53, 0xC4, 0xEA, 0x7D,
    0xB2, 0x25, 0x0B, 0x9C, 0x57, 0xC0, 0xEE, 0x79, 0xEF, 0x78, 0x56, 0xC1, 0x0A, 0x9D, 0xB3, 0x24,
    0x08, 0x9F, 0xB1, 0x26, 0xED, 0x7A, 0x54, 0xC3, 0x55, 0xC2, 0xEC, 0x7B, 0xB0, 0x27, 0x09, 0x9E,
    0xA2, 0x35, 0x1B, 0x8C, 0x47, 0xD0, 0xFE, 0x69, 0xFF, 0x68, 0x46, 0xD1, 0x1A, 0x8D, 0xA3, 0x34,
    0x18, 0x8F, 0xA1, 0x36, 0xFD, 0x6A, 0x44, 0xD3, 0x45, 0xD2, 0xFC, 0x6B, 0xA0, 0x37, 0x19, 0x8E,
    0x41, 0xD6, 0xF8, 0x6F, 0xA4, 0x33, 0x1D, 0x8A, 0x1C, 0x8B, 0xA5, 0x32, 0xF9, 0x6E, 0x40, 0xD7,
    0xFB, 0x6C, 0x42, 0xD5, 0x1E, 0x89, 0xA7, 0x30, 0xA6, 0x31, 0x1F, 0x88, 0x43, 0xD4, 0xFA, 0x6D,
    0xF3, 0x64, 0x4A, 0xDD, 0x16, 0x81, 0xAF, 0x38, 0xAE, 0x39, 0x17, 0x80, 0x4B, 0xDC, 0xF2, 0x65,
    0x49, 0xDE, 0xF0, 0x67, 0xAC, 0x3B, 0x15, 0x82, 0x14, 0x83, 0xAD, 0x3A, 0xF1, 0x66, 0x48, 0xDF,
    0x10, 0x87, 0xA9, 0x3E, 0xF5, 0x62, 0x4C, 0xDB, 0x4D, 0xDA, 0xF4, 0x63, 0xA8, 0x3F, 0x11, 0x86,
    0xAA, 0x3D, 0x13, 0x84, 0x4F, 0xD8, 0xF6, 0x61, 0xF7, 0x60, 0x4E, 0xD9, 0x12, 0x85, 0xAB, 0x3C,
};

uint8_t MptEncoder::crc8(const uint8_t* buf, int len) {
    uint8_t temp = *buf++;
    while (--len) {
        temp = *buf++ ^ kCrc8Table[temp];
    }
    return kCrc8Table[temp];
}

// =====================================================================
// Rs485Port：串口封装
// =====================================================================
Rs485Port::~Rs485Port() { close(); }

// 把波特率写入 termios2：标准值用 B 常量，其它走 BOTHER 自定义。成功返回 true。
static bool baudToSpeed(int baud, termios2& t2) {
    speed_t sp;
    switch (baud) {
        case 115200:  sp = B115200; break;
        case 57600:   sp = B57600;  break;
        case 38400:   sp = B38400;  break;
        case 19200:   sp = B19200;  break;
        case 9600:    sp = B9600;   break;
        default: {  // 2.5M / 5M 等：BOTHER 任意波特率
            t2.c_cflag &= ~CBAUD;
            t2.c_cflag |= BOTHER;
            t2.c_ispeed = baud;
            t2.c_ospeed = baud;
            return true;
        }
    }
    t2.c_cflag &= ~CBAUD;
    t2.c_cflag |= (sp & CBAUD);
    t2.c_ispeed = 0;
    t2.c_ospeed = 0;
    return true;
}

// 串口配置全走 termios2 + ioctl(TCSETS2)，支持 BOTHER 任意波特率（2.5M/5M）。
bool Rs485Port::open(const std::string& device, int baudrate, std::string* err) {
    if (baudrate <= 0) { if (err) *err = "波特率必须为正数"; return false; }
    close();
    fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
        if (err) *err = std::strerror(errno);
        return false;
    }

    // 非阻塞打开后切回阻塞模式（配 select 超时）
    int flags = ::fcntl(fd_, F_GETFL);
    if (flags >= 0) ::fcntl(fd_, F_SETFL, flags & ~O_NONBLOCK);

    termios2 t2{};
    if (::ioctl(fd_, TCGETS2, &t2) != 0) {
        if (err) *err = std::strerror(errno);
        close();
        return false;
    }
    // raw 8N1
    t2.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON | IXOFF | IXANY | INPCK);
    t2.c_oflag &= ~OPOST;
    t2.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
    t2.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS);
    t2.c_cflag |= (CS8 | CLOCAL | CREAD);
    t2.c_cc[VMIN]  = 0;               // read 立即返回（配 select 超时）
    t2.c_cc[VTIME] = 0;

    if (baudToSpeed(baudrate, t2)) {  // 标准或 BOTHER 均已写入 t2
        if (::ioctl(fd_, TCSETS2, &t2) != 0) {
            if (err) *err = std::strerror(errno);
            close();
            return false;
        }
    } else {
        if (err) *err = "不支持的标准波特率";
        close();
        return false;
    }
    ::ioctl(fd_, TCFLSH, kTcioflush);
    return true;
}

void Rs485Port::close() {
    if (fd_ >= 0) {
        ::ioctl(fd_, TCFLSH, kTcioflush);
        ::close(fd_);
        fd_ = -1;
    }
}

bool Rs485Port::writeByte(uint8_t b) {
    if (fd_ < 0) return false;
    ssize_t n;
    do { n = ::write(fd_, &b, 1); } while (n < 0 && errno == EINTR);
    return n == 1;
}

int Rs485Port::readBytes(uint8_t* buf, int n, int timeout_ms) {
    if (fd_ < 0 || n <= 0) return 0;
    int total = 0;
    auto deadline = std::chrono::steady_clock::now() +
                    std::chrono::milliseconds(timeout_ms);
    while (total < n) {
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(fd_, &rfds);
        auto left = std::chrono::duration_cast<std::chrono::microseconds>(
                        deadline - std::chrono::steady_clock::now()).count();
        if (left <= 0) break;
        timeval tv{};
        // 不能按毫秒截断：1ms 这类短超时会被截成 0，select 立即返回导致误判超时。
        tv.tv_sec  = static_cast<long>(left) / 1000000;
        tv.tv_usec = static_cast<long>(left) % 1000000;
        int r = ::select(fd_ + 1, &rfds, nullptr, nullptr, &tv);
        if (r < 0 && errno == EINTR) continue;
        if (r <= 0) break;  // 超时或错误
        int got = ::read(fd_, buf + total, n - total);
        if (got < 0 && errno == EINTR) continue;
        if (got <= 0) break;
        total += got;
    }
    return total;
}

void Rs485Port::drain() {
    if (fd_ < 0) return;
    ::ioctl(fd_, TCFLSH, kTciflush);

}

// =====================================================================
// MptEncoder
// =====================================================================
MptEncoder::MptEncoder(Rs485Port& port, Protocol proto, uint8_t addr, Output output)
    : port_(port), proto_(proto), addr_(addr & 0x1F), output_(output) {}

int MptEncoder::transact(uint8_t request, uint8_t* reply, int reply_len, int timeout_ms) {
    port_.drain();
    if (!port_.writeByte(request)) return 0;
    if (!reply || reply_len <= 0) return 0;

    // 部分 USB-RS485 适配器会把主机发送的请求字节本地回显。
    // 先读取协议应答长度，再短暂读取可能存在的最后一个回显字节，
    // 这样设置零位/地址的写入序列也能兼容本地回显，不改变无回显设备行为。
    uint8_t raw[16]{};
    if (reply_len > static_cast<int>(sizeof(raw)) - 1) return 0;
    const int n = port_.readBytes(raw, reply_len, timeout_ms);
    if (n != reply_len) return n;
    const int extra = port_.readBytes(raw + reply_len, 1, 1);
    if (extra == 1 && raw[0] == request) {
        std::memcpy(reply, raw + 1, reply_len);
        return reply_len;
    }
    std::memcpy(reply, raw, reply_len);
    return reply_len;
}

// BUS: b7 使整个请求字节中1的个数为奇数；CRC x^8+1 为逐字节异或。
uint8_t MptEncoder::busRequest(uint8_t op, uint8_t addr) {
    uint8_t b = ((op & 3) << 5) | (addr & 31);
    unsigned ones = 0;
    for (unsigned v = b; v; v >>= 1) ones += v & 1;
    if (ones % 2 == 0) b |= 0x80;
    return b;
}
static uint8_t busCrc(const uint8_t* p, int n) {
    uint8_t v = 0;
    for (int i = 0; i < n; ++i) v ^= p[i];
    return v;
}
int MptEncoder::replyLength() const {
    return (proto_ == Protocol::BUS ? 6 : 5) + (output_ == Output::Single24 ? 0 : 2);
}
uint8_t MptEncoder::readRequest() const {
    return proto_ == Protocol::BUS ? busRequest(0, addr_) : 0x64;
}
bool MptEncoder::decodeFrame(const uint8_t* r, int n, Sample& out) const {
    if (!r || proto_ == Protocol::Unknown || n != replyLength()) return false;
    Sample s{};
    s.has_turns = output_ != Output::Single24;
    if (proto_ == Protocol::BUS) {
        if (r[0] != readRequest() || busCrc(r, n-1) != r[n-1]) return false;
        s.status = r[1];
        s.raw = uint32_t(r[2]) | (uint32_t(r[3]) << 8) | (uint32_t(r[4]) << 16);
        if (s.has_turns) s.turns = uint32_t(r[5]) | (uint32_t(r[6]) << 8);
    } else {
        if (crc8(r, n-1) != r[n-1]) return false;
        int i = s.has_turns ? 2 : 0;
        if (s.has_turns) s.turns = (uint32_t(r[0]) << 8) | r[1];
        s.raw = (uint32_t(r[i]) << 16) | (uint32_t(r[i+1]) << 8) | r[i+2];
        s.status = r[n-2];
    }
    s.error = (s.status & 0x80) != 0;
    s.warning = (s.status & 0x40) != 0;
    s.angle_deg = rawToDeg(s.raw);
    s.stamp = std::chrono::steady_clock::now();
    out = s;
    return true;
}
bool MptEncoder::sendReadRequest() {
    if (pending_) { last_error_ = "上一次读取请求尚未接收"; return false; }
    if (!port_.isOpen() || proto_ == Protocol::Unknown) {
        last_error_ = "串口未打开或协议未知"; return false;
    }
    port_.drain();
    request_stamp_ = std::chrono::steady_clock::now();
    if (!port_.writeByte(readRequest())) { last_error_ = "发送读取请求失败"; return false; }
    pending_ = true;
    last_error_.clear();
    return true;
}
bool MptEncoder::receiveSample(Sample& s, int timeout_ms) {
    if (!pending_) { last_error_ = "没有待接收的读取请求"; return false; }
    pending_ = false;
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - request_stamp_).count();
    if (timeout_ms <= elapsed) { last_error_ = "读取超时"; return false; }
    uint8_t r[16]{};
    const int need = replyLength();
    if (need <= 0 || need >= static_cast<int>(sizeof(r))) {
        last_error_ = "应答长度非法"; return false;
    }
    const int n = port_.readBytes(r, need, timeout_ms - int(elapsed));
    if (n < need) { last_error_ = "超时或帧长度不足"; return false; }
    // USB-RS485/CDC 适配器可能把主机发送的请求字节本地回显一次，
    // 此时线上数据是 [TX echo][完整回复]，比协议帧多 1 字节。
    // 无回显设备占多数，故先按无回显解码；失败再探测 1 字节并按有回显重解，
    // 避免每帧都白等一个探测超时。
    bool ok = decodeFrame(r, need, s);
    if (!ok) {
        const int extra = port_.readBytes(r + need, 1, 1);
        if (extra == 1 && r[0] == readRequest()) ok = decodeFrame(r + 1, need, s);
    }
    if (!ok) { last_error_ = "CRC或请求回显错误"; return false; }
    last_error_.clear();
    return true;
}
bool MptEncoder::readPosition(Sample& s) {
    return sendReadRequest() && receiveSample(s);
}
bool MptEncoder::readPositionStatus(Sample& s) { return readPosition(s); }
MptEncoder::Protocol MptEncoder::probe(Rs485Port& port, uint8_t* addr, Output out, int tries) {
    for (int t = 0; t < tries; ++t) {
        for (int a = 31; a >= 0; --a) {
            MptEncoder e(port, Protocol::BUS, a, out);
            Sample s;
            if (e.readPosition(s)) { if (addr) *addr = a; return Protocol::BUS; }
        }
        MptEncoder e(port, Protocol::RS485, 0, out);
        Sample s;
        if (e.readPosition(s)) { if (addr) *addr = 0; return Protocol::RS485; }
    }
    return Protocol::Unknown;
}
// 保留旧接口供旧工具使用；新单关节监测程序不调用任何设置操作。
bool MptEncoder::setZero() {
    if (pending_ || proto_ == Protocol::Unknown) return false;
    uint8_t r[8]{};
    for (int i = 0; i < 10; ++i) {
        if (proto_ == Protocol::RS485) {
            int len = output_ == Output::Single24 ? 4 : 6;
            if (transact(0x31, r, len) != len || crc8(r,len-1) != r[len-1]) return false;
            if (transact(0x30, r, 2) != 2 || crc8(r,1) != r[1] || r[0] != i+1) return false;
        } else {
            Sample s;
            if (!readPosition(s)) return false;
            auto q = busRequest(1,addr_);
            if (transact(q,r,4) != 4 || r[0] != q || busCrc(r,3) != r[3] ||
                (r[1]&0x80) || r[2] != i+1) return false;
        }
    }
    ::usleep(60000);
    return true;
}
bool MptEncoder::setBusAddress(uint8_t new_addr) {
    if (pending_ || proto_ != Protocol::BUS || new_addr > 31) return false;
    const uint8_t seq[] = {0,2,4,6,8,10,12,14,16,new_addr};
    for (int i = 0; i < 10; ++i) {
        uint8_t r[4]{};
        auto q = busRequest(2,seq[i]);
        int n = transact(q,r,4);
        if (i < 3) { if (n != 0) return false; }
        else if (n != 4 || r[0] != q || busCrc(r,3) != r[3] ||
                 (r[1]&0x80) || r[2] != i+1) return false;
    }
    ::usleep(60000);
    addr_ = new_addr;
    return true;
}
} // namespace taihu
