// =============================================================================
//  socket_can.cpp  ——  Linux SocketCAN 实现
// =============================================================================
#include "socket_can.h"

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstring>

#include "../hands2can/claw_codec.h"   // 借用 sfmt

namespace hands2can {

SocketCan::~SocketCan() { close(); }

bool SocketCan::open(const std::string& channel, int /*bitrate*/, std::string* error) {
  close();

  if (channel.size() >= IFNAMSIZ) {
    if (error) *error = "网卡名过长：" + channel;
    return false;
  }

  fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (fd_ < 0) {
    if (error) *error = sfmt("创建 CAN socket 失败：%s", std::strerror(errno));
    return false;
  }

  ifreq ifr{};
  std::snprintf(ifr.ifr_name, IFNAMSIZ, "%s", channel.c_str());
  if (::ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) {
    const int saved = errno;
    close();
    if (error)
      *error = sfmt(
          "找不到 CAN 通道 %s：%s\n"
          "提示：先执行  sudo ip link set %s type can bitrate 1000000\n"
          "          sudo ip link set %s up",
          channel.c_str(), std::strerror(saved), channel.c_str(), channel.c_str());
    return false;
  }

  sockaddr_can addr{};
  addr.can_family  = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    const int saved = errno;
    close();
    if (error) *error = sfmt("绑定 CAN 通道 %s 失败：%s", channel.c_str(), std::strerror(saved));
    return false;
  }

  // 关掉回环：本程序不需要读回自己发的帧
  int loopback = 0;
  ::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_LOOPBACK, &loopback, sizeof(loopback));

  // 初始给一个 20ms 的兜底超时；receive() 会在每次调用时按需改写
  timeval tv{};
  tv.tv_sec  = 0;
  tv.tv_usec = 20000;
  ::setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

  iface_ = channel;
  return true;
}

void SocketCan::close() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  iface_.clear();
}

bool SocketCan::send(const RawFrame& frame, std::string* error) {
  if (fd_ < 0) {
    if (error) *error = "CAN 通道未打开";
    return false;
  }

  can_frame cf{};
  cf.can_id  = frame.id & CAN_SFF_MASK;
  cf.can_dlc = frame.dlc;
  std::memcpy(cf.data, frame.data, sizeof(cf.data));

  // 用 write 而不是 send：避免对端不存在时 SIGPIPE 把进程打死
  const ssize_t written = ::write(fd_, &cf, sizeof(cf));
  if (written != static_cast<ssize_t>(sizeof(cf))) {
    if (error) *error = sfmt("发送 CAN 帧失败：%s", std::strerror(errno));
    return false;
  }
  return true;
}

bool SocketCan::receive(RawFrame* out, int timeout_ms) {
  if (fd_ < 0 || out == nullptr) return false;

  // ⚠ 坑（2026-11-16 实测确认）：
  //   Linux 上 SO_RCVTIMEO 设成 {0,0} 并不是"立刻返回"，而是"永不超时 = 永久阻塞"。
  //   早先这里用 tv{0,0} 实现 timeout_ms<=0，导致 poll(0) 在缓冲区空时把整个
  //   程序卡死在 read() 上（实机现象：打印"目标坐标"之后就再也不动了，
  //   连相对位移命令都没发出去）。
  //   正确做法：timeout_ms<=0 时改用 recv(MSG_DONTWAIT)，内核保证立刻返回 EAGAIN。
  can_frame cf{};
  ssize_t   n = 0;
  if (timeout_ms <= 0) {
    n = ::recv(fd_, &cf, sizeof(cf), MSG_DONTWAIT);
  } else {
    timeval tv{};
    tv.tv_sec  = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;
    ::setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    n = ::read(fd_, &cf, sizeof(cf));
  }

  if (n == static_cast<ssize_t>(sizeof(cf))) {
    out->id  = cf.can_id;
    out->dlc = cf.can_dlc;
    std::memcpy(out->data, cf.data, sizeof(out->data));
    return true;
  }
  return false;   // 超时 / EAGAIN / EINTR 都算「这轮没收到」
}

void SocketCan::drain() {
  RawFrame scratch;
  // 有界清空：即使内核一直往里塞帧，也最多清 256 帧就返回，
  // 避免被总线上的高频流量拖住。
  for (int guard = 0; guard < 256; ++guard) {
    if (!receive(&scratch, 0)) break;
  }
}

}  // namespace hands2can