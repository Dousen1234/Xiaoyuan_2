// =============================================================================
//  socket_can.h  ——  Linux SocketCAN 实现（经典 CAN、11 位标准帧）
//
//  只用经典 CAN（FD 关闭），因为固件是 F103 + bxCAN，不支持 CAN-FD。
//  如果换用创芯 CANFD 盒子，另写一个 CanTransport 子类即可，上层不用动。
// =============================================================================
#pragma once

#include <string>

#include "can_transport.h"

namespace hands2can {

class SocketCan : public CanTransport {
 public:
  SocketCan() = default;
  ~SocketCan() override;

  SocketCan(const SocketCan&)            = delete;
  SocketCan& operator=(const SocketCan&) = delete;

  bool open(const std::string& channel, int bitrate, std::string* error) override;
  void close() override;
  bool isOpen() const override { return fd_ >= 0; }

  bool send(const RawFrame& frame, std::string* error) override;
  bool receive(RawFrame* out, int timeout_ms) override;
  void drain() override;

  const std::string& channel() const override { return iface_; }

 private:
  int         fd_    = -1;
  std::string iface_;
};

}  // namespace hands2can