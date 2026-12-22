// =============================================================================
//  can_transport.h  ——  CAN 传输层抽象接口
//
//  抽出来只为一件事：**让上层可以被离线测试**。
//  真实运行塞 SocketCan，自测时塞一个「模拟固件」，两边走完全相同的上层代码。
// =============================================================================
#pragma once

#include <cstdint>
#include <string>

namespace hands2can {

/// 一帧原始 CAN 数据。故意不直接用 linux/can.h 的 can_frame，
/// 这样本头文件可以被不含 Linux 头文件的单元测试包含。
struct RawFrame {
  uint32_t id  = 0;
  uint8_t  dlc = 0;
  uint8_t  data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
};

class CanTransport {
 public:
  virtual ~CanTransport() = default;

  virtual bool open(const std::string& channel, int bitrate, std::string* error) = 0;
  virtual void close()                                                           = 0;
  virtual bool isOpen() const                                                    = 0;

  /// 发一帧。失败返回 false 并填 error。
  virtual bool send(const RawFrame& frame, std::string* error) = 0;

  /// 收一帧。timeout_ms <= 0 表示「立刻返回」（非阻塞）。
  /// 超时/无数据返回 false，此时 error 不被清空也不保证被填写 —— 调用方不该依赖它。
  virtual bool receive(RawFrame* out, int timeout_ms) = 0;

  /// 丢弃接收缓冲里所有待处理帧。
  virtual void drain() = 0;

  virtual const std::string& channel() const = 0;
};

}  // namespace hands2can