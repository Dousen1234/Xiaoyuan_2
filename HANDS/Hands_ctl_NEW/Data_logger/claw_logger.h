// =============================================================================
//  claw_logger.h  ——  手爪运行数据 CSV 记录器
//
//  设计对齐仓库里的 include/taihu/motor_logger.h：
//    - 构造即打开（覆盖模式），每次运行覆盖旧日志
//    - 时间戳由调用方传入（秒）
//    - 禁拷贝
//  差异：手爪有 6 种反馈帧，它们的列完全不同，所以按 Kind 分表写，
//  每类帧一列组，缺的列留空。
//
//  ★ 默认把所有运行数据写进 Hands_ctl_NEW/Data_logger/ 下的固定目录，
//    与根仓 Data_logger/ 的约定一致：固定文件名、每次覆盖、不按日期分目录。
// =============================================================================
#pragma once

#include <cstdio>
#include <fstream>
#include <string>

#include "../hands2can/claw_protocol.h"

namespace hands {

/// 一路电机在一行里的完整状态（把不同帧的字段合成一行便于画图）。
struct ClawLogRow {
  double  t_s        = 0.0;
  double  angles[3]  = {0.0, 0.0, 0.0};   ///< 位置帧（°）
  int     halls[3]   = {-1, -1, -1};      ///< 诊断帧霍尔码，-1 = 本行没收到
  int     duties[3]  = {-1, -1, -1};      ///< 诊断帧占空比 ‰，-1 = 本行没收到
  int     state      = -1;                ///< 状态帧 State，-1 = 本行没收到
  int     fault_mask = -1;                ///< 状态帧故障位，-1 = 本行没收到
  double  sync_deg   = 0.0;               ///< 状态帧同步误差
  int     result     = -1;                ///< 状态帧 Result
  int     reached    = -1;                ///< 1/0，-1 = 本行没收到
};

class ClawLogger {
 public:
  /// 打开日志文件（覆盖模式）。父目录不存在时会尝试创建。
  explicit ClawLogger(const std::string& filename, uint16_t base_id = 11);

  ~ClawLogger();

  ClawLogger(const ClawLogger&)            = delete;
  ClawLogger& operator=(const ClawLogger&) = delete;

  bool isOpen() const { return file_.is_open(); }
  const std::string& filename() const { return filename_; }

  /// 写 CSV 表头。
  void writeHeader();

  /// 把收到的反馈合并进当前行。参数帧不参与画图，直接忽略。
  void log(double timestamp_s, const hands2can::Feedback& feedback);

  /// 把当前累积行落盘并清空。控制器在每次运动结束时调用。
  void flushRow(double timestamp_s);

  void close();

 private:
  std::ofstream file_;
  std::string   filename_;
  uint16_t      base_id_ = 11;
  ClawLogRow    row_{};
  bool          row_dirty_ = false;
  bool          header_written_ = false;

  bool ensureParentDir();
};

}  // namespace hands