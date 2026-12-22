// =============================================================================
//  claw_logger.cpp  ——  手爪运行数据 CSV 记录器
// =============================================================================
#include "claw_logger.h"

#include <cerrno>
#include <cstring>
#include <sys/stat.h>
#include <sys/types.h>

namespace hands {
namespace {

/// 逐级创建目录（等价 mkdir -p）。
bool makeDirs(const std::string& path) {
  if (path.empty()) return true;
  std::string cur;
  for (size_t i = 0; i < path.size(); ++i) {
    cur.push_back(path[i]);
    const bool last = (i + 1 == path.size());
    if (path[i] == '/' || last) {
      if (cur == "/" || cur.empty()) continue;
      std::string dir = cur;
      if (dir.back() == '/') dir.pop_back();
      if (dir.empty()) continue;
      if (::mkdir(dir.c_str(), 0755) != 0 && errno != EEXIST) return false;
    }
  }
  return true;
}

}  // namespace

ClawLogger::ClawLogger(const std::string& filename, uint16_t base_id)
    : filename_(filename), base_id_(base_id) {
  ensureParentDir();
  file_.open(filename_, std::ios::out | std::ios::trunc);
  if (file_.is_open()) writeHeader();
}

ClawLogger::~ClawLogger() { close(); }

bool ClawLogger::ensureParentDir() {
  const size_t slash = filename_.find_last_of('/');
  if (slash == std::string::npos) return true;
  return makeDirs(filename_.substr(0, slash));
}

void ClawLogger::writeHeader() {
  if (!file_.is_open() || header_written_) return;
  file_ << "t_s,"
           "m1_deg,m2_deg,m3_deg,"
           "m1_hall,m2_hall,m3_hall,"
           "m1_duty,m2_duty,m3_duty,"
           "state,fault_mask,sync_deg,result,reached,base_id\n";
  file_.flush();
  header_written_ = true;
}

void ClawLogger::log(double timestamp_s, const hands2can::Feedback& feedback) {
  if (!file_.is_open()) return;

  switch (feedback.kind) {
    case hands2can::Feedback::Kind::Position:
      for (int i = 0; i < 3; ++i) row_.angles[i] = feedback.position.angles_deg[i];
      row_dirty_ = true;
      break;
    case hands2can::Feedback::Kind::Diagnostic:
      for (int i = 0; i < 3; ++i) {
        row_.halls[i]  = feedback.diagnostic.hall_codes[i];
        row_.duties[i] = feedback.diagnostic.duty_permille[i];
      }
      row_dirty_ = true;
      break;
    case hands2can::Feedback::Kind::Status:
    case hands2can::Feedback::Kind::Fault:
      row_.state      = static_cast<int>(feedback.status.state);
      row_.fault_mask = static_cast<int>(feedback.status.fault_mask);
      row_.sync_deg   = feedback.status.sync_error_deg;
      row_.result     = static_cast<int>(feedback.status.result);
      row_.reached    = feedback.status.target_reached ? 1 : 0;
      row_dirty_      = true;
      break;
    case hands2can::Feedback::Kind::Parameter:
    case hands2can::Feedback::Kind::Unknown:
    default:
      return;   // 参数帧不进曲线
  }

  // 三种帧几乎同步到达（位置 20ms、诊断 20ms、状态 100ms），
  // 攒齐后由 flushRow 落一行，避免一个时间点写出三行半空的记录。
  if (row_dirty_) flushRow(timestamp_s);
}

void ClawLogger::flushRow(double timestamp_s) {
  if (!file_.is_open() || !row_dirty_) return;
  row_.t_s = timestamp_s;
  file_ << row_.t_s << ',' << row_.angles[0] << ',' << row_.angles[1] << ',' << row_.angles[2] << ','
        << row_.halls[0] << ',' << row_.halls[1] << ',' << row_.halls[2] << ',' << row_.duties[0]
        << ',' << row_.duties[1] << ',' << row_.duties[2] << ',' << row_.state << ','
        << row_.fault_mask << ',' << row_.sync_deg << ',' << row_.result << ',' << row_.reached
        << ',' << base_id_ << '\n';
  file_.flush();
  row_       = ClawLogRow{};
  row_dirty_ = false;
}

void ClawLogger::close() {
  if (file_.is_open()) {
    file_.flush();
    file_.close();
  }
}

}  // namespace hands
