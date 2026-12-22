// =============================================================================
//  leg_claw_cycle.cpp  ——  腿臂 + 手爪 联合调试（第一阶段）
// -----------------------------------------------------------------------------
//  硬件：同一条 CAN 总线上挂 1 个电机（默认 ID=1 / Y1 / 3040 / 直驱 mopp=1.0）
//        + 1 个手爪（1 个 group，默认 base id = 11）
//
//  动作周期（按用户需求实现）：
//    ① 开机自检
//       · 电机：CAN 通 → 置 MIT(0x71=0) 并读回校验 → 读母线电压 / 欠压阈值
//               → 读 0x0A 错误位 → 清错误 + 复查 → 读位置
//               → setTargetCurrent(0) 解抱闸 → 复核 MIT 模式
//               → 用五次多项式缓慢回 0 位（默认 3s）
//       · 手爪：通讯检查 → 清故障 → 读参数 → 确认 → SEEK_OPEN → SET_ZERO → 确认
//       · 完成后电机与手爪都停在待命态，必须键盘确认才进入正式运动
//    ② 正式运动
//       · 键盘确认 → 电机 0°→目标角（默认 90°，5s，五次多项式），手爪保持张开
//       · 到位后电机保持不动，键盘 c → 手爪 GRIP 闭合
//       · 闭合完成 → 电机 目标角→0°（5s，五次多项式），手爪保持闭合
//       · 到位后电机保持不动，键盘 o → 手爪 SEEK_OPEN 张开
//       · 完全张开 → 一个完整周期结束，回到主菜单
//
//  安全约定：
//   1. 不加 --confirm 或加 --dry-run 时，程序只打印计划，绝不开 CAN、绝不发帧。
//   2. 每一次危险动作前都有就地回车确认。
//   3. 电机侧全量程校验后才发帧（kp/kd/位置/速度/力矩），绝不静默截断。
//   4. 任一路安全门限触发 → 立即发 0x02 停电机 + 手爪 STOP，报错退出本次周期。
//   5. Ctrl+C / SIGTERM / stdin EOF → 同样走停机路径。
//   6. 电机 5s 轨迹期间持续给手爪喂心跳（固件 500ms 命令看门狗）。
//      手爪阻塞动作期间由后台线程以 200Hz 保持电机。
// =============================================================================

#include <sys/stat.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "taihu/can_interface.h"
#include "taihu/socket_can.h"

#include "Motorctl_CAN/mit_protocol.h"
#include "Motorctl_CAN/motor_controller.h"

#include "Data_logger/claw_logger.h"
#include "hands2can/claw_codec.h"
#include "hands2can/claw_protocol.h"
#include "hands_motorctl_module/claw_config.h"
#include "hands_motorctl_module/claw_controller.h"
#include "hands_motorctl_module/position_ctrl_logic.h"
#include "tools/cli_common.h"
#include "tools/time_util.h"

namespace cli   = hands::cli;
namespace pc    = posctrl;
namespace proto = hands2can;

namespace {

// =============================================================================
//  基础常量
// =============================================================================
constexpr double kPi        = 3.14159265358979323846;
constexpr double kDegToRad  = kPi / 180.0;
constexpr double kRadToDeg  = 180.0 / kPi;

constexpr double kControlPeriodS = 0.005;   ///< 电机 MIT 帧周期（200 Hz）

// 固件 MIT 8 字节帧的量化范围（MitProtocol 静默 clamp，所以这里自己先校验）
constexpr double kMitPosLimitRad     = 12.5;
constexpr double kMitSpeedLimitRadS  = 18.0;
constexpr double kMitKpMax           = 1000.0;
constexpr double kMitKdMax           = 30.0;

/// 电机命令码（与 Motorctl_CAN/motor_controller.cpp 内部一致，这里只用到的几个）
constexpr uint8_t kCmdStop        = 0x02;
constexpr uint8_t kCmdEightByte   = 0x71;
constexpr uint8_t kCmdGetPosition = 0x08;
constexpr uint8_t kCmdGetError    = 0x0A;

// =============================================================================
//  五次多项式
//    s(t) = 6t^5 - 15t^4 + 10t^3      s(0)=0 s(1)=1 s'(0)=s'(1)=0 s''(0)=s''(1)=0
//    峰值速度 = 1.875·Δ/T，峰值加速度 = 5.77·Δ/T²
// =============================================================================
double quintic(double u) {
  u = std::clamp(u, 0.0, 1.0);
  return u * u * u * (6.0 * u * u - 15.0 * u + 10.0);
}

/// s'(t/T) 对时间的导数 = 30·t²·(1-t)²/T
double quinticRate(double u, double total_s) {
  if (total_s <= 0.0) return 0.0;
  u = std::clamp(u, 0.0, 1.0);
  const double t2 = u * u;
  const double m  = 1.0 - u;
  return 30.0 * t2 * m * m / total_s;
}

// =============================================================================
//  命令行选项
// =============================================================================
struct Options {
  std::string can_leg    = "can0";
  std::string can_claw   = "can0";
  uint32_t    motor_id   = 1;
  std::string model      = "3040";
  double      mopp       = 1.0;    ///< motor_output_per_joint
  double      sign       = -1.0;   ///< 关节→电机方向修正（现场实测 Y1 = -1）
  double      target_deg = 90.0;
  double      duration_s = 5.0;
  double      selfcheck_s = 3.0;
  uint16_t    base_id    = 11;
  int         group      = 1;
  double      mit_kp     = 300.0;
  double      mit_kd     = 12.0;
  double      max_torque_nm  = 2.64;
  double      max_current_a  = 1.36;
  double      max_speed_rad_s = 9.0;
  double      max_track_err_deg = 10.0;
  double      joint_limit_deg   = 130.0;
  int         cycles     = 0;      ///< 0 = 无限循环直到输入 q
  std::string log_dir    = "logs";
  bool        no_log     = false;
  bool        confirm    = false;
  bool        dry_run    = false;
  bool        zeroed     = false;
  bool        help       = false;
};

void usage(const char* prog) {
  std::printf(
      "用法: %s [选项]\n"
      "\n"
      "腿臂 + 手爪 联合调试（第一阶段：1 个电机 + 1 个手爪挂同一条 CAN 总线）\n"
      "\n"
      "安全: 默认只打印计划，不打开 CAN、不发送任何帧。\n"
      "      必须显式加 --confirm 才会真正接管硬件。\n"
      "\n"
      "总线与设备:\n"
      "  --can-leg <名>        电机所在 CAN，默认 can0\n"
      "  --can-claw <名>       手爪所在 CAN，默认 can0\n"
      "  --motor-id <n>        电机 CAN ID，默认 1（Y1 关节）\n"
      "  --model <型号>        电机型号，默认 3040（另一选项 5060）\n"
      "  --mopp <值>           motor_output_per_joint，默认 1.0（Y1 直驱）\n"
      "  --sign <±1>           关节→电机方向修正，默认 -1（现场实测）\n"
      "  --base-id <n>         手爪基地址，默认 11（11..120）\n"
      "  --group <1..4>        手爪固件编译期 group 的镜像，默认 1\n"
      "\n"
      "轨迹:\n"
      "  --target-deg <度>     去程目标角（关节端），默认 90\n"
      "  --duration-s <秒>     单程时长，默认 5（回程同长）\n"
      "  --selfcheck-s <秒>    自检回 0 位时长，默认 3\n"
      "\n"
      "MIT 力位混合:\n"
      "  --mit-kp <值>         位置刚度，0..1000，默认 300\n"
      "  --mit-kd <值>         阻尼，0..30，默认 12\n"
      "\n"
      "安全门限（任一触发立即停机）:\n"
      "  --max-torque <Nm>     默认 2.64（额定 3.3 的 80%%）\n"
      "  --max-current <A>     默认 1.36（额定 2.0 的 68%%）\n"
      "  --max-speed <rad/s>   默认 9.0（电机侧）\n"
      "  --max-track-err <度>  跟随误差上限，默认 10\n"
      "  --joint-limit <度>    关节位置软限位，默认 130\n"
      "\n"
      "运行控制:\n"
      "  --cycles <n>          跑 n 个完整周期后退出，0 = 不限，默认 0\n"
      "  --log-dir <目录>      CSV 日志目录，默认 logs\n"
      "  --no-log              不写日志\n"
      "  --zeroed              声明手爪已经标过零（默认否，自检里会 SET_ZERO）\n"
      "  --confirm             真正接管硬件（不加则只打印计划）\n"
      "  --dry-run             连 CAN 都不打开，只打印计划\n"
      "  -h, --help            显示本帮助\n",
      prog);
}

double parseDouble(const std::string& text, const char* name) {
  try {
    return cli::parseDouble(text.c_str(), name);
  } catch (const std::exception& e) {
    throw std::invalid_argument(e.what());
  }
}

long parseLong(const std::string& text, const char* name) {
  try {
    return cli::parseLong(text.c_str(), name);
  } catch (const std::exception& e) {
    throw std::invalid_argument(e.what());
  }
}

Options parseArgs(int argc, char** argv) {
  Options opt;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto need = [&](const char* name) -> std::string {
      if (i + 1 >= argc) throw std::invalid_argument(std::string(name) + " 需要一个值");
      return argv[++i];
    };

    if (a == "-h" || a == "--help") { opt.help = true; }
    else if (a == "--can-leg") { opt.can_leg = need("--can-leg"); }
    else if (a == "--can-claw") { opt.can_claw = need("--can-claw"); }
    else if (a == "--motor-id") { opt.motor_id = static_cast<uint32_t>(parseLong(need("--motor-id"), "--motor-id")); }
    else if (a == "--model") { opt.model = need("--model"); }
    else if (a == "--mopp") { opt.mopp = parseDouble(need("--mopp"), "--mopp"); }
    else if (a == "--sign") { opt.sign = parseDouble(need("--sign"), "--sign"); }
    else if (a == "--target-deg") { opt.target_deg = parseDouble(need("--target-deg"), "--target-deg"); }
    else if (a == "--duration-s") { opt.duration_s = parseDouble(need("--duration-s"), "--duration-s"); }
    else if (a == "--selfcheck-s") { opt.selfcheck_s = parseDouble(need("--selfcheck-s"), "--selfcheck-s"); }
    else if (a == "--base-id") { opt.base_id = static_cast<uint16_t>(parseLong(need("--base-id"), "--base-id")); }
    else if (a == "--group") { opt.group = static_cast<int>(parseLong(need("--group"), "--group")); }
    else if (a == "--mit-kp") { opt.mit_kp = parseDouble(need("--mit-kp"), "--mit-kp"); }
    else if (a == "--mit-kd") { opt.mit_kd = parseDouble(need("--mit-kd"), "--mit-kd"); }
    else if (a == "--max-torque") { opt.max_torque_nm = parseDouble(need("--max-torque"), "--max-torque"); }
    else if (a == "--max-current") { opt.max_current_a = parseDouble(need("--max-current"), "--max-current"); }
    else if (a == "--max-speed") { opt.max_speed_rad_s = parseDouble(need("--max-speed"), "--max-speed"); }
    else if (a == "--max-track-err") { opt.max_track_err_deg = parseDouble(need("--max-track-err"), "--max-track-err"); }
    else if (a == "--joint-limit") { opt.joint_limit_deg = parseDouble(need("--joint-limit"), "--joint-limit"); }
    else if (a == "--cycles") { opt.cycles = static_cast<int>(parseLong(need("--cycles"), "--cycles")); }
    else if (a == "--log-dir") { opt.log_dir = need("--log-dir"); }
    else if (a == "--no-log") { opt.no_log = true; }
    else if (a == "--zeroed") { opt.zeroed = true; }
    else if (a == "--confirm") { opt.confirm = true; }
    else if (a == "--dry-run") { opt.dry_run = true; }
    else { throw std::invalid_argument("未知选项：" + a); }
  }
  if (opt.group < 1 || opt.group > 4) throw std::invalid_argument("--group 必须在 1..4");
  if (opt.base_id < hands2can::kBaseIdMin || opt.base_id > hands2can::kBaseIdMax)
    throw std::invalid_argument("--base-id 必须在 11..120");
  if (opt.model != "3040" && opt.model != "5060")
    throw std::invalid_argument("--model 只支持 3040 / 5060");
  if (opt.mopp <= 0.0) throw std::invalid_argument("--mopp 必须 > 0");
  if (opt.sign != 1.0 && opt.sign != -1.0) throw std::invalid_argument("--sign 只能是 +1 或 -1");
  if (opt.duration_s <= 0.0) throw std::invalid_argument("--duration-s 必须 > 0");
  if (opt.selfcheck_s <= 0.0) throw std::invalid_argument("--selfcheck-s 必须 > 0");
  if (opt.mit_kp < 0.0 || opt.mit_kp > kMitKpMax)
    throw std::invalid_argument("--mit-kp 必须在 0..1000（固件量化上限）");
  if (opt.mit_kd < 0.0 || opt.mit_kd > kMitKdMax)
    throw std::invalid_argument("--mit-kd 必须在 0..30（固件量化上限）");
  if (std::fabs(opt.target_deg) > opt.joint_limit_deg)
    throw std::invalid_argument("|--target-deg| 必须 <= --joint-limit");
  return opt;
}

// =============================================================================
//  CSV 日志
// =============================================================================
bool ensureDir(const std::string& path) {
  if (path.empty()) return true;
  std::string cur;
  for (std::size_t i = 0; i < path.size(); ++i) {
    cur += path[i];
    const bool last = (i + 1 == path.size());
    if (path[i] == '/' || last) {
      if (cur == "/" || cur == "./") continue;
      if (::mkdir(cur.c_str(), 0755) != 0 && errno != EEXIST) return false;
    }
  }
  return true;
}

std::string timestampName() {
  std::time_t t = std::time(nullptr);
  std::tm     tm_buf{};
  ::localtime_r(&t, &tm_buf);
  char buf[32] = {0};
  std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm_buf);
  return std::string(buf);
}

class CsvLog {
 public:
  bool open(const std::string& dir, const std::string& stem) {
    if (!ensureDir(dir)) return false;
    filename_ = dir + "/" + stem + "_" + timestampName() + ".csv";
    file_.open(filename_, std::ios::out | std::ios::trunc);
    if (!file_.is_open()) return false;
    file_ << "t_s,phase,target_joint_deg,actual_joint_deg,track_err_deg,"
             "target_joint_vel_deg_s,motor_pos_rad,motor_vel_rad_s,motor_current_a,"
             "motor_torque_nm,motor_err_code,"
             "claw_state,claw_fault,claw_result,"
             "claw_m1_deg,claw_m2_deg,claw_m3_deg,"
             "claw_m1_duty,claw_m2_duty,claw_m3_duty\n";
    file_.flush();
    return true;
  }
  bool isOpen() const { return file_.is_open(); }
  const std::string& filename() const { return filename_; }

  void row(double t_s, const char* phase, double target_deg, double actual_deg, double track_err,
           double target_vel, double motor_pos, double motor_vel, double motor_cur,
           double motor_tau, int motor_err, int claw_state, int claw_fault, int claw_result,
           const double claw_deg[3], const int claw_duty[3]) {
    if (!file_.is_open()) return;
    char buf[512];
    std::snprintf(buf, sizeof(buf),
                  "%.4f,%s,%.3f,%.3f,%.3f,%.3f,%.6f,%.6f,%.4f,%.4f,%d,%d,%d,%d,"
                  "%.2f,%.2f,%.2f,%d,%d,%d\n",
                  t_s, phase, target_deg, actual_deg, track_err, target_vel, motor_pos, motor_vel,
                  motor_cur, motor_tau, motor_err, claw_state, claw_fault, claw_result,
                  claw_deg[0], claw_deg[1], claw_deg[2], claw_duty[0], claw_duty[1], claw_duty[2]);
    file_ << buf;
  }
  void flush() { if (file_.is_open()) file_.flush(); }
  void close() { if (file_.is_open()) { file_.flush(); file_.close(); } }

 private:
  std::ofstream file_;
  std::string   filename_;
};

// =============================================================================
//  电机侧跨线程状态快照
// =============================================================================
//  为什么需要它：MotorHolder 后台线程和主线程会同时访问电机状态，而且是
//  「方向相反」的两种访问——
//    · fb / have_fb / fb_time —— 谁在收帧谁写（后台线程或主线程），两边都读
//    · cmd_*                  —— 主线程写（motorSend），后台线程读（motorSendHold）
//  MitFeedback 是 56 字节，赋值不可能是一条指令，中途被打断就会读到
//  「新帧的位置 + 旧帧的电流」这种跨帧混搭；安全检查拿它做判据是不可接受的。
//
//  因此把「反馈 + 下发指令」放进同一把锁（不能分成两把：motorCheck 必须把
//  「刚收到的反馈」和「刚下发的目标」放在一起比较跟随误差，分开锁就会
//  读到彼此的中间态）。所有访问一律走 snapshotMotor() / setMotorTarget()，
//  绝不直接碰这些字段。
// -----------------------------------------------------------------------------
struct MotorSnapshot {
  taihu::MitFeedback fb{};
  bool               have_fb = false;
  double             fb_time = 0.0;

  double cmd_q_motor          = 0.0;
  double cmd_qd_motor         = 0.0;
  double cmd_tau_motor        = 0.0;
  double cmd_target_joint_deg = 0.0;
};

// =============================================================================
//  联合体：电机 + 手爪 + 日志
// =============================================================================
struct Rig {
  // ---- 电机侧 ----
  taihu::SocketCanInterface                  leg_can;
  std::unique_ptr<taihu::MotorController>    motor;
  const taihu::MitModel*                     model = nullptr;
  uint32_t                                   motor_id = 1;
  double                                     sign = -1.0;
  double                                     mopp = 1.0;
  double                                     mit_kp = 300.0;
  double                                     mit_kd = 12.0;
  double                                     max_torque_nm = 2.64;
  double                                     max_current_a = 1.36;
  double                                     max_speed_rad_s = 9.0;
  double                                     max_track_err_deg = 10.0;
  double                                     joint_limit_deg = 130.0;
  double                                     fb_timeout_s = 0.15;

  bool   leg_open     = false;
  bool   motor_enabled = false;
  // 是否已有 MotorHoldScope 在后台维持电机（避免嵌套再起一条线程）
  bool   hold_active  = false;

  // 跨线程共享的电机状态（反馈 + 下发指令），只能通过下面两个函数访问：
  //   读 → snapshotMotor(rig)
  //   写目标 → setMotorTarget(rig, deg)
  // MotorHolder 后台线程与主线程同时读写这块数据，必须整块加锁。
  mutable std::mutex motor_mutex;
  MotorSnapshot      motor_state;

  // ---- 手爪侧 ----
  std::unique_ptr<hands::ClawController> claw;
  bool                                   claw_open = false;

  // ---- 日志 ----
  CsvLog log;
};

// =============================================================================
//  电机侧：帧收发 / 安全校验
// =============================================================================
double motorToJointDeg(const Rig& rig, double motor_rad) {
  return rig.sign * motor_rad / rig.mopp * kRadToDeg;
}

double jointToMotorRad(const Rig& rig, double joint_deg) {
  return rig.sign * joint_deg * kDegToRad * rig.mopp;
}

// ---- 跨线程状态访问的两个唯一入口（见 MotorSnapshot 的说明）----

/// 取一份自洽的电机状态快照。锁内只是 56+32 字节的 memcpy，200Hz 下开销可忽略。
MotorSnapshot snapshotMotor(const Rig& rig) {
  std::lock_guard<std::mutex> lk(rig.motor_mutex);
  return rig.motor_state;
}

/// 只更新「保持目标」，不动其余指令字段。必须在后台线程可能发帧时使用。
void setMotorTarget(Rig& rig, double joint_deg) {
  std::lock_guard<std::mutex> lk(rig.motor_mutex);
  rig.motor_state.cmd_target_joint_deg = joint_deg;
}

/// 把 leg_can 里所有属于本电机的 MIT 反馈帧收掉，更新电机状态里的反馈部分。
/// 返回值：本次是否收到新反馈。
bool motorDrainFeedback(Rig& rig) {
  bool got = false;
  taihu::CanFrame f{};
  for (int i = 0; i < 64 && rig.leg_can.receive(f, 0); ++i) {
    // 手爪的帧也在同一条总线上，ID 不同，这里直接跳过
    if (f.id != rig.motor_id || f.is_extended || f.dlc != 8 || f.data[0] != 1) continue;
    taihu::MitFeedback decoded{};
    if (!taihu::unpackMitFeedback(*rig.model, f, decoded)) continue;
    const double stamp = hands::now_seconds();
    {
      std::lock_guard<std::mutex> lk(rig.motor_mutex);
      rig.motor_state.fb      = decoded;
      rig.motor_state.have_fb = true;
      rig.motor_state.fb_time = stamp;
    }
    got = true;
  }
  return got;
}

/// 全量程校验后打包并发送一帧 MIT 力位混合指令。
/// 关节端量纲（度 / 度每秒 / Nm）→ 电机端量纲。
bool motorSend(Rig& rig, double q_joint_deg, double qd_joint_deg_s, double tau_joint_nm,
               std::string* err) {
  const double q_motor   = jointToMotorRad(rig, q_joint_deg);
  const double qd_motor  = rig.sign * qd_joint_deg_s * kDegToRad * rig.mopp;
  const double tau_motor = rig.sign * tau_joint_nm / rig.mopp;

  auto bad = [&](const char* what) {
    if (err) {
      *err = hands2can::sfmt("%s 超出 MIT 量程（q=%.4f rad, qd=%.4f rad/s, tau=%.3f Nm）", what,
                             q_motor, qd_motor, tau_motor);
    }
    return false;
  };
  if (rig.mit_kp < 0.0 || rig.mit_kp > kMitKpMax) return bad("kp");
  if (rig.mit_kd < 0.0 || rig.mit_kd > kMitKdMax) return bad("kd");
  if (!std::isfinite(q_motor) || std::fabs(q_motor) > kMitPosLimitRad) return bad("位置");
  if (!std::isfinite(qd_motor) || std::fabs(qd_motor) > kMitSpeedLimitRadS) return bad("速度");
  if (!std::isfinite(tau_motor) || tau_motor < rig.model->torque_min_nm ||
      tau_motor > rig.model->torque_max_nm)
    return bad("力矩");

  const taihu::CanFrame frame = taihu::packMitCommand(*rig.model, rig.motor_id, rig.mit_kp,
                                                     rig.mit_kd, q_motor, qd_motor, tau_motor);
  if (!rig.leg_can.send(frame)) {
    if (err) *err = "MIT 帧发送失败";
    return false;
  }
  {
    // 四个指令字段一起更新：后台线程读它们时要看到同一帧的完整组合
    std::lock_guard<std::mutex> lk(rig.motor_mutex);
    rig.motor_state.cmd_q_motor          = q_motor;
    rig.motor_state.cmd_qd_motor         = qd_motor;
    rig.motor_state.cmd_tau_motor        = tau_motor;
    rig.motor_state.cmd_target_joint_deg = q_joint_deg;
  }
  return true;
}

void motorStop(Rig& rig) {
  if (!rig.leg_open) return;
  taihu::CanFrame f{};
  f.id       = rig.motor_id;
  f.dlc      = 1;
  f.data[0]  = kCmdStop;
  if (!rig.leg_can.send(f)) {
    cli::note("★ 停止帧发送失败，请使用现场急停");
  }
}

/// 收反馈 + 安全检查。enforce_track=true 时同时检查跟随误差。
/// 全部判据基于同一份快照，不会出现「电流来自 A 帧、位置来自 B 帧」的混判。
bool motorCheck(Rig& rig, bool enforce_track, std::string* err) {
  motorDrainFeedback(rig);
  const MotorSnapshot s = snapshotMotor(rig);
  if (!s.have_fb) {
    if (err) *err = "还没收到任何 MIT 反馈帧";
    return false;
  }
  const double age = hands::now_seconds() - s.fb_time;
  if (age > rig.fb_timeout_s) {
    if (err) *err = hands2can::sfmt("电机反馈超时：%.1f ms 没收到新帧", age * 1000.0);
    return false;
  }
  if (s.fb.error_code != 0) {
    if (err) *err = hands2can::sfmt("电机报错，错误码 = 0x%08X", static_cast<unsigned>(s.fb.error_code));
    return false;
  }
  if (std::fabs(s.fb.current_a) > rig.max_current_a) {
    if (err)
      *err = hands2can::sfmt("电流超限：%.3f A > %.3f A", s.fb.current_a, rig.max_current_a);
    return false;
  }
  if (std::fabs(s.fb.torque_nm) > rig.max_torque_nm) {
    if (err)
      *err = hands2can::sfmt("力矩超限：%.3f Nm > %.3f Nm", s.fb.torque_nm, rig.max_torque_nm);
    return false;
  }
  if (std::fabs(s.fb.speed_rad_s) > rig.max_speed_rad_s) {
    if (err)
      *err = hands2can::sfmt("电机速度超限：%.2f rad/s > %.2f rad/s", s.fb.speed_rad_s,
                             rig.max_speed_rad_s);
    return false;
  }
  const double actual_deg = motorToJointDeg(rig, s.fb.position_rad);
  if (std::fabs(actual_deg) > rig.joint_limit_deg) {
    if (err)
      *err = hands2can::sfmt("关节位置越界：%.2f° 超过软限位 ±%.1f°", actual_deg,
                             rig.joint_limit_deg);
    return false;
  }
  if (enforce_track) {
    const double track = s.cmd_target_joint_deg - actual_deg;
    if (std::fabs(track) > rig.max_track_err_deg) {
      if (err)
        *err = hands2can::sfmt("跟随误差超限：目标 %.2f°，实际 %.2f°，误差 %.2f° > %.1f°",
                               s.cmd_target_joint_deg, actual_deg, track, rig.max_track_err_deg);
      return false;
    }
  }
  return true;
}

/// 用最近一次的目标重发一帧（保持不动）。
bool motorSendHold(Rig& rig, std::string* err) {
  return motorSend(rig, snapshotMotor(rig).cmd_target_joint_deg, 0.0, 0.0, err);
}

// =============================================================================
//  手爪侧：喂心跳 / 只读刷新
// =============================================================================
/// 只喂心跳 + 收反馈，绝不发动作命令。整个程序里手爪的所有「等待」都必须用它。
void clawFeed(Rig& rig) {
  if (!rig.claw || !rig.claw_open) return;
  try {
    rig.claw->settle(0.001);
  } catch (const std::exception&) {
    // 中断异常交给外层循环判断；这里只保证心跳不中断
  }
}

/// 采一小段反馈把 lastStatus/lastPosition 刷到最新（丢弃返回值）。
void clawRefresh(Rig& rig, double seconds) {
  if (!rig.claw || !rig.claw_open) return;
  try {
    std::string ignored;
    rig.claw->monitor(seconds, nullptr, &ignored);
  } catch (const std::exception&) {
  }
}

// =============================================================================
//  后台电机保持线程：手爪阻塞动作期间以 200Hz 保持电机
// =============================================================================
class MotorHolder {
 public:
  explicit MotorHolder(Rig& rig) : rig_(rig) {
    thread_ = std::thread([this] { loop(); });
  }
  ~MotorHolder() {
    stop_.store(true);
    if (thread_.joinable()) thread_.join();
  }
  MotorHolder(const MotorHolder&)            = delete;
  MotorHolder& operator=(const MotorHolder&) = delete;

  bool ok() const { return ok_.load(); }

  std::string error() const {
    std::lock_guard<std::mutex> lk(mutex_);
    return error_;
  }

  double ticks() const { return ticks_.load(); }

 private:
  void loop() {
    double next = hands::now_seconds();
    while (!stop_.load()) {
      std::string err;
      if (!motorSendHold(rig_, &err) || !motorCheck(rig_, true, &err)) {
        {
          std::lock_guard<std::mutex> lk(mutex_);
          error_ = err;
        }
        ok_.store(false);
        motorStop(rig_);
        return;
      }
      ticks_.fetch_add(1);
      next += kControlPeriodS;
      const double slack = next - hands::now_seconds();
      if (slack > 0.0) {
        std::this_thread::sleep_for(std::chrono::duration<double>(slack));
      } else {
        next = hands::now_seconds();   // 落后了就重新对齐，不补拍
      }
    }
  }

  Rig&                     rig_;
  std::thread              thread_;
  std::atomic<bool>        stop_{false};
  std::atomic<bool>        ok_{true};
  std::atomic<long long>   ticks_{0};
  mutable std::mutex       mutex_;
  std::string              error_;
};

/// 只在电机已使能时才启动后台保持线程。
/// 电机未使能时绝不能发 MIT 帧，否则会把电机重新拉起来。
class MotorHoldScope {
 public:
  explicit MotorHoldScope(Rig& rig) : rig_(rig) {
    if (rig.motor_enabled && !rig.hold_active) {
      holder_         = std::make_unique<MotorHolder>(rig);
      rig.hold_active = true;
      owns_           = true;
    }
  }
  ~MotorHoldScope() {
    // 先让后台线程 join 退出，再清标志。顺序反过来的话，在「标志已清、线程还在跑」
    // 的窗口里新建一个 Scope 会误判成「没人持有」而再起第二条线程，帧率翻倍。
    holder_.reset();
    if (owns_) rig_.hold_active = false;
  }
  MotorHoldScope(const MotorHoldScope&)            = delete;
  MotorHoldScope& operator=(const MotorHoldScope&) = delete;

  bool        ok() const { return holder_ ? holder_->ok() : true; }
  std::string error() const { return holder_ ? holder_->error() : std::string(); }
  long long   ticks() const { return holder_ ? static_cast<long long>(holder_->ticks()) : 0; }

 private:
  Rig&                         rig_;
  std::unique_ptr<MotorHolder> holder_;
  bool                         owns_ = false;
};

/// 纯观察性等待：电机已使能时必须同时发保持帧，否则手爪刷新的这几百毫秒里
/// 电机没有任何指令，位置环会掉力矩。
void clawRefreshHeld(Rig& rig, double seconds) {
  MotorHoldScope holder(rig);
  clawRefresh(rig, seconds);
  if (!holder.ok()) {
    cli::note("★ 手爪刷新期间电机保持失败：%s", holder.error().c_str());
    rig.motor_enabled = false;
  }
}

// =============================================================================
//  键盘输入（等待期间必须同时喂电机保持帧和手爪心跳）
// =============================================================================
enum class LineState { Ok, Eof, Interrupted };

bool readLine(std::string* out) {
  char buf[512];
  if (std::fgets(buf, sizeof(buf), stdin) == nullptr) return false;
  std::string s(buf);
  while (!s.empty() && (s.back() == '\n' || s.back() == '\r')) s.pop_back();
  const std::size_t b = s.find_first_not_of(" \t");
  if (b == std::string::npos) {
    s.clear();
  } else {
    const std::size_t e = s.find_last_not_of(" \t");
    s = s.substr(b, e - b + 1);
  }
  *out = s;
  return true;
}

std::string toLower(const std::string& text) {
  std::string out;
  out.reserve(text.size());
  for (char ch : text) out += static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  return out;
}

/// 待命时的一拍：电机保持一帧 + 手爪喂一次心跳。
void idleTick(Rig& rig, bool* motor_fault_reported) {
  // hold_active 时后台线程已在 200Hz 发保持帧，主线程只管手爪心跳
  if (rig.motor_enabled && !rig.hold_active) {
    std::string err;
    if (!motorSendHold(rig, &err) || !motorCheck(rig, false, &err)) {
      if (motor_fault_reported != nullptr && !*motor_fault_reported) {
        *motor_fault_reported = true;
        cli::note("★ 待命保持失败：%s", err.c_str());
        motorStop(rig);
        rig.motor_enabled = false;
      }
    }
  }
  clawFeed(rig);
}

/// 读一行。等待期间每 10ms 喂一次电机保持帧与手爪心跳。
LineState waitLine(const std::function<void()>& on_tick, const std::string& prompt,
                   std::string* out) {
  std::printf("%s", prompt.c_str());
  std::fflush(stdout);
  while (!hands::interrupted()) {
    struct pollfd pfd {};
    pfd.fd     = STDIN_FILENO;
    pfd.events = POLLIN;
    const int rc = ::poll(&pfd, 1, 5);
    if (rc < 0) {
      if (errno == EINTR) continue;
      return LineState::Eof;
    }
    if (rc == 0) {
      if (on_tick) on_tick();
      continue;
    }
    return readLine(out) ? LineState::Ok : LineState::Eof;
  }
  return LineState::Interrupted;
}

/// 危险动作前的就地确认：只认 y / Y / yes / YES。
bool confirmNow(Rig& rig, const char* what) {
  std::string line;
  bool        dummy = false;
  const LineState ls =
      waitLine([&] { idleTick(rig, &dummy); },
               hands2can::sfmt("  ⚠ 即将%s。输入 y 回车执行，其它任何输入都取消: ", what), &line);
  if (ls != LineState::Ok) {
    std::printf("\n");
    return false;
  }
  return line == "y" || line == "Y" || line == "yes" || line == "YES";
}

// =============================================================================
//  打印工具
// =============================================================================
void printMotorFeedback(const Rig& rig) {
  const MotorSnapshot s = snapshotMotor(rig);
  if (!s.have_fb) {
    cli::note("电机反馈   : （还没收到 MIT 反馈帧）");
    return;
  }
  const double age = hands::now_seconds() - s.fb_time;
  cli::note("电机反馈   : 位置 %.3f°（关节端）  速度 %.3f rad/s  电流 %.3f A  力矩 %.3f Nm",
            motorToJointDeg(rig, s.fb.position_rad), s.fb.speed_rad_s, s.fb.current_a,
            s.fb.torque_nm);
  cli::note("             错误码 0x%08X  线圈温度 %.1f℃  板温 %.1f℃  帧龄 %.1f ms",
            static_cast<unsigned>(s.fb.error_code), s.fb.coil_temp_c, s.fb.board_temp_c,
            age * 1000.0);
  cli::note("下发指令   : 位置 %.3f°  速度 %.3f°/s  力矩 %.3f Nm   kp=%.0f kd=%.0f",
            s.cmd_target_joint_deg, rig.sign * s.cmd_qd_motor / rig.mopp * kRadToDeg,
            rig.sign * s.cmd_tau_motor * rig.mopp, rig.mit_kp, rig.mit_kd);
}

void printClawStatus(const Rig& rig) {
  if (!rig.claw || !rig.claw_open) {
    cli::note("手爪       : （未打开）");
    return;
  }
  const auto* st = rig.claw->lastStatus();
  if (st == nullptr) {
    cli::note("手爪状态   : （还没收到状态帧）");
  } else {
    cli::note("手爪状态   : %s  故障位 0x%02X（%s）  上条结果 %s  到位 %s",
              proto::state_name(st->state), st->fault_mask,
              proto::fault_text(st->fault_mask).c_str(), proto::result_name(st->result),
              st->target_reached ? "是" : "否");
    cli::note("             同步误差 %.2f°  命令年龄 %d ms", st->sync_error_deg,
              st->command_age_ms);
  }
  const auto* pos = rig.claw->lastPosition();
  if (pos == nullptr) {
    cli::note("手爪角度   : （没收到位置帧）");
  } else {
    std::printf("  手爪角度   : M1 %.2f°%s  M2 %.2f°%s  M3 %.2f°%s\n", pos->angles_deg[0],
                pc::position_saturated(pos->angles_deg[0]) ? "(饱和)" : "", pos->angles_deg[1],
                pc::position_saturated(pos->angles_deg[1]) ? "(饱和)" : "", pos->angles_deg[2],
                pc::position_saturated(pos->angles_deg[2]) ? "(饱和)" : "");
  }
  const auto* dg = rig.claw->lastDiagnostic();
  if (dg != nullptr) {
    std::printf("  手爪占空比 : M1 %4d‰  M2 %4d‰  M3 %4d‰\n", dg->duty_permille[0],
                dg->duty_permille[1], dg->duty_permille[2]);
  }
}

void printAllStatus(const Rig& rig) {
  cli::section("当前状态");
  printMotorFeedback(rig);
  printClawStatus(rig);
}

// =============================================================================
//  手爪参数读取（18 个 id，按固件的 channel/id 配对规则发合法组合）
// =============================================================================
struct ParamMeta {
  uint8_t     id;
  const char* name;
  const char* unit;
  int         min_v;
  int         max_v;
};

const ParamMeta kParamMeta[] = {
    {1,  "kp（比例）",            "x10",   0, 500},
    {2,  "ki（积分）",            "x10",   0, 500},
    {3,  "kd（微分）",            "x10",   0, 500},
    {4,  "integral_limit",        "",      0, 700},
    {5,  "minimum PWM",           "‰",     0, 1000},
    {6,  "maximum PWM",           "‰",     1, 1000},
    {7,  "startup PWM",           "‰",     0, 1000},
    {8,  "startup_counts",        "counts",1, 100},
    {9,  "startup_ms",            "ms",    10, 800},
    {10, "global_seek PWM",       "‰",     0, 1000},
    {11, "seek_stall_ms",         "ms",    100, 2000},
    {12, "seek_timeout_ms",       "ms",    2500, 15000},
    {13, "profile_group（只读）", "",      1, 12},
    {14, "grip PWM",              "‰",     0, 1000},
    {15, "grip_stall_ms",         "ms",    100, 2000},
    {16, "grip_timeout_ms",       "ms",    2500, 15000},
    {17, "seek PWM",              "‰",     0, 1000},
    {18, "hold PWM",              "‰",     0, 1000},
};

const ParamMeta* metaOf(uint8_t id) {
  for (const auto& m : kParamMeta) {
    if (m.id == id) return &m;
  }
  return nullptr;
}

void printDutyRow(const char* label, int v1, int v2, int v3) {
  std::printf("  %-20s", label);
  const int vals[3] = {v1, v2, v3};
  for (int v : vals) {
    if (v < 0) std::printf(" %8s", "—");
    else std::printf(" %8d", v);
  }
  std::printf("\n");
}

void printReadableParams(Rig& rig) {
  cli::section("手爪电机参数读取（只发固件支持的合法组合）");
  if (!rig.claw || !rig.claw_open) {
    cli::note("手爪未打开，跳过。");
    return;
  }

  // 固件 parameter_read() 的 channel==0 分支只认这 6 个 id。
  const uint8_t kGlobalIds[] = {10, 11, 12, 13, 15, 16};
  // channel 1..3 分支只认这 12 个 id。
  const uint8_t kPerMotorIds[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 14, 17, 18};

  int         global_ok = 0, global_total = 0;
  int         per_ok = 0, per_total = 0;
  std::string global_failed;
  std::string per_failed;

  // 54 次阻塞往返（每次最多 1.5s），期间必须持续给电机发保持帧
  MotorHoldScope hold_guard(rig);

  int16_t seek_global = -1;
  int16_t seek_pwm[3] = {-1, -1, -1};
  int16_t grip_pwm[3] = {-1, -1, -1};
  int16_t hold_pwm[3] = {-1, -1, -1};

  std::printf("\n[1] 全局参数：channel=0（三路共用同一个值）\n");
  std::printf("%-4s %-26s %-8s %10s\n", "ID", "参数", "单位", "值");
  cli::rule();
  for (uint8_t id : kGlobalIds) {
    ++global_total;
    int16_t          v     = 0;
    std::string      err;
    const bool       ok    = rig.claw->paramGet(id, 0, &v, &err);
    const ParamMeta* meta  = metaOf(id);
    std::printf("%-4u %-26s %-8s", static_cast<unsigned>(id), meta ? meta->name : "?",
                meta ? meta->unit : "?");
    if (ok) {
      ++global_ok;
      const bool out = meta != nullptr && (v < meta->min_v || v > meta->max_v);
      std::printf(" %9d%s\n", static_cast<int>(v), out ? "!" : " ");
      if (id == 10) seek_global = v;
    } else {
      std::printf(" %10s\n", "—");
      if (!global_failed.empty()) global_failed += ", ";
      global_failed += std::to_string(static_cast<unsigned>(id));
    }
    clawFeed(rig);
  }
  cli::rule();

  std::printf("\n[2] 单路参数：channel=1..3（M1/M2/M3 三列）\n");
  std::printf("%-4s %-26s %-8s %10s %10s %10s\n", "ID", "参数", "单位", "M1", "M2", "M3");
  cli::rule();
  for (uint8_t id : kPerMotorIds) {
    const ParamMeta* meta = metaOf(id);
    std::printf("%-4u %-26s %-8s", static_cast<unsigned>(id), meta ? meta->name : "?",
                meta ? meta->unit : "?");
    for (int ch = 1; ch <= 3; ++ch) {
      ++per_total;
      int16_t     v = 0;
      std::string err;
      if (rig.claw->paramGet(id, ch, &v, &err)) {
        ++per_ok;
        const bool out = meta != nullptr && (v < meta->min_v || v > meta->max_v);
        std::printf(" %9d%s", static_cast<int>(v), out ? "!" : " ");
        if (id == 17) seek_pwm[ch - 1] = v;
        else if (id == 14) grip_pwm[ch - 1] = v;
        else if (id == 18) hold_pwm[ch - 1] = v;
      } else {
        std::printf(" %10s", "—");
        if (!per_failed.empty()) per_failed += ", ";
        per_failed += "id=" + std::to_string(static_cast<unsigned>(id)) + " ch=" +
                      std::to_string(ch);
      }
      clawFeed(rig);
    }
    std::printf("\n");
  }
  cli::rule();
  std::printf("  「!」= 超出建议区间（固件可能仍接受，但行为不一定符合预期）\n\n");

  std::printf("[3] 占空比一览（‰，1000‰ = 满占空）\n");
  std::printf("  %-20s %8s %8s %8s\n", "purpose", "M1", "M2", "M3");
  cli::rule();
  printDutyRow("seek_global(id=10)", seek_global, seek_global, seek_global);
  printDutyRow("seek_pwm(id=17)", seek_pwm[0], seek_pwm[1], seek_pwm[2]);
  printDutyRow("grip_pwm(id=14)", grip_pwm[0], grip_pwm[1], grip_pwm[2]);
  printDutyRow("hold_pwm(id=18)", hold_pwm[0], hold_pwm[1], hold_pwm[2]);
  cli::rule();
  cli::note("seek_pwm  : SEEK_OPEN 每路的驱动占空比");
  cli::note("grip_pwm  : GRIP 每路的驱动占空比（未触发 startup 时）");
  cli::note("hold_pwm  : 夹到位后保压用的占空比");
  cli::note("★ 这些都是固件 RAM 里的值，掉电恢复默认；改它们不需要重新烧录。");

  std::printf("\n  可读性：全局 %d/%d 项，单路 %d/%d 格（合计 %d/%d 格）\n", global_ok,
              global_total, per_ok, per_total, global_ok + per_ok, global_total + per_total);
  if (!global_failed.empty()) cli::note("全局读失败 id：%s", global_failed.c_str());
  if (!per_failed.empty()) cli::note("单路读失败：%s", per_failed.c_str());
  if (!hold_guard.ok()) {
    cli::note("★ 读参数期间电机保持失败：%s", hold_guard.error().c_str());
    rig.motor_enabled = false;
  }
  cli::note("说明：18 个 id × 3 通道 = 54 格，但固件 parameter_read() 有配对规则 ——");
  cli::note("      ch=0 只认 id 10/11/12/13/15/16；ch=1..3 只认 id 1..9/14/17/18。");
  cli::note("      错配组合固件回 result=INVALID，所以上表只发合法组合。");
}

// =============================================================================
//  排查清单
// =============================================================================
void printCanChecklist(const std::string& channel) {
  cli::note("排查清单：");
  cli::note("  1) 由你自己执行确认总线是否已配置并 up：");
  cli::note("     sudo ip link set %s type can bitrate 1000000", channel.c_str());
  cli::note("     sudo ip link set %s up", channel.c_str());
  cli::note("     ip -details link show %s", channel.c_str());
  cli::note("  2) 120Ω 终端电阻只应装在总线两端，不能每块板都装");
  cli::note("  3) 手爪驱动板是否上电、板载 LED 是否在闪");
  cli::note("  4) 手爪基地址是否正确（当前见 --base-id，可用 claw_menu --once 2 查）");
}

void printClearFaultHints() {
  cli::note("排查清单：");
  cli::note("  1) CAN 是否真的通（本程序前面已收到状态帧，说明基本通）");
  cli::note("  2) 只接了部分电机时，悬空通道霍尔读成 0x07 会让固件回 result=FAULT");
  cli::note("  3) 检查电机线 / 霍尔线是否插紧，尤其刚拆装过的通道");
  cli::note("  4) 清不掉故障时不要强行发动作命令");
}

void printMotorErrorBits(uint32_t bits) {
  if (bits == 0) {
    cli::note("错误位     : 0（无错误）");
    return;
  }
  struct Entry {
    uint32_t    mask;
    const char* name;
  };
  static const Entry kTable[] = {
      {0x00000001u, "内部软件错误"},   {0x00000002u, "过压"},
      {0x00000004u, "欠压"},           {0x00000010u, "启动错误"},
      {0x00000020u, "速度反馈错误"},   {0x00000040u, "过流"},
      {0x00000080u, "软件错误"},       {0x00010000u, "编码器通讯错误"},
      {0x00020000u, "电机温度过高"},   {0x00040000u, "电路板温度过高"},
      {0x00080000u, "驱动芯片错误"},
  };
  std::string text;
  uint32_t    covered = 0;
  for (const auto& e : kTable) {
    if ((bits & e.mask) == 0) continue;
    covered |= e.mask;
    if (!text.empty()) text += ", ";
    text += e.name;
  }
  const uint32_t unknown = bits & ~covered;
  if (unknown != 0) {
    char tail[48];
    std::snprintf(tail, sizeof(tail), "%s未定义位 0x%08X", text.empty() ? "" : ", ", unknown);
    text += tail;
  }
  cli::note("错误位     : 0x%08X  %s", static_cast<unsigned>(bits), text.c_str());
}

// =============================================================================
//  运动：保持 / 五次多项式轨迹
// =============================================================================
/// 在 seconds 秒内保持当前目标不动，200Hz 发帧，同时喂手爪心跳。
bool motorHoldFor(Rig& rig, double seconds, std::string* err) {
  const double start = hands::now_seconds();
  double       next  = start;
  while (true) {
    if (hands::interrupted()) {
      if (err) *err = "用户中断（Ctrl+C）";
      return false;
    }
    const double el = hands::now_seconds() - start;
    if (el >= seconds) return true;
    if (!motorSendHold(rig, err)) return false;
    if (!motorCheck(rig, true, err)) return false;
    clawFeed(rig);
    next += kControlPeriodS;
    const double slack = next - hands::now_seconds();
    if (slack > 0.0) std::this_thread::sleep_for(std::chrono::duration<double>(slack));
    else next = hands::now_seconds();
  }
}

/// 电机从 from_deg 沿五次多项式走到 to_deg，耗时 duration_s。
/// 全程 200Hz 发 MIT 位置帧 + 速度前馈；每拍喂一次手爪心跳。
bool motorMoveQuintic(Rig& rig, const char* phase, double from_deg, double to_deg,
                      double duration_s, std::string* err) {
  const double delta  = to_deg - from_deg;
  const double peak_v = 1.875 * std::fabs(delta) / duration_s;
  cli::note("%s：%.2f° → %.2f°（Δ=%.2f°，%.2fs，五次多项式）", phase, from_deg, to_deg, delta,
            duration_s);
  cli::note("  预估峰值速度 %.3f °/s（= %.4f rad/s，电机端上限 %.1f rad/s）", peak_v,
            peak_v * kDegToRad * rig.mopp, kMitSpeedLimitRadS);

  const double start = hands::now_seconds();
  double       next  = start;
  double       next_print = start;

  while (true) {
    if (hands::interrupted()) {
      if (err) *err = "用户中断（Ctrl+C）";
      return false;
    }
    const double now = hands::now_seconds();
    const double el  = now - start;
    const double u   = (duration_s <= 0.0) ? 1.0 : std::min(1.0, el / duration_s);
    const double s   = quintic(u);
    const double sd  = quinticRate(u, duration_s);

    const double q_deg    = from_deg + delta * s;
    const double qd_deg_s = delta * sd;

    if (!motorSend(rig, q_deg, qd_deg_s, 0.0, err)) return false;
    if (!motorCheck(rig, true, err)) return false;
    clawFeed(rig);

    // 每拍取一次快照：日志和屏幕上的所有电机列都来自同一帧，不会互相矛盾
    const MotorSnapshot snap = snapshotMotor(rig);

    if (rig.log.isOpen()) {
      double        dummy[3] = {0.0, 0.0, 0.0};
      int           duty[3]  = {-1, -1, -1};
      const auto*   pos      = (rig.claw && rig.claw_open) ? rig.claw->lastPosition() : nullptr;
      if (pos != nullptr) {
        for (int i = 0; i < 3; ++i) dummy[i] = pos->angles_deg[i];
      }
      const auto* dg = (rig.claw && rig.claw_open) ? rig.claw->lastDiagnostic() : nullptr;
      if (dg != nullptr) {
        for (int i = 0; i < 3; ++i) duty[i] = dg->duty_permille[i];
      }
      const auto* st = (rig.claw && rig.claw_open) ? rig.claw->lastStatus() : nullptr;
      rig.log.row(now - start, phase, q_deg, motorToJointDeg(rig, snap.fb.position_rad),
                  q_deg - motorToJointDeg(rig, snap.fb.position_rad), qd_deg_s,
                  snap.fb.position_rad, snap.fb.speed_rad_s, snap.fb.current_a, snap.fb.torque_nm,
                  snap.fb.error_code,
                  st ? static_cast<int>(st->state) : -1, st ? st->fault_mask : -1,
                  st ? static_cast<int>(st->result) : -1, dummy, duty);
    }

    if (now >= next_print) {
      std::printf("    t=%4.1f/%4.1fs  目标 %7.2f°  实际 %7.2f°  误差 %6.2f°  力矩 %6.3f Nm\n",
                  std::min(el, duration_s), duration_s, q_deg,
                  motorToJointDeg(rig, snap.fb.position_rad),
                  q_deg - motorToJointDeg(rig, snap.fb.position_rad), snap.fb.torque_nm);
      std::fflush(stdout);
      next_print += 0.5;
    }

    if (u >= 1.0) break;

    next += kControlPeriodS;
    const double slack = next - hands::now_seconds();
    if (slack > 0.0) {
      std::this_thread::sleep_for(std::chrono::duration<double>(slack));
    } else {
      next = hands::now_seconds();
    }
  }
  if (rig.log.isOpen()) rig.log.flush();
  cli::note("  到位：目标 %.2f°，实际 %.2f°", to_deg,
            motorToJointDeg(rig, snapshotMotor(rig).fb.position_rad));
  return true;
}

// =============================================================================
//  电机侧开机自检
// =============================================================================
bool motorSelfCheck(Rig& rig, const Options& opt) {
  cli::section("电机开机自检");
  std::string err;

  // ---- 0. 打开 CAN ----
  cli::note("打开 %s（1 Mbit/s）...", opt.can_leg.c_str());
  if (!rig.leg_can.open(opt.can_leg.c_str(), 1000000)) {
    cli::note("✗ 打开 %s 失败（SocketCanInterface 不返回原因）", opt.can_leg.c_str());
    printCanChecklist(opt.can_leg);
    return false;
  }
  rig.leg_open = true;
  cli::note("✓ %s 已打开", opt.can_leg.c_str());

  // ---- 1. 置 MIT 8 字节模式并读回校验 ----
  cli::note("置 MIT 力位混合模式（0x71 = 0）...");
  if (!rig.motor->setEightByteMode(0)) {
    cli::note("✗ 写入 0x71=0 失败（无应答，只表示发送失败）");
    return false;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  uint32_t mode = 0xFFFFFFFFu;
  if (!rig.motor->readEightByteMode(mode)) {
    cli::note("✗ 读回 0x71 失败 → 电机没有应答，检查 ID / 接线 / 供电");
    printCanChecklist(opt.can_leg);
    return false;
  }
  if (mode != 0) {
    cli::note("✗ 写入 0x71=0 后读回 %u（不是 0），拒绝运动", mode);
    return false;
  }
  cli::note("✓ 8 字节模式 = 0（MIT / PT）");
  clawFeed(rig);

  // ---- 2. 母线电压 / 欠压阈值 ----
  int32_t bus_mv = 0;
  if (rig.motor->readBusVoltage(bus_mv)) {
    int32_t low_mv = 0;
    if (rig.motor->readLowVoltageThreshold(low_mv)) {
      cli::note("✓ 母线电压 %.2f V，欠压阈值 %.2f V", bus_mv / 1000.0, low_mv / 1000.0);
      if (bus_mv < low_mv) {
        cli::note("✗ 母线电压低于欠压阈值，驱动器可能会报欠压");
        return false;
      }
    } else {
      cli::note("✓ 母线电压 %.2f V（欠压阈值读不到，跳过）", bus_mv / 1000.0);
    }
  } else {
    cli::note("! 母线电压读不到（0x14 无应答），继续");
  }
  clawFeed(rig);

  // ---- 3. 错误位 → 清错误 → 复查 ----
  uint32_t err_bits = 0;
  if (!rig.motor->readErrorState(err_bits)) {
    cli::note("✗ 读取错误状态（0x0A）失败");
    return false;
  }
  printMotorErrorBits(err_bits);
  cli::note("发送一次清除错误码（0x0B）...");
  if (!rig.motor->clearError()) {
    cli::note("✗ 清除错误码帧发送失败");
    return false;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  clawFeed(rig);
  uint32_t err_after = 0;
  if (!rig.motor->readErrorState(err_after)) {
    cli::note("✗ 复查错误状态失败");
    return false;
  }
  if (err_after != 0) {
    printMotorErrorBits(err_after);
    cli::note("✗ 清除后仍有错误位，拒绝后续动作");
    return false;
  }
  cli::note("✓ 错误位已清零");
  clawFeed(rig);

  // ---- 4. 读当前位置 ----
  double pos_rad = 0.0;
  if (!rig.motor->readPosition(pos_rad)) {
    cli::note("✗ 读取位置（0x08）失败");
    return false;
  }
  if (std::fabs(pos_rad) > 12.45) {
    cli::note("✗ 位置读数 %.3f rad 超出有效范围，编码器可能异常", pos_rad);
    return false;
  }
  const double start_deg = motorToJointDeg(rig, pos_rad);
  cli::note("✓ 当前位置 %.3f°（关节端）", start_deg);
  if (std::fabs(start_deg) > rig.joint_limit_deg) {
    cli::note("✗ 当前位置超出软限位 ±%.1f°，拒绝运动", rig.joint_limit_deg);
    return false;
  }
  clawFeed(rig);

  // ---- 5. 解抱闸：0x1C 目标电流 = 0 ----
  cli::note("解抱闸：setTargetCurrent(0)（0x1C）...");
  if (!rig.motor->setTargetCurrent(0)) {
    cli::note("✗ 解抱闸帧发送失败");
    return false;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  clawFeed(rig);

  // ---- 6. 复核 MIT 模式并发首帧 ----
  mode = 0xFFFFFFFFu;
  if (!rig.motor->readEightByteMode(mode) || mode != 0) {
    cli::note("✗ 解抱闸后复核 8 字节模式失败（读回 %u）", mode);
    return false;
  }
  cli::note("✓ 解抱闸后 8 字节模式仍为 0");

  // 首帧：以当前位置为目标，kp/kd 正常、速度为 0、力矩 0 → 电机原地保持
  rig.motor_enabled  = true;
  setMotorTarget(rig, start_deg);
  if (!motorSend(rig, start_deg, 0.0, 0.0, &err)) {
    cli::note("✗ 首帧下发失败：%s", err.c_str());
    rig.motor_enabled = false;
    motorStop(rig);
    return false;
  }
  clawFeed(rig);

  // ---- 7. 等第一个有效反馈 ----
  cli::note("等待首个 MIT 反馈帧（1s）...");
  {
    const double deadline = hands::now_seconds() + 1.0;
    while (hands::now_seconds() < deadline) {
      if (motorDrainFeedback(rig)) break;
      clawFeed(rig);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }
  if (!snapshotMotor(rig).have_fb) {
    cli::note("✗ 1s 内没收到任何 MIT 反馈帧 → 电机不响应 MIT 模式");
    rig.motor_enabled = false;
    motorStop(rig);
    return false;
  }
  {
    const MotorSnapshot s = snapshotMotor(rig);
    cli::note("✓ 收到反馈：位置 %.3f°，电流 %.3f A", motorToJointDeg(rig, s.fb.position_rad),
              s.fb.current_a);
  }

  // ---- 8. 五次多项式回 0 位 ----
  const double now_deg = motorToJointDeg(rig, snapshotMotor(rig).fb.position_rad);
  if (std::fabs(now_deg) > 0.2) {
    cli::note("电机用 MIT 模式缓慢回 0 位（%.1fs，五次多项式，避免阶跃冲击）", opt.selfcheck_s);
    if (!motorMoveQuintic(rig, "MOTOR_HOME", now_deg, 0.0, opt.selfcheck_s, &err)) {
      cli::note("✗ 回 0 位失败：%s", err.c_str());
      rig.motor_enabled = false;
      motorStop(rig);
      return false;
    }
  } else {
    cli::note("电机已在 0 位附近（%.3f°），跳过回零动作", now_deg);
  }
  rig.motor_enabled = true;
  setMotorTarget(rig, 0.0);
  cli::note("✓ 电机自检完成，当前在 0 位待命");
  return true;
}

// =============================================================================
//  手爪侧开机自检（与 claw_demo 的 7 段流程完全一致）
// =============================================================================
bool clawSelfCheck(Rig& rig) {
  cli::section("手爪开机自检");
  const hands::ClawConfig& cfg = rig.claw->config();
  std::string              err;

  // ---- ① 通讯检查 ----
  cli::note("① 通讯检查（0.6s 内应收到状态帧）...");
  clawRefreshHeld(rig, 0.6);
  if (rig.claw->lastStatus() == nullptr) {
    cli::note("✗ %.1fs 内没收到任何状态帧 → 通讯不通", 0.6);
    printCanChecklist(cfg.can_channel);
    return false;
  }
  cli::note("✓ 已收到状态帧，通讯正常");
  printClawStatus(rig);

  // ---- ② 清除错误码 ----
  cli::note("② 发送清除错误码（0x03），最多重试 3 次 ...");
  bool cleared = false;
  for (int attempt = 1; attempt <= 3; ++attempt) {
    std::string e;
    if (rig.claw->clearFault(&e)) {
      cleared = true;
      cli::note("✓ 第 %d 次清故障成功", attempt);
      break;
    }
    cli::note("  第 %d 次清故障失败：%s", attempt, e.c_str());
    clawRefreshHeld(rig, 0.4);
    clawFeed(rig);
  }
  if (!cleared) {
    cli::note("✗ 3 次都没清掉故障");
    printClearFaultHints();
  }

  // ---- ③ 读取电机参数 ----
  // paramGet 是阻塞往返，几十次加起来可能数秒，期间必须继续给电机发保持帧
  cli::note("③ 读取手爪电机参数（占空比等）...");
  printReadableParams(rig);
  if (!cleared) {
    cli::note("✗ 故障没清掉，自检中止（不会发任何动作命令）");
    return false;
  }

  // ---- ④ 键盘确认后张开 ----
  cli::note("④ 需要键盘确认后才会让三指张开");
  if (!confirmNow(rig, "让三指张开到机械限位")) {
    cli::note("已取消手爪自检。");
    return false;
  }

  // ---- ⑤ SEEK_OPEN ----
  cli::note("⑤ SEEK_OPEN（0x0A，三路同帧同步）...");
  {
    std::string e;
    rig.claw->stop(&e);
    rig.claw->settle(cfg.direction_settle_s);

    const double wait_s = cfg.seek_timeout_ms / 1000.0 + 1.0;
    const double t0     = hands::now_seconds();
    bool         ok     = false;
    {
      MotorHoldScope holder(rig);
      ok = rig.claw->seekOpen(pc::kAllMotorMask, true, &e, wait_s);
      if (!holder.ok()) {
        cli::note("★ 张开期间电机保持失败：%s", holder.error().c_str());
        rig.motor_enabled = false;
        return false;
      }
      cli::note("  张开期间电机保持帧 %lld 帧", holder.ticks());
    }
    double       dt     = hands::now_seconds() - t0;

    if (!ok && dt < 0.3) {
      cli::note("  SEEK_OPEN 在 %.2fs 就被拒绝 → 命令没被接受（%s），清故障重试一次", dt,
                e.c_str());
      clawRefreshHeld(rig, 0.2);
      std::string e2;
      rig.claw->clearFault(&e2);
      rig.claw->stop(&e2);
      rig.claw->settle(cfg.direction_settle_s);
      e.clear();
      const double t1 = hands::now_seconds();
      {
        MotorHoldScope retry_holder(rig);
        ok = rig.claw->seekOpen(pc::kAllMotorMask, true, &e, wait_s);
        if (!retry_holder.ok()) {
          cli::note("★ 重试张开期间电机保持失败：%s", retry_holder.error().c_str());
          rig.motor_enabled = false;
          return false;
        }
      }
      dt = hands::now_seconds() - t1;
    }
    clawRefreshHeld(rig, 0.4);
    if (ok) {
      cli::note("✓ 三指已张开到机械限位（耗时 %.2fs）", dt);
    } else {
      cli::note("✗ 张开失败（耗时 %.2fs）：%s", dt, e.c_str());
      cli::note("  在这个位置继续标零会让零点偏低，请自行判断机械状态");
      if (!confirmNow(rig, "在这个位置继续标零（不推荐）")) {
        cli::note("已取消手爪自检。");
        return false;
      }
    }
  }
  printClawStatus(rig);

  // ---- ⑥ 标零 ----
  cli::note("⑥ SET_ZERO（0x04），把这个位置记为 0° ...");
  {
    std::string    e;
    bool           zero_ok = false;
    MotorHoldScope holder(rig);
    zero_ok = rig.claw->setZero(false, &e);
    if (!holder.ok()) {
      cli::note("★ 标零期间电机保持失败：%s", holder.error().c_str());
      rig.motor_enabled = false;
      return false;
    }
    if (!zero_ok) {
      cli::note("✗ 标零失败：%s", e.c_str());
      return false;
    }
    rig.claw->setZeroed(true);
    clawFeed(rig);
    clawRefreshHeld(rig, 0.4);
    const auto* pos = rig.claw->lastPosition();
    if (pos != nullptr) {
      cli::note("✓ 标零完成，三路读数：M1 %.2f°  M2 %.2f°  M3 %.2f°", pos->angles_deg[0],
                pos->angles_deg[1], pos->angles_deg[2]);
      for (int m = 0; m < 3; ++m) {
        if (pc::position_saturated(pos->angles_deg[m])) {
          cli::note("  ★ M%d 读数已饱和，标零结果不可信", m + 1);
        }
      }
    } else {
      cli::note("✓ 标零命令已执行（没读到位置帧复核）");
    }
  }
  printClawStatus(rig);

  // ---- ⑦ 完成 ----
  cli::note("⑦ 手爪自检完成");
  std::string line;
  bool        dummy = false;
  if (waitLine([&] { idleTick(rig, &dummy); }, "  按回车返回 ... ", &line) !=
      LineState::Ok) {
    return false;
  }
  return true;
}

// =============================================================================
//  手爪动作（阻塞期间由 MotorHolder 保持电机）
// =============================================================================
/// 关手爪：GRIP。返回是否成功。
bool actClawGrip(Rig& rig) {
  cli::section("手爪闭合（GRIP 0x0D）");
  const hands::ClawConfig& cfg = rig.claw->config();

  if (rig.motor_enabled) {
    if (!confirmNow(rig, "在电机保持不动的状态下让三指闭合")) {
      std::printf("  已取消。\n");
      return false;
    }
  }

  // 清掉残留故障（夹紧后霍尔抖动可能已把固件打成 FAULT）
  {
    clawRefreshHeld(rig, 0.2);
    const auto* st = rig.claw->lastStatus();
    if (st != nullptr && st->state == hands2can::State::Fault) {
      cli::note("检测到 FAULT 态，先清故障 ...");
      std::string e;
      if (!rig.claw->clearFault(&e)) {
        cli::note("✗ 清故障失败：%s", e.c_str());
        printClearFaultHints();
        return false;
      }
      clawRefreshHeld(rig, 0.3);
    }
  }

  std::string e;
  rig.claw->stop(&e);
  rig.claw->settle(cfg.direction_settle_s);

  const double t0 = hands::now_seconds();
  bool         ok = false;
  {
    MotorHoldScope holder(rig);
    ok = rig.claw->grip(true, &e);
    if (!holder.ok()) {
      cli::note("★ 闭合期间电机保持失败：%s", holder.error().c_str());
      rig.motor_enabled = false;
      return false;
    }
    clawRefresh(rig, 0.4);
    cli::note("  闭合期间电机保持帧 %lld 帧", holder.ticks());
  }
  const double dt = hands::now_seconds() - t0;

  if (ok) {
    std::printf("  ✓ 三指已闭合（耗时 %.2fs）\n", dt);
  } else {
    std::printf("  ✗ 闭合失败（耗时 %.2fs）：%s\n", dt, e.c_str());
    if (dt < 0.3) {
      cli::note("耗时极短 → 命令被固件拒绝，手指完全没动");
      cli::note("  故障位 0x01/0x02/0x04 = 单路电机故障；0x40/0x80 = 同步/通信超时");
    } else {
      cli::note("耗时接近等待窗 → 命令被接受，但没检测到霍尔边沿");
      cli::note("  可能原因：已夹在张开端 / 占空比不够 / 霍尔线松 / 被物体挡住");
    }
  }
  printClawStatus(rig);
  return ok;
}

/// 开手爪：SEEK_OPEN（三路同帧同步）。返回是否成功。
bool actClawOpen(Rig& rig) {
  cli::section("手爪张开（SEEK_OPEN 0x0A，三路同帧同步）");
  const hands::ClawConfig& cfg = rig.claw->config();

  if (rig.motor_enabled) {
    if (!confirmNow(rig, "在电机保持不动的状态下让三指张开")) {
      std::printf("  已取消。\n");
      return false;
    }
  }

  {
    clawRefreshHeld(rig, 0.2);
    const auto* st = rig.claw->lastStatus();
    if (st != nullptr && st->state == hands2can::State::Fault) {
      cli::note("检测到 FAULT 态，先清故障 ...");
      std::string e;
      if (!rig.claw->clearFault(&e)) {
        cli::note("✗ 清故障失败：%s", e.c_str());
        printClearFaultHints();
        return false;
      }
      clawRefreshHeld(rig, 0.3);
    }
  }

  std::string e;
  rig.claw->stop(&e);
  rig.claw->settle(cfg.direction_settle_s);

  const double wait_s = cfg.seek_timeout_ms / 1000.0 + 1.0;
  const double t0     = hands::now_seconds();
  bool         ok     = false;
  {
    MotorHoldScope holder(rig);
    ok = rig.claw->seekOpen(pc::kAllMotorMask, true, &e, wait_s);
    if (!holder.ok()) {
      cli::note("★ 张开期间电机保持失败：%s", holder.error().c_str());
      rig.motor_enabled = false;
      return false;
    }
    clawRefresh(rig, 0.4);
    cli::note("  张开期间电机保持帧 %lld 帧", holder.ticks());
  }
  const double dt = hands::now_seconds() - t0;

  if (ok) {
    std::printf("  ✓ 三指已张开到机械限位（耗时 %.2fs）\n", dt);
  } else {
    std::printf("  ✗ 张开失败（耗时 %.2fs）：%s\n", dt, e.c_str());
    cli::note("耗时极短 → 命令被拒绝；耗时接近等待窗 → 没检测到霍尔边沿（没到位）");
  }
  printClawStatus(rig);
  return ok;
}

// =============================================================================
//  一个完整动作周期
// =============================================================================
enum class CycleResult { Done, Aborted, Quit };

/// 在周期内的关键点等一个指定按键（允许 p 打印参数，q 退出）。
bool waitCycleKey(Rig& rig, const char* required_key, const char* hint, bool* quit) {
  *quit = false;
  std::string line;
  bool        dummy = false;
  while (true) {
    const LineState ls =
        waitLine([&] { idleTick(rig, &dummy); },
                 hands2can::sfmt("  输入 %s 回车%s（p=打印参数，q=退出）: ", required_key, hint),
                 &line);
    if (ls == LineState::Interrupted) return false;
    if (ls == LineState::Eof) return false;
    const std::string cmd = toLower(line);
    if (cmd.empty()) continue;
    if (cmd == required_key) return true;
    if (cmd == "p" || cmd == "param" || cmd == "params") {
      printReadableParams(rig);
      printAllStatus(rig);
      continue;
    }
    if (cmd == "q" || cmd == "quit" || cmd == "exit") {
      *quit = true;
      return false;
    }
    std::printf("  只接受 %s / p / q，请重新输入。\n", required_key);
  }
}

CycleResult runCycle(Rig& rig, const Options& opt) {
  cli::section("正式运动：一个完整动作周期");
  cli::note("步骤：电机 0°→%.1f°（%.1fs，手爪张开）→ 键盘 c 闭合 → 电机 %.1f°→0°（%.1fs，"
            "手爪闭合）→ 键盘 o 张开",
            opt.target_deg, opt.duration_s, opt.target_deg, opt.duration_s);

  if (!rig.motor_enabled) {
    cli::note("✗ 电机不处于使能保持状态（自检未通过或已停机），拒绝执行运动周期");
    return CycleResult::Aborted;
  }

  std::string err;
  bool        quit = false;

  // ---- 阶段 1：电机 0° → 目标角，手爪保持张开 ----
  if (!motorMoveQuintic(rig, "MOTOR_GO", 0.0, opt.target_deg, opt.duration_s, &err)) {
    cli::note("✗ 去程失败：%s", err.c_str());
    return CycleResult::Aborted;
  }
  setMotorTarget(rig, opt.target_deg);
  if (!motorHoldFor(rig, 0.3, &err)) {
    cli::note("✗ 去程到点保持失败：%s", err.c_str());
    return CycleResult::Aborted;
  }
  cli::note("电机已到位（%.2f°）并保持不动，手爪仍然张开。",
            motorToJointDeg(rig, snapshotMotor(rig).fb.position_rad));

  // ---- 阶段 2：键盘 c → 手爪闭合 ----
  if (!waitCycleKey(rig, "c", " 让手爪闭合", &quit)) {
    if (quit) return CycleResult::Quit;
    cli::note("周期被中断。");
    return CycleResult::Aborted;
  }
  if (!actClawGrip(rig)) {
    cli::note("✗ 手爪闭合失败，周期中止。");
    return CycleResult::Aborted;
  }

  // ---- 阶段 3：电机 目标角 → 0°，手爪保持闭合 ----
  if (!motorMoveQuintic(rig, "MOTOR_BACK", opt.target_deg, 0.0, opt.duration_s, &err)) {
    cli::note("✗ 回程失败：%s", err.c_str());
    return CycleResult::Aborted;
  }
  setMotorTarget(rig, 0.0);
  if (!motorHoldFor(rig, 0.3, &err)) {
    cli::note("✗ 回程到点保持失败：%s", err.c_str());
    return CycleResult::Aborted;
  }
  cli::note("电机已回到 0 位（%.2f°）并保持不动，手爪仍然闭合。",
            motorToJointDeg(rig, snapshotMotor(rig).fb.position_rad));

  // ---- 阶段 4：键盘 o → 手爪张开 ----
  if (!waitCycleKey(rig, "o", " 让手爪张开", &quit)) {
    if (quit) return CycleResult::Quit;
    cli::note("周期被中断。");
    return CycleResult::Aborted;
  }
  if (!actClawOpen(rig)) {
    cli::note("✗ 手爪张开失败，周期中止。");
    return CycleResult::Aborted;
  }

  cli::section("✓ 一个完整周期结束");
  cli::note("电机停在 0 位保持，手爪已张到机械限位。");
  printAllStatus(rig);
  if (rig.log.isOpen()) rig.log.flush();
  return CycleResult::Done;
}

// =============================================================================
//  主菜单
// =============================================================================
void printMenu() {
  cli::section("主菜单");
  cli::note("  r  再跑一个完整动作周期");
  cli::note("  o  只张开手爪（SEEK_OPEN）");
  cli::note("  c  只闭合手爪（GRIP）");
  cli::note("  p  打印手爪可读参数 + 当前状态");
  cli::note("  s  重跑开机自检（电机回 0 位 + 手爪 7 段自检）");
  cli::note("  q  退出");
  cli::note("  ★ 所有动作命令都需要回车确认；q / Ctrl+C 任何时候都能退出。");
}

bool ensureHandReady(Rig& rig, const char* what) {
  if (!rig.claw || !rig.claw_open) return false;
  clawRefreshHeld(rig, 0.2);
  const auto* st = rig.claw->lastStatus();
  if (st != nullptr && st->state == hands2can::State::Fault) {
    cli::note("手爪当前处于 FAULT 态，%s 前先清故障 ...", what);
    std::string e;
    if (!rig.claw->clearFault(&e)) {
      cli::note("✗ 清故障失败：%s", e.c_str());
      printClearFaultHints();
      return false;
    }
    clawRefreshHeld(rig, 0.3);
  }
  return true;
}

// =============================================================================
//  收尾
// =============================================================================
void shutdownRig(Rig& rig) {
  if (rig.motor_enabled) {
    motorStop(rig);
    rig.motor_enabled = false;
  }
  if (rig.claw && rig.claw_open) {
    std::string e;
    rig.claw->stop(&e);
  }
  if (rig.log.isOpen()) rig.log.close();
  if (rig.leg_open) {
    // SocketCanInterface 不提供显式 close 的返回值；析构会关 fd
    rig.leg_open = false;
  }
  if (rig.claw && rig.claw_open) {
    rig.claw->close();
    rig.claw_open = false;
  }
}

// =============================================================================
//  打印计划（不加 --confirm / 加 --dry-run）
// =============================================================================
void printPlan(const Options& opt) {
  cli::section("运行计划（未接管硬件）");
  cli::note("电机   : %s 上 ID=%u，型号 %s，mopp=%.2f，sign=%+.0f",
            opt.can_leg.c_str(), static_cast<unsigned>(opt.motor_id), opt.model.c_str(), opt.mopp,
            opt.sign);
  cli::note("手爪   : %s 上 base=11→%u，group=%d（11..%u 共 6 个 ID）", opt.can_claw.c_str(),
            static_cast<unsigned>(opt.base_id), opt.group,
            static_cast<unsigned>(opt.base_id + 5));
  cli::note("MIT    : kp=%.0f  kd=%.0f（位置环，速度前馈）", opt.mit_kp, opt.mit_kd);
  cli::note("轨迹   : 0° → %.1f° 用 %.1fs，回程同长，五次多项式", opt.target_deg,
            opt.duration_s);
  cli::note("            峰值速度 %.3f °/s，峰值加速度 %.4f °/s²",
            1.875 * std::fabs(opt.target_deg) / opt.duration_s,
            5.7735 * std::fabs(opt.target_deg) / (opt.duration_s * opt.duration_s));
  cli::note("自检   : 电机五次多项式回 0 位用 %.1fs", opt.selfcheck_s);
  cli::note("安全门限: |力矩| ≤ %.2f Nm，|电流| ≤ %.2f A，|电机速度| ≤ %.2f rad/s",
            opt.max_torque_nm, opt.max_current_a, opt.max_speed_rad_s);
  cli::note("          |跟随误差| ≤ %.1f°，|关节位置| ≤ %.1f°", opt.max_track_err_deg,
            opt.joint_limit_deg);
  cli::note("日志   : %s", opt.no_log ? "不写" : (opt.log_dir + "/leg_claw_cycle_<时间戳>.csv").c_str());
  cli::note("循环   : %s", opt.cycles == 0 ? "不限（输入 q 退出）" : (std::to_string(opt.cycles) + " 个周期").c_str());

  cli::section("动作流程");
  cli::note("① 开机自检");
  cli::note("   · 电机：CAN 通 → 0x71=0 并读回 → 母线电压 / 欠压阈值 → 0x0A 错误位");
  cli::note("           → 0x0B 清错误 + 复查 → 0x08 读位置 → 0x1C=0 解抱闸");
  cli::note("           → 复核 0x71=0 → 五次多项式回 0 位（%.1fs）", opt.selfcheck_s);
  cli::note("   · 手爪：通讯检查 → 清故障 → 读参数 → 键盘确认 → SEEK_OPEN → SET_ZERO → 确认");
  cli::note("   · 完成后电机与手爪都待命，需要键盘确认才进入正式运动");
  cli::note("② 正式运动（每个周期）");
  cli::note("   · 键盘确认 → 电机 0°→%.1f°（%.1fs），手爪保持张开", opt.target_deg,
            opt.duration_s);
  cli::note("   · 到位后电机保持不动，键盘 c → 手爪 GRIP 闭合");
  cli::note("   · 电机 %.1f°→0°（%.1fs），手爪保持闭合", opt.target_deg, opt.duration_s);
  cli::note("   · 到位后电机保持不动，键盘 o → 手爪 SEEK_OPEN 张开");
  cli::note("   · 完全张开 → 周期结束，回到主菜单");
  cli::note("③ 任何时候：p=打印参数，s=重跑自检，q=退出");

  cli::section("没有做任何事");
  cli::note("本次运行没有打开 CAN，也没有向任何硬件发送任何帧。");
  cli::note("确认真实硬件与现场安全后，请加 --confirm 重新运行，例如：");
  std::printf(
      "\n  ./build/leg_claw_cycle --confirm --can-leg can0 --can-claw can0"
      " --motor-id %u --target-deg %.1f --duration-s %.1f\n\n",
      static_cast<unsigned>(opt.motor_id), opt.target_deg, opt.duration_s);
}

// =============================================================================
//  主流程
// =============================================================================
int run(const Options& opt) {
  if (!opt.confirm || opt.dry_run) {
    printPlan(opt);
    return 0;
  }

  Rig rig;
  rig.motor_id          = opt.motor_id;
  rig.sign              = opt.sign;
  rig.mopp              = opt.mopp;
  rig.mit_kp            = opt.mit_kp;
  rig.mit_kd            = opt.mit_kd;
  rig.max_torque_nm     = opt.max_torque_nm;
  rig.max_current_a     = opt.max_current_a;
  rig.max_speed_rad_s   = opt.max_speed_rad_s;
  rig.max_track_err_deg = opt.max_track_err_deg;
  rig.joint_limit_deg   = opt.joint_limit_deg;
  rig.model             = &taihu::mitModel(opt.model);

  // ---- 日志 ----
  if (!opt.no_log) {
    if (!rig.log.open(opt.log_dir, "leg_claw_cycle")) {
      cli::note("! 日志文件打不开（%s），本次不写日志", opt.log_dir.c_str());
    } else {
      cli::note("日志：%s", rig.log.filename().c_str());
    }
  }

  // ---- 电机控制器（借用 leg_can，只做 5 字节命令）----
  taihu::MotorController::Config mc;
  mc.can_id                = opt.motor_id;
  mc.motor_model           = opt.model;
  mc.gear_ratio            = rig.model->gear_ratio;
  mc.motor_output_per_joint = opt.mopp;
  mc.can_interface         = opt.can_leg;
  rig.motor                = std::make_unique<taihu::MotorController>(rig.leg_can, mc);

  // ---- 手爪控制器（自持一条独立 socket，但同一条总线）----
  hands::ClawConfig cfg   = hands::ClawConfig::forGroup(opt.group);
  cfg.can_channel         = opt.can_claw;
  cfg.base_id             = opt.base_id;
  cfg.profile_group       = opt.group;
  rig.claw                = std::make_unique<hands::ClawController>(cfg);
  rig.claw->setZeroed(opt.zeroed);
  {
    std::string e;
    if (!rig.claw->open(&e)) {
      cli::note("✗ 打不开手爪通道：%s", e.c_str());
      printCanChecklist(opt.can_claw);
      shutdownRig(rig);
      return 1;
    }
    rig.claw_open = true;
  }

  int  rc          = 0;
  bool self_ok     = false;
  bool need_selfc  = true;
  int  cycles_done = 0;

  try {
    while (!hands::interrupted()) {
      // ---------- 自检 ----------
      if (need_selfc) {
        need_selfc = false;
        self_ok    = false;

        if (!motorSelfCheck(rig, opt)) {
          cli::note("电机自检未通过。");
          if (!confirmNow(rig, "在电机自检未完全通过的情况下继续手爪自检")) {
            rc = 1;
            break;
          }
        }
        if (!clawSelfCheck(rig)) {
          cli::note("手爪自检未通过。");
          if (!confirmNow(rig, "在自检未通过的情况下继续进入正式运动")) {
            rc = 1;
            break;
          }
        }
        self_ok = true;

        cli::section("✓ 开机自检完成");
        printAllStatus(rig);
        cli::note("电机在 0 位保持，手爪在机械限位（已标零）。");
        std::string line;
        bool        dummy = false;
        if (waitLine([&] { idleTick(rig, &dummy); },
                     "  确认进入正式运动？回车继续，输入 q 退出: ", &line) != LineState::Ok) {
          break;
        }
        if (toLower(line) == "q") break;
        if (rig.log.isOpen()) rig.log.flush();

        // 自检刚完成，直接跑第一个周期
        const CycleResult cr = runCycle(rig, opt);
        if (cr == CycleResult::Quit) break;
        if (cr == CycleResult::Done) ++cycles_done;
        if (opt.cycles > 0 && cycles_done >= opt.cycles) break;
        continue;
      }

      // ---------- 主菜单 ----------
      printMenu();
      std::string line;
      bool        dummy = false;
      const LineState ls =
          waitLine([&] { idleTick(rig, &dummy); },
                   "\n  请输入命令（r/o/c/p/s/q）后回车: ", &line);
      if (ls == LineState::Interrupted) break;
      if (ls == LineState::Eof) break;
      if (line.empty()) continue;
      const std::string cmd = toLower(line);

      if (cmd == "q" || cmd == "quit" || cmd == "exit") break;
      if (cmd == "h" || cmd == "help" || cmd == "?" || cmd == "m" || cmd == "menu") {
        printMenu();
        continue;
      }
      if (cmd == "p" || cmd == "param" || cmd == "params") {
        printReadableParams(rig);
        printAllStatus(rig);
        continue;
      }
      if (cmd == "s" || cmd == "selfcheck") {
        need_selfc = true;
        continue;
      }
      if (cmd == "r" || cmd == "run" || cmd == "cycle") {
        const CycleResult cr = runCycle(rig, opt);
        if (cr == CycleResult::Quit) break;
        if (cr == CycleResult::Done) ++cycles_done;
        if (opt.cycles > 0 && cycles_done >= opt.cycles) break;
        continue;
      }
      if (cmd == "o" || cmd == "open") {
        if (!ensureHandReady(rig, "张开")) continue;
        actClawOpen(rig);
        continue;
      }
      if (cmd == "c" || cmd == "close" || cmd == "grip") {
        if (!ensureHandReady(rig, "闭合")) continue;
        actClawGrip(rig);
        continue;
      }
      std::printf("  未知指令「%s」。可用：r/o/c/p/s/q/h\n", line.c_str());
    }
    (void)self_ok;
  } catch (const std::exception& e) {
    cli::note("✗ 运行异常：%s", e.what());
    rc = 2;
  }

  cli::section("退出");
  const std::string log_name = rig.log.filename();
  shutdownRig(rig);
  if (!log_name.empty()) cli::note("日志已保存：%s", log_name.c_str());
  cli::note("已完成 %d 个完整周期。", cycles_done);
  return rc;
}

}  // namespace

// =============================================================================
//  main
// =============================================================================
int main(int argc, char** argv) {
  hands::install_interrupt_handler();

  Options opt;
  try {
    opt = parseArgs(argc, argv);
  } catch (const std::invalid_argument& e) {
    std::fprintf(stderr, "参数错误：%s\n\n", e.what());
    usage(argv[0]);
    return 64;
  }

  if (opt.help) {
    usage(argv[0]);
    return 0;
  }

  std::printf("=========================================================================\n");
  std::printf("  腿臂 + 手爪 联合调试（第一阶段）\n");
  std::printf("  电机 %s/ID=%u  手爪 %s/base=%u  目标 %.1f°  %.1fs\n", opt.can_leg.c_str(),
              static_cast<unsigned>(opt.motor_id), opt.can_claw.c_str(),
              static_cast<unsigned>(opt.base_id), opt.target_deg, opt.duration_s);
  std::printf("=========================================================================\n");
  if (!opt.confirm || opt.dry_run) {
    std::printf("  ★ 未加 --confirm（或加了 --dry-run）：只打印计划，不碰硬件。\n");
  }
  std::printf("\n");

  try {
    return run(opt);
  } catch (const std::invalid_argument& e) {
    std::fprintf(stderr, "参数错误：%s\n", e.what());
    return 64;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "运行失败：%s\n", e.what());
    return 1;
  }
}