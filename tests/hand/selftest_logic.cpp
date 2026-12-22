// =============================================================================
//  selftest_logic.cpp  ——  纯逻辑与配置自测（不需要 CAN、不需要硬件）
//
//  覆盖：
//    - posctrl 的掩码解析、拆帧、目标校验、饱和判定、霍尔合法码
//    - 500ms / 800ms 堵转看门狗（这是本程序唯一的安全保证）
//    - ClawConfig 的 4 组预设与 group 映射
// =============================================================================
#include <cstdio>
#include <string>
#include <vector>

#include "hands_motorctl_module/claw_config.h"
#include "hands_motorctl_module/position_ctrl_logic.h"
namespace claw_selftest_logic {

namespace {

int g_pass = 0;
int g_fail = 0;

void check(bool cond, const char* what) {
  if (cond) {
    ++g_pass;
  } else {
    ++g_fail;
    std::printf("  ❌ %s\n", what);
  }
}

void check_near(double got, double want, double tol, const char* what) {
  const double d = got - want;
  if (d <= tol && d >= -tol) {
    ++g_pass;
  } else {
    ++g_fail;
    std::printf("  ❌ %s : got %.6f, want %.6f\n", what, got, want);
  }
}

void section(const char* name) { std::printf("── %s\n", name); }

}  // namespace

int run_cli() {
  namespace pc = posctrl;

  section("常量：分辨率 / 最小步长 / 安全窗口");
  {
    check_near(pc::kDegPerHallCount, 0.0954659, 1e-6, "1 个霍尔计数 ≈ 0.0955°");
    check_near(pc::kMinDeltaDeg, pc::kDegPerHallCount * 5.0, 1e-9, "最小步长 = 5 个计数");
    // ★ 上位机必须严格早于固件的 800ms，否则断电来不及
    check(pc::kStallWindowSeconds < pc::kFirmwareStallSeconds, "上位机窗口 0.5s < 固件 0.8s");
    check(pc::kMoveTimeoutCapSeconds < 15.0, "运动预算上限 < 固件 15s");
  }

  section("饱和判定");
  {
    check(!pc::position_saturated(0.0), "0° 未饱和");
    check(!pc::position_saturated(319.9), "319.9° 未饱和");
    check(pc::position_saturated(327.67), "327.67° 饱和");
    check(pc::position_saturated(-327.67), "-327.67° 饱和");
    check(pc::check_saturation(325.0).ok() == false, "325° 触发告警");
    check(pc::check_saturation(100.0).ok() == true, "100° 正常");
  }

  section("霍尔合法码表 {1,5,4,6,2,3}");
  {
    for (int c : {1, 5, 4, 6, 2, 3}) {
      check(pc::hall_code_valid(c), "合法码");
    }
    check(!pc::hall_code_valid(0), "0x0 非法（悬空）");
    check(!pc::hall_code_valid(7), "0x7 非法（全悬空）");
    check(!pc::hall_code_valid(-1), "-1 非法");
  }

  section("掩码解析 parse_motor_mask");
  {
    check(pc::parse_motor_mask("m1") == 0x01, "m1 → 0x01");
    check(pc::parse_motor_mask("m12") == 0x03, "m12 → 0x03");
    check(pc::parse_motor_mask("m123") == 0x07, "m123 → 0x07");
    check(pc::parse_motor_mask("m1,3") == 0x05, "m1,3 → 0x05");
    check(pc::parse_motor_mask("m1+3") == 0x05, "m1+3 → 0x05");
    check(pc::parse_motor_mask("123") == 0x07, "123 → 0x07");
    check(pc::parse_motor_mask("") == 0, "空串 → 0");
    check(pc::parse_motor_mask("m4") == 0, "m4 越界 → 0");

  }

  section("固件支持的掩码与拆帧");
  {
    check(pc::firmware_supported_mask(0x07), "三路 0x07 有单帧");
    check(pc::firmware_supported_mask(0x01), "M1 有单帧");
    check(pc::firmware_supported_mask(0x02), "M2 有单帧");
    check(pc::firmware_supported_mask(0x04), "M3 有单帧");
    check(!pc::firmware_supported_mask(0x03), "M1+M2 无单帧");
    check(!pc::firmware_supported_mask(0x05), "M1+M3 无单帧");

    const auto s3 = pc::split_move_masks(0x07);
    check(s3.size() == 1 && s3[0] == 0x07, "0x07 不拆");

    const auto s2 = pc::split_move_masks(0x03);
    check(s2.size() == 2, "0x03 拆成两条");
    check(s2[0] == 0x01 && s2[1] == 0x02, "0x03 → M1 再 M2");
  }

  section("多路参考坐标 = 选中各路平均值");
  {
    const double pos[3] = {10.0, 20.0, 40.0};
    check_near(pc::frame_reference_deg(pos, 0x01), 10.0, 1e-9, "只选 M1 → 10");
    check_near(pc::frame_reference_deg(pos, 0x07), (10.0 + 20.0 + 40.0) / 3.0, 1e-9,
               "三路 → 平均 23.333");
    check_near(pc::frame_reference_deg(pos, 0x06), 30.0, 1e-9, "M2+M3 → 平均 30");
  }

  section("位移换算 displacement_of / will_move_of");
  {
    const double pos[3] = {10.0, 10.0, 10.0};
    double       disp[3];
    pc::displacement_of(pos, 0x07, 5.0, disp);
    for (int i = 0; i < 3; ++i) check_near(disp[i], 5.0, 1e-9, "三路一致时各自 +5");

    // 起点不一致 → 各路实际转角不同（这是最容易出事故的地方）
    const double pos2[3] = {0.0, 10.0, 20.0};
    pc::displacement_of(pos2, 0x07, 6.0, disp);
    // 平均 10，+6 = 16；则 M1 走 +16，M2 走 +6，M3 走 -4
    check_near(disp[0], 16.0, 1e-9, "M1 实际 +16");
    check_near(disp[1], 6.0, 1e-9, "M2 实际 +6");
    check_near(disp[2], -4.0, 1e-9, "M3 实际 -4");

    bool wm[3];
    pc::will_move_of(pos, 0x07, 0.0, wm);
    check(!wm[0] && !wm[1] && !wm[2], "增量 0 → 都不动");
  }

  section("目标校验 check_target");
  {
    // 未标零：允许 [-30, 120]
    check(pc::check_target(0.0, 10.0, /*zeroed=*/false).ok(), "未标零 +10 合法");
    check(pc::check_target(0.0, -20.0, /*zeroed=*/false).ok(), "未标零 -20 合法");
    check(!pc::check_target(0.0, -40.0, /*zeroed=*/false).ok(), "未标零 -40 越界");
    // 标零后：允许 [0, 120]
    check(pc::check_target(0.0, -5.0, /*zeroed=*/true).ok() == false, "标零后 -5 越界");
    check(pc::check_target(100.0, 10.0, /*zeroed=*/true).ok(), "标零后 100+10 合法");
    check(!pc::check_target(100.0, 30.0, /*zeroed=*/true).ok(), "标零后 100+30=130 越界");
    check(!pc::check_target(50.0, 10.0, /*zeroed=*/true, /*saturated=*/true).ok(),
          "饱和时一律拒绝");
  }

  section("运动预算 move_budget_seconds");
  {
    // 名义时间 = |delta| / (rpm * 6)，再加 10s 余量
    check_near(pc::move_budget_seconds(12.0, 8.0), 12.0 / 48.0 + 10.0, 1e-9, "12° @8rpm");
    check_near(pc::move_budget_seconds(-12.0, 8.0), 12.0 / 48.0 + 10.0, 1e-9, "负角度用绝对值");
    check(pc::move_budget_seconds(0.0, 8.0) >= 10.0, "零位移也有 10s 余量");
  }

  section("单路霍尔看门狗 HallWatchdog");
  {
    pc::HallWatchdog dog;
    dog.begin(1, 0.0);
    check(!dog.stalled(0.4), "0.4s 未堵转");
    check(dog.stalled(0.5), "0.5s 判堵转");
    check(dog.stalled(1.0), "1.0s 仍堵转");
    // 喂一个**相同**的霍尔码不算有效变化
    check(!dog.feed(5, 0.3), "相同码不算边沿");
    check(dog.stalled(1.0), "相同码不刷新计时");
    // 喂合法且不同 → 有效边沿，刷新计时
    check(dog.feed(4, 1.0), "不同码算边沿");
    check(!dog.stalled(1.4), "刷新后 0.4s 未堵转");
    check(dog.stalled(1.5), "刷新后 0.5s 判堵转");
    check(dog.valid_edges() == 1, "累计 1 个有效边沿");
  }

  section("单路看门狗：非法霍尔码不算边沿");
  {
    pc::HallWatchdog dog;
    dog.begin(1, 0.0);
    dog.feed(5, 0.1);
    check(!dog.feed(0, 0.2), "码 0x0 非法，不算边沿");
    check(!dog.feed(7, 0.3), "码 0x7 非法，不算边沿");
    check(dog.stalled(0.5), "非法码不刷新计时 → 仍会判堵转");
  }

  section("多路看门狗 MultiHallWatchdog：哪些路才监视");
  {
    pc::MultiHallWatchdog dog;
    const bool wm[3] = {true, true, false};   // M3 预算不会动
    dog.begin(0x07, wm, 0.0);

    check(dog.selected(1) && dog.selected(2) && dog.selected(3), "三路都被选中");
    check(dog.watching(1) && dog.watching(2), "M1/M2 在监视范围");
    check(!dog.watching(3), "M3 预算不动 → 不监视");
    check(dog.any_watching(), "还有在监视的电机");
    check(dog.stalled_motor(0.4) == 0, "0.4s 未到窗口，不报堵转");
    check(dog.stalled_motor(0.5) == 1, "0.5s 报 M1 堵转（按 M1→M2→M3 顺序）");
  }

  section("多路看门狗：喂霍尔边沿可刷新计时");
  {
    pc::MultiHallWatchdog dog;
    const bool wm[3] = {true, false, false};
    dog.begin(0x01, wm, 0.0);
    dog.feed_hall(1, 5, 0.1);                 // 首次只作基准
    check(!dog.stalled(0.4), "0.4s 未堵转");
    check(dog.feed_hall(1, 4, 0.45), "0.45s 码变化 → 有效边沿");
    check(!dog.stalled(0.9), "刷新后 0.45s 未堵转");
    // 0.45 + 0.5 = 0.95，但 0.95-0.45 在二进制浮点下是 0.4999999…，
    // 所以测 0.96 而不是正好 0.95（这是浮点比较，不是逻辑错误）。
    check(dog.stalled(0.96), "刷新后 >0.5s 判堵转");
    check(dog.edges(1) == 1, "累计 1 个边沿");
    check(dog.total_edges() == 1, "总边沿 1");
  }

  section("多路看门狗：★ 先 feed_duty 再 feed_hall（2026-11-16 实机踩的坑）");
  {
    // 某路刚被固件单独断电的那一帧，霍尔当然没变化。
    // 若先判霍尔就会误报堵转；先 feed_duty 把该路标成 done 就不会。
    pc::MultiHallWatchdog dog;
    const bool wm[3] = {true, true, true};
    dog.begin(0x07, wm, 0.0);

    for (int m = 1; m <= 3; ++m) {
      dog.feed_duty(m, 900, 0.1);
      dog.feed_hall(m, 5, 0.1);
    }
    check(!dog.done(1) && !dog.done(2) && !dog.done(3), "三路都在被驱动");

    dog.feed_hall(2, 4, 0.3);
    dog.feed_hall(3, 4, 0.3);

    // M1 到位：占空比 0 → 先标 done，再喂（没变化的）霍尔
    dog.feed_duty(1, 0, 0.6);
    dog.feed_hall(1, 5, 0.85);
    check(dog.done(1), "M1 已标为断电");
    check(!dog.watching(1), "M1 已移出监视范围");
    check(dog.stalled_motor(0.6) == 0, "0.6s 时 M2/M3 才静默 0.3s，不报堵转");
    check(dog.stalled_motor(0.85) == 2, "0.85s 报的是 M2（M1 已断电不参与）");
  }

  section("多路看门狗：★ 顺序反了就会误报堵转（反例，证明为何必须 duty 先行）");
  {
    pc::MultiHallWatchdog wm_dog;
    const bool wm[3] = {true, true, true};
    wm_dog.begin(0x07, wm, 0.0);
    for (int m = 1; m <= 3; ++m) {
      wm_dog.feed_duty(m, 900, 0.1);
      wm_dog.feed_hall(m, 5, 0.1);
    }
    wm_dog.feed_hall(2, 4, 0.3);
    wm_dog.feed_hall(3, 4, 0.3);

    // 处理这一帧时若先喂霍尔、并在喂占空比之前就查堵转：
    wm_dog.feed_hall(1, 5, 0.6);
    check(wm_dog.stalled_motor(0.6) == 1,
          "此刻查堵转会误报 M1 ← 这就是 2026-11-16 实机踩到的坑");
    // 补上 feed_duty(0) 之后才正确
    wm_dog.feed_duty(1, 0, 0.6);
    check(wm_dog.done(1), "补喂占空比 0 后 M1 被标为断电");
    check(wm_dog.stalled_motor(0.6) == 0, "误报消失");
  }

  section("多路看门狗：断电后又重新驱动，要重置计时");
  {
    pc::MultiHallWatchdog dog;
    const bool wm[3] = {true, false, false};
    dog.begin(0x01, wm, 0.0);
    dog.feed_duty(1, 900, 0.05);
    dog.feed_hall(1, 5, 0.05);
    dog.feed_duty(1, 0, 0.2);          // 到位断电
    check(dog.done(1), "已断电");
    dog.feed_duty(1, 900, 2.0);        // 2 秒后又驱动
    check(!dog.done(1), "重新驱动 → done 清零");
    check(!dog.stalled(2.4), "计时已重置到 2.0s，2.4s 未堵转");
    check(dog.stalled(2.5), "2.5s 判堵转");
  }

  section("ClawConfig：4 组预设");
  {
    using hands::ClawConfig;

    const ClawConfig g1 = ClawConfig::group1();
    check(g1.profile_group == 1, "group1.profile_group = 1");
    check(g1.activePid(1).min_pwm == 100 && g1.activePid(1).max_pwm == 100,
          "group1 M1 min==max==100（PID 退化成定速）");

    const ClawConfig g2 = ClawConfig::group2();
    check(g2.profile_group == 2, "group2.profile_group = 2");
    check(g2.activePid(1).max_pwm == 1000, "group2 M1 maximum=1000");
    check(g2.activePid(1).startup_pwm == 600, "group2 M1 startup=600");
    check_near(g2.activePid(2).ki, 20.0, 1e-9, "group2 M2 ki=20（PI 试验）");
    check_near(g2.activePid(1).ki, 0.0, 1e-9, "group2 M1 ki=0");
    check_near(g2.activePid(3).ki, 0.0, 1e-9, "group2 M3 ki=0");

    const ClawConfig g3 = ClawConfig::group3();
    check(g3.activePid(1).max_pwm == 100, "group3 M1 maximum=100");

    const ClawConfig g4 = ClawConfig::group4();
    check(g4.activePid(3).max_pwm == 100, "group4 M3 maximum=100");

    // 超出范围时 forGroup 回落到 group1
    check(ClawConfig::forGroup(9).profile_group == 1, "forGroup(9) 回落 group1");

    // 换算常量
    check_near(g1.degPerHallCount(), 360.0 / (6.0 * 628.5), 1e-12, "degPerHallCount");
    check_near(g1.min_delta_deg(), 0.47733, 1e-4, "min_delta_deg ≈ 0.477°");
    check_near(g1.min_speed_rpm(), 4.0, 1e-9, "min_speed_rpm = 4.0");
    check_near(g1.max_speed_rpm(), 17.0, 1e-9, "max_speed_rpm = 17.0");
    // 心跳必须远小于固件 500ms 看门狗
    check(g1.heartbeat_s < 0.5, "heartbeat < 500ms");
    check(g1.stall_window_s < g1.stall_timeout_ms / 1000.0,
          "上位机堵转窗口 < 固件 800ms");
  }

  std::printf("\n%s：%d 项通过，%d 项失败\n",
              g_fail == 0 ? "✅ 逻辑自测全绿" : "❌ 有失败", g_pass, g_fail);
  return g_fail == 0 ? 0 : 1;
}

}  // namespace claw_selftest_logic
