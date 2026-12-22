// =============================================================================
//  claw_config.cpp  ——  4 个 group 预设工厂的实现
//
//  ★ 除 PID 表与 group 号之外，四组预设的其它字段完全相同 ——
//    因为固件里 group 唯一改变的就是 claw_module_profiles 的取值。
//    真正烧在板子上的 group 由固件编译期 CLAW_PROFILE_GROUP 决定，
//    上位机这里的 profile_group 只用于：
//      1) 显示「这组 PID 的预期上限是多少」；
//      2) 参数校验时比对标称值是否被改过。
// =============================================================================
#include "claw_config.h"

namespace hands {
namespace {

ClawConfig makeBase(int group) {
  ClawConfig cfg;
  cfg.profile_group = group;

  // 每路的寻端/夹持/保持占空比在固件里是**按电机固定**的（模块 4/5/6），
  // 不随 group 变化，所以四组预设都一样。
  cfg.seek_duty = {1000, 1000, 1000};
  cfg.grip_duty = {950, 950, 950};
  cfg.hold_duty = {950, 950, 950};
  return cfg;
}

}  // namespace

ClawConfig ClawConfig::group1() {
  ClawConfig cfg = makeBase(1);
  // group 1：三路 min_pwm == max_pwm == 100‰ → PID 输出被钉死成定速开环。
  // 带机械负载时很可能转不动，然后 500ms 就被上位机断电。
  for (int m = 0; m < 3; ++m) {
    cfg.modules[static_cast<size_t>(m)] = ClawPidConfig{12, 0, 0, 150, 100, 100, 100, 2, 400};
  }
  return cfg;
}

ClawConfig ClawConfig::group2() {
  ClawConfig cfg = makeBase(2);
  // group 2：full PWM range，60% startup。这是唯一经验证能带负载的一组。
  cfg.modules[3] = ClawPidConfig{12, 0, 0, 150, 100, 1000, 600, 2, 200};
  cfg.modules[4] = ClawPidConfig{12, 20, 0, 150, 100, 1000, 600, 2, 200};  // PI 试验
  cfg.modules[5] = ClawPidConfig{12, 0, 0, 150, 100, 1000, 600, 2, 200};
  return cfg;
}

ClawConfig ClawConfig::group3() {
  ClawConfig cfg = makeBase(3);
  for (int m = 0; m < 3; ++m) {
    cfg.modules[static_cast<size_t>(6 + m)] =
        ClawPidConfig{12, 0, 0, 150, 100, 100, 100, 2, 400};
  }
  return cfg;
}

ClawConfig ClawConfig::group4() {
  ClawConfig cfg = makeBase(4);
  for (int m = 0; m < 3; ++m) {
    cfg.modules[static_cast<size_t>(9 + m)] =
        ClawPidConfig{12, 0, 0, 150, 100, 100, 100, 2, 400};
  }
  return cfg;
}

ClawConfig ClawConfig::forGroup(int group) {
  switch (group) {
    case 2:  return group2();
    case 3:  return group3();
    case 4:  return group4();
    default: return group1();
  }
}

}  // namespace hands
