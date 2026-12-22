// =============================================================================
//  claw_param_set.cpp  ——  手爪固件 RAM 参数在线读写（含通道 0 全局参数）
//
//  为什么新建这个工具：原项目 claw_test params 的 --motor 限死 1..3，
//  写不了通道 0 的全局参数（id 10/11/12/15/16），而原项目按用户铁律不许改。
//  本工具直接链接原项目已编译的 libhand.a（只读引用，不改原项目任何文件）。
//
//  ★ 全部写入只进固件 RAM，掉电恢复默认值 —— 不烧录、不持久。
//  ★ 固件要求手爪空闲（MOVING/GRIP 中写参数会回 BUSY）。
//  ★ 通道/ID 配对规则（claw_control.c parameter_read/write）：
//      --motor 0     → 只认 id 10/11/12/15/16（全局）
//      --motor 1..3  → 只认 id 1..9/14/17/18（单路；13 只读）
//
//  用法:
//    claw_param_set --channel can0 --motor 0 --id 11 --get
//    claw_param_set --channel can0 --motor 0 --id 11 --value 200 --confirm
//    claw_param_set --channel can0 --motor 1 --id 9  --value 50  --confirm
//  不加 --confirm 只打印计划不发帧；--get 是纯读，不需要 --confirm。
// =============================================================================
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "claw_config.h"
#include "claw_controller.h"

namespace {

struct Options {
  std::string channel = "can0";
  int base_id = 11;
  int group   = 1;
  int motor   = -1;
  int id      = -1;
  int value   = -1;
  bool get     = false;
  bool confirm = false;
  bool help    = false;
};

void usage(const char* prog) {
  std::printf(
      "手爪固件 RAM 参数读写（掉电恢复默认，不烧录）\n"
      "\n"
      "用法: %s --motor 0|1|2|3 --id N (--get | --value N --confirm) [选项]\n"
      "\n"
      "  --channel NAME   CAN 通道（默认 can0；can0..can3 对应爪 1..4）\n"
      "  --base ID        固件基地址（默认 11）\n"
      "  --group 1..4     参数预设组（默认 1，须与固件实际组一致）\n"
      "  --motor 0        全局参数：id 10=seek_pwm 11=seek静止判定ms\n"
      "                   12=seek超时ms 15=grip静止判定ms 16=grip超时ms\n"
      "  --motor 1..3     单路参数：id 9=startup_ms 7=startup_pwm 等\n"
      "  --get            只读当前值（不发写帧，无需 --confirm）\n"
      "  --value N        写入值（写后自动回读校验）\n"
      "  --confirm        真正发写帧；缺省只打印计划\n",
      prog);
}

Options parseArgs(int argc, char** argv) {
  Options o;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&](const char* name) -> long {
      if (i + 1 >= argc) { std::fprintf(stderr, "%s 缺少数值\n", name); std::exit(2); }
      return std::strtol(argv[++i], nullptr, 10);
    };
    if      (a == "-h" || a == "--help") o.help = true;
    else if (a == "--channel") o.channel = argv[++i];
    else if (a == "--base")    o.base_id = static_cast<int>(next("--base"));
    else if (a == "--group")   o.group   = static_cast<int>(next("--group"));
    else if (a == "--motor")   o.motor   = static_cast<int>(next("--motor"));
    else if (a == "--id")      o.id      = static_cast<int>(next("--id"));
    else if (a == "--value")   o.value   = static_cast<int>(next("--value"));
    else if (a == "--get")     o.get     = true;
    else if (a == "--confirm") o.confirm = true;
    else { std::fprintf(stderr, "未知选项: %s（--help 看用法）\n", a.c_str()); std::exit(2); }
  }
  return o;
}

bool idAllowed(int motor, int id) {
  if (motor == 0)
    return id == 10 || id == 11 || id == 12 || id == 15 || id == 16;
  if (motor >= 1 && motor <= 3)
    return (id >= 1 && id <= 9) || id == 14 || id == 17 || id == 18;
  return false;
}

}  // namespace

int main(int argc, char** argv) {
  const Options o = parseArgs(argc, argv);
  if (o.help) { usage(argv[0]); return 0; }
  if (o.motor < 0 || o.motor > 3 || o.id < 1 || o.id > 18) {
    std::fprintf(stderr, "必须给 --motor 0..3 和 --id 1..18\n");
    usage(argv[0]);
    return 2;
  }
  if (!o.get && o.value < 0) {
    std::fprintf(stderr, "要么 --get（读），要么 --value N（写）\n");
    return 2;
  }
  if (!idAllowed(o.motor, o.id)) {
    std::fprintf(stderr, "通道/ID 配对非法：motor=%d id=%d（全局参数必须 --motor 0，"
                         "单路参数必须 --motor 1..3）\n", o.motor, o.id);
    return 2;
  }

  std::printf("目标: %s base=%d group=%d  channel(motor)=%d  id=%d",
              o.channel.c_str(), o.base_id, o.group, o.motor, o.id);
  if (o.get) std::printf("  [读]\n");
  else       std::printf("  = %d  [写 RAM，掉电恢复]\n", o.value);

  if (!o.get && !o.confirm) {
    std::printf("未加 --confirm：只打印计划，不发帧。\n");
    return 0;
  }

  hands::ClawConfig cfg = hands::ClawConfig::forGroup(o.group);
  cfg.can_channel   = o.channel;
  cfg.base_id       = static_cast<uint16_t>(o.base_id);
  cfg.profile_group = o.group;

  hands::ClawController ctrl(cfg);
  std::string err;
  if (!ctrl.open(&err)) {
    std::fprintf(stderr, "✗ 打不开 %s：%s\n", o.channel.c_str(), err.c_str());
    return 1;
  }

  int rc = 0;
  if (!o.get) {
    if (!ctrl.paramSet(static_cast<uint8_t>(o.id), o.motor,
                       static_cast<int16_t>(o.value), &err)) {
      std::fprintf(stderr, "✗ 写入失败：%s\n", err.c_str());
      rc = 3;
    }
  }
  if (rc == 0) {
    int16_t back = 0;
    if (ctrl.paramGet(static_cast<uint8_t>(o.id), o.motor, &back, &err)) {
      std::printf("回读: %d", back);
      if (!o.get)
        std::printf(" %s", back == o.value ? "（一致 ✓）" : "（★ 不一致，固件可能拒绝）");
      std::printf("\n");
      if (!o.get && back != o.value) rc = 3;
    } else {
      std::fprintf(stderr, "✗ 回读失败：%s\n", err.c_str());
      rc = 3;
    }
  }
  ctrl.close();
  return rc;
}