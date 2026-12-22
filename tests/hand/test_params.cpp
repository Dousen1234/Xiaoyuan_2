// =============================================================================
//  test_params.cpp  ——  参数管理（模式 8 / PARAM_GET + PARAM_SET）
//
//  用途：
//    show   读 18 个参数 × 3 通道并打印成表，同时校验跨字段约束
//           （min <= max、startup <= max、startup_counts 1..100 等）
//    diff   与一份保存的 CSV 比对，看哪些参数被改过
//    set    改单个参数（需要 --confirm）
//    pwm    把某一路的 maximum + startup 一起抬起来（先 max 后 startup）
//
//  ★ 参数全部只写固件 RAM，掉电恢复默认值。每次上电都要重设。
//  ★ 参数 ID 13（profile group）是只读的，写会回 INVALID。
//
//  用法: ./test_params <show|diff|set|pwm> [选项]
// =============================================================================
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "test_common.h"
namespace claw_test_params {

namespace {

using hands::cli::CommonOptions;

struct Options {
  CommonOptions common;
  std::string   command;          ///< show / diff / set / pwm
  std::string   baseline;         ///< diff 用：基线 CSV
  int           motor   = 2;      ///< set/pwm 用：1..3
  int           param_id = 6;     ///< set 用：1..18
  int           value   = 0;      ///< set 用
  int           pwm     = 600;    ///< pwm 用
  bool          save    = false;  ///< show 后把结果存成基线 CSV（--save PATH）
  std::string   save_path;
};

/// 18 个参数的名称与合法区间。上限为 0 表示「无独立上限，靠跨字段约束」。
struct ParamMeta {
  uint8_t     id;
  const char* name;
  const char* unit;
  int         min_v;
  int         max_v;
};

const ParamMeta kParams[] = {
    {1,  "kp（比例）",              "×10",   0, 500},
    {2,  "ki（积分）",              "×10",   0, 500},
    {3,  "kd（微分）",              "×10",   0, 500},
    {4,  "integral_limit",          "",      0, 700},
    {5,  "minimum PWM",             "‰",     0, 1000},
    {6,  "maximum PWM",             "‰",     1, 1000},
    {7,  "startup PWM",             "‰",     0, 1000},
    {8,  "startup_counts",          "counts",1, 100},
    {9,  "startup_ms",              "ms",    10, 800},
    {10, "global_seek PWM",         "‰",     0, 1000},
    {11, "seek_stall_ms",           "ms",    100, 2000},
    {12, "seek_timeout_ms",         "ms",    2500, 15000},
    {13, "profile_group（只读）",   "",      1, 12},
    {14, "grip PWM",                "‰",     0, 1000},
    {15, "grip_stall_ms",           "ms",    100, 2000},
    {16, "grip_timeout_ms",         "ms",    2500, 15000},
    {17, "seek PWM",                "‰",     0, 1000},
    {18, "hold PWM",                "‰",     0, 1000},
};

const ParamMeta* metaOf(int id) {
  for (const auto& m : kParams)
    if (m.id == id) return &m;
  return nullptr;
}

void usage(const char* prog) {
  std::printf(
      "参数管理（模式 8 / PARAM_GET + PARAM_SET）\n"
      "\n"
      "用法: %s <show|diff|set|pwm> [选项]\n"
      "\n"
      "子命令：\n"
      "  show         读 18 个参数 × 3 通道，打印成表并校验跨字段约束\n"
      "  diff         与基线 CSV 比对，列出被改过的参数\n"
      "  set          改单个参数（需要 --confirm）\n"
      "  pwm          把某一路的 maximum + startup 一起抬起来（需要 --confirm）\n"
      "\n"
      "选项：\n"
      "  -h, --help            显示本帮助\n"
      "      --motor 1|2|3     set/pwm 作用在哪一路（默认 2）\n"
      "      --id N            set 时的参数 ID（1..18，默认 6 = maximum PWM）\n"
      "      --value N         set 时写入的数值\n"
      "      --pwm N           pwm 时的目标占空比（默认 600‰）\n"
      "      --baseline PATH   diff 时的基线 CSV（show --save 产生的）\n"
      "      --save PATH       show 之后把结果另存为 CSV（可作为将来的基线）\n"
      "\n"
      "公共选项：--channel NAME / --base ID / --group 1..4\n"
      "          --confirm / --dry-run\n"
      "\n"
      "★ 参数只写固件 RAM，掉电恢复默认值。每次上电都要重设。\n"
      "★ parameter ID 13（profile group）是只读的，写会回 INVALID。\n"
      "★ maximum 与 startup 的写入顺序不能反：固件要求 startup <= maximum。\n",
      prog);
}

Options parseArgs(int argc, char** argv) {
  Options opt;
  if (argc < 2) throw std::invalid_argument("缺少子命令（show/diff/set/pwm），--help 看用法");
  // 允许 `test_params --help`（不带子命令）直接看帮助
  if (std::string(argv[1]) == "-h" || std::string(argv[1]) == "--help") {
    opt.common.help = true;
    return opt;
  }
  opt.command = argv[1];
  if (opt.command != "show" && opt.command != "diff" && opt.command != "set" &&
      opt.command != "pwm") {
    throw std::invalid_argument("未知子命令: " + opt.command + "（只能是 show/diff/set/pwm）");
  }
  for (int i = 2; i < argc; ++i) {
    const std::string arg = argv[i];
    if (hands::cli::handleCommon(arg, argc, argv, &i, &opt.common)) continue;
    if (arg == "--motor") {
      const long v = hands::cli::parseLong(argv[++i], "--motor");
      if (v < 1 || v > 3) throw std::invalid_argument("--motor 必须 1..3");
      opt.motor = static_cast<int>(v);
    } else if (arg == "--id") {
      const long v = hands::cli::parseLong(argv[++i], "--id");
      if (v < 1 || v > 18) throw std::invalid_argument("--id 必须 1..18");
      opt.param_id = static_cast<int>(v);
    } else if (arg == "--value") {
      opt.value = static_cast<int>(hands::cli::parseLong(argv[++i], "--value"));
    } else if (arg == "--pwm") {
      const long v = hands::cli::parseLong(argv[++i], "--pwm");
      if (v < 1 || v > 1000) throw std::invalid_argument("--pwm 必须 1..1000");
      opt.pwm = static_cast<int>(v);
    } else if (arg == "--baseline") {
      opt.baseline = argv[++i];
    } else if (arg == "--save") {
      opt.save_path = argv[++i];
    } else {
      throw std::invalid_argument("未知选项: " + arg + "（--help 看用法）");
    }
  }
  if (opt.command == "diff" && opt.baseline.empty())
    throw std::invalid_argument("diff 需要 --baseline PATH");
  return opt;
}

void printOptions(const Options& opt) {
  hands::cli::section("执行计划");
  hands::cli::printCommon(opt.common);
  std::printf("  子命令        : %s\n", opt.command.c_str());
  if (opt.command == "set") {
    const ParamMeta* m = metaOf(opt.param_id);
    std::printf("  目标          : M%d  id=%d (%s)  = %d %s\n", opt.motor, opt.param_id,
                m ? m->name : "?", opt.value, m ? m->unit : "");
    if (m && (opt.value < m->min_v || opt.value > m->max_v))
      std::printf("  ⚠ 超出建议区间 %d..%d，固件会拒绝\n", m->min_v, m->max_v);
  } else if (opt.command == "pwm") {
    std::printf("  目标          : M%d  maximum + startup = %d‰\n", opt.motor, opt.pwm);
  } else if (opt.command == "diff") {
    std::printf("  基线          : %s\n", opt.baseline.c_str());
  }
  if (!opt.save_path.empty()) std::printf("  另存          : %s\n", opt.save_path.c_str());
}

int dryRun(const Options& opt) {
  std::printf("\n---------- DRY RUN：以下是将要发送的帧（不打开 CAN 总线）----------\n");
  uint8_t seq = 0;
  if (opt.command == "show" || opt.command == "diff") {
    std::printf("  将发送 18 × 3 = 54 条 PARAM_GET（每个参数每个通道一条）：\n");
    for (const auto& m : kParams) {
      for (int ch = 1; ch <= 3; ++ch) {
        const auto f = hands2can::encode_command(++seq, hands2can::Opcode::ParamGet, m.id, 0,
                                                 static_cast<uint8_t>(ch));
        if (ch == 1) {
          std::printf("  id=%-2d %-22s", m.id, m.name);
        }
        std::printf("  %s", hands2can::to_hex(f.data(), f.size()).c_str());
        if (ch == 3) std::printf("\n");
      }
    }
  } else if (opt.command == "set") {
    const auto f = hands2can::encode_command(++seq, hands2can::Opcode::ParamSet,
                                             static_cast<uint8_t>(opt.param_id),
                                             static_cast<int16_t>(opt.value),
                                             static_cast<uint8_t>(opt.motor));
    std::printf("  ID=0x%03X PARAM_SET id=%d ch=M%d value=%d  %s\n", opt.common.base_id,
                opt.param_id, opt.motor, opt.value,
                hands2can::to_hex(f.data(), f.size()).c_str());
  } else if (opt.command == "pwm") {
    for (int id : {6, 7}) {
      const auto f = hands2can::encode_command(++seq, hands2can::Opcode::ParamSet,
                                               static_cast<uint8_t>(id),
                                               static_cast<int16_t>(opt.pwm),
                                               static_cast<uint8_t>(opt.motor));
      std::printf("  ID=0x%03X PARAM_SET id=%d (%s) ch=M%d value=%d  %s\n",
                  opt.common.base_id, id, id == 6 ? "maximum" : "startup", opt.motor,
                  opt.pwm, hands2can::to_hex(f.data(), f.size()).c_str());
    }
    std::printf("\n  ★ 顺序不能反：固件要求 startup <= maximum。\n");
  }
  return 0;
}

/// 打印一张 18×3 的参数表，并做跨字段校验。
void printTable(const hands::ParamSnapshot& snap, hands::ClawController& ctrl) {
  std::printf("\n%-4s %-24s %-8s %10s %10s %10s\n", "ID", "参数", "单位", "M1", "M2", "M3");
  hands::cli::rule();
  for (const auto& m : kParams) {
    std::printf("%-4d %-24s %-8s", m.id, m.name, m.unit);
    for (int ch = 1; ch <= 3; ++ch) {
      if (!snap.has(m.id, ch)) {
        std::printf(" %10s", "—");
        continue;
      }
      const int v = snap.get(m.id, ch);
      const bool out = (v < m.min_v || v > m.max_v);
      std::printf(" %9d%s", v, out ? "!" : " ");
    }
    std::printf("\n");
  }
  hands::cli::rule();
  std::printf("  「!」= 超出建议区间（固件可能仍接受，但行为不一定符合预期）\n");

  std::string error;
  if (ctrl.paramValidate(snap, &error)) {
    std::printf("  ✓ 跨字段约束全部通过（min<=max、startup<=max、counts/ms 区间）\n");
  } else {
    std::printf("  ✗ 跨字段约束有违反：%s\n", error.c_str());
  }
}

void saveCsv(const hands::ParamSnapshot& snap, const std::string& path) {
  std::FILE* fp = std::fopen(path.c_str(), "w");
  if (!fp) {
    std::fprintf(stderr, "⚠ 写不了 %s\n", path.c_str());
    return;
  }
  std::fprintf(fp, "id,name,unit,m1,m2,m3\n");
  for (const auto& m : kParams) {
    std::fprintf(fp, "%d,%s,%s", m.id, m.name, m.unit);
    for (int ch = 1; ch <= 3; ++ch) {
      if (snap.has(m.id, ch)) std::fprintf(fp, ",%d", snap.get(m.id, ch));
      else std::fprintf(fp, ",NA");
    }
    std::fprintf(fp, "\n");
  }
  std::fclose(fp);
  std::printf("  ✓ 已另存 %s\n", path.c_str());
}

/// 读基线 CSV（只取 id,m1,m2,m3 四列）。
std::map<int, int> loadBaseline(const std::string& path, int channel) {
  std::map<int, int> out;
  std::FILE*         fp = std::fopen(path.c_str(), "r");
  if (!fp) throw std::runtime_error("读不了基线 " + path);
  char line[512];
  bool first = true;
  while (std::fgets(line, sizeof(line), fp)) {
    if (first) { first = false; continue; }
    int  id = 0;
    if (std::sscanf(line, "%d,", &id) != 1) continue;
    // 用逗号数一遍定位第 channel+3 个字段
    int    field = 0;
    char*  p     = line;
    while (*p && field < channel + 3 && *p != '\n') {
      if (*p == ',') ++field;
      ++p;
    }
    if (field < channel + 3) continue;
    if (std::strncmp(p, "NA", 2) == 0) continue;
    out[id] = static_cast<int>(std::strtol(p, nullptr, 10));
  }
  std::fclose(fp);
  return out;
}

int run(const Options& opt) {
  hands::ClawConfig cfg = hands::ClawConfig::forGroup(opt.common.group);
  cfg.can_channel   = opt.common.channel;
  cfg.base_id       = static_cast<uint16_t>(opt.common.base_id);
  cfg.profile_group = opt.common.group;

  hands::ClawController ctrl(cfg);
  std::string error;
  if (!ctrl.open(&error)) {
    std::fprintf(stderr, "✗ 打不开 %s：%s\n", cfg.can_channel.c_str(), error.c_str());
    return 1;
  }

  int rc = 0;
  try {
    if (opt.command == "show" || opt.command == "diff") {
      hands::cli::section("读取全部参数");
      hands::ParamSnapshot snap;
      if (!ctrl.paramSnapshot(&snap, &error)) {
        std::fprintf(stderr, "✗ 读参数失败：%s\n", error.c_str());
        ctrl.close();
        return 3;
      }
      printTable(snap, ctrl);
      if (!opt.save_path.empty()) saveCsv(snap, opt.save_path);

      if (opt.command == "diff") {
        hands::cli::section("与基线比对");
        for (int ch = 1; ch <= 3; ++ch) {
          const auto base = loadBaseline(opt.baseline, ch);
          int        changed = 0;
          for (const auto& kv : base) {
            if (!snap.has(kv.first, ch)) continue;
            if (snap.get(kv.first, ch) == kv.second) continue;
            const ParamMeta* m = metaOf(kv.first);
            std::printf("  M%d  id=%-2d %-24s  %d → %d\n", ch, kv.first,
                        m ? m->name : "?", kv.second, snap.get(kv.first, ch));
            ++changed;
          }
          std::printf("  M%d：%s\n", ch, changed ? "有差异（见上）" : "与基线一致");
        }
      }
    } else if (opt.command == "set") {
      hands::cli::section("写入单个参数");
      const ParamMeta* m = metaOf(opt.param_id);
      if (m && (opt.value < m->min_v || opt.value > m->max_v))
        std::printf("  ⚠ 值 %d 超出建议区间 %d..%d\n", opt.value, m->min_v, m->max_v);
      if (opt.param_id == hands2can::kParamProfileGroup) {
        std::printf("  ⚠ id=13 是只读参数，固件一定会拒绝\n");
      }
      int16_t back = 0;
      if (!ctrl.paramSet(static_cast<uint8_t>(opt.param_id), opt.motor,
                         static_cast<int16_t>(opt.value), &error)) {
        std::fprintf(stderr, "✗ 写入失败：%s\n", error.c_str());
        rc = 3;
      } else {
        std::printf("  ✓ 已写入，回读校验 ... ");
        std::fflush(stdout);
        if (ctrl.paramGet(static_cast<uint8_t>(opt.param_id), opt.motor, &back, &error))
          std::printf("%d %s\n", back, back == opt.value ? "（一致）" : "（★ 不一致）");
        else
          std::printf("读不回来（%s）\n", error.c_str());
      }
    } else if (opt.command == "pwm") {
      hands::cli::section("抬高 PWM 上限");
      if (!ctrl.applyMaxPwm(opt.motor, opt.pwm, &error)) {
        std::fprintf(stderr, "✗ %s\n", error.c_str());
        rc = 3;
      } else {
        int16_t mn = 0, mx = 0, st = 0;
        if (ctrl.paramGet(hands2can::kParamMinPwm, opt.motor, &mn, &error) &&
            ctrl.paramGet(hands2can::kParamMaxPwm, opt.motor, &mx, &error) &&
            ctrl.paramGet(hands2can::kParamStartupPwm, opt.motor, &st, &error)) {
          std::printf("  回读 M%d：minimum=%d‰  maximum=%d‰  startup=%d‰\n",
                      opt.motor, mn, mx, st);
        }
      }
    }
  } catch (const std::exception& exc) {
    std::fprintf(stderr, "✗ %s\n", exc.what());
    rc = 2;
  }

  ctrl.close();
  return rc;
}

}  // namespace

int run_cli(int argc, char** argv) {
  hands::install_interrupt_handler();
  try {
    const Options opt = parseArgs(argc, argv);
    if (opt.common.help) { usage(argv[0]); return 0; }
    printOptions(opt);
    hands::cli::printSafetyFooter();
    if (opt.common.dry_run) return dryRun(opt);
    // show / diff 都是纯读，不需要 --confirm；set / pwm 会改 RAM，需要
    if ((opt.command == "set" || opt.command == "pwm") && !opt.common.confirm) {
      std::printf("\n只打印计划，不发帧。%s 会改固件 RAM，请加 --confirm。\n",
                  opt.command.c_str());
      return 0;
    }
    return run(opt);
  } catch (const std::exception& exc) {
    std::fprintf(stderr, "参数错误：%s\n", exc.what());
    return 64;
  }
}

}  // namespace claw_test_params
