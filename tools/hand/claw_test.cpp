// =============================================================================
//  claw_test.cpp  ——  手爪真机测试合集（子命令分发）
//
//  由原 HANDS/Hands_ctl_NEW/tests/ 下 7 个 test_* 程序合并而成：
//    grip  jog  monitor  params  positionctrl  rotate  seek_open
//
//  合并方式：每个原文件整体包进各自的具名 namespace，原 main 改名为
//  run_cli()，本文件只做子命令分发。所有安全约定（--dry-run / --confirm）
//  与原来完全一致 —— 不加 --confirm 只打印计划、绝不发帧。
//
//  用法: ./claw_test <子命令> [选项]
//        ./claw_test grip --dry-run --group 2 --motors 123
//        ./claw_test rotate --confirm --cycles 3
// =============================================================================
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace {

struct Entry {
  const char* name;
  const char* brief;
  int (*fn)(int, char**);
};

}  // namespace

// 各合并单元的入口（定义在 tests/hand/*.cpp 内）
namespace claw_test_grip {
int run_cli(int argc, char** argv);
}
namespace claw_test_jog {
int run_cli(int argc, char** argv);
}
namespace claw_test_monitor {
int run_cli(int argc, char** argv);
}
namespace claw_test_params {
int run_cli(int argc, char** argv);
}
namespace claw_test_positionctrl {
int run_cli(int argc, char** argv);
}
namespace claw_test_rotate {
int run_cli(int argc, char** argv);
}
namespace claw_test_seek_open {
int run_cli(int argc, char** argv);
}

namespace {

const Entry kEntries[] = {
    {"grip", "模式 6 夹持（PWM 递增 + 堵转保持）", claw_test_grip::run_cli},
    {"jog", "点动（单路短脉冲微调）", claw_test_jog::run_cli},
    {"monitor", "状态监视（只读遥测，不发控制帧）", claw_test_monitor::run_cli},
    {"params", "参数读写（Flash 参数表读写校验）", claw_test_params::run_cli},
    {"positionctrl", "位置闭环联调", claw_test_positionctrl::run_cli},
    {"rotate", "连续旋转（跑合 / 老化）", claw_test_rotate::run_cli},
    {"seek_open", "模式 6 张开定位", claw_test_seek_open::run_cli},
};

constexpr std::size_t kEntryCount = sizeof(kEntries) / sizeof(kEntries[0]);

void printUsage(const char* prog) {
  std::printf("手爪真机测试合集 —— 用法: %s <子命令> [选项]\n\n子命令:\n", prog);
  for (std::size_t i = 0; i < kEntryCount; ++i) {
    std::printf("  %-14s %s\n", kEntries[i].name, kEntries[i].brief);
  }
  std::printf(
      "\n"
      "各子命令沿用原程序的选项，可用 `%s <子命令> --help` 查看。\n"
      "★ 统一安全语义：--dry-run 连总线都不打开；不加 --confirm 只打印计划、绝不发帧。\n"
      "\n"
      "示例:\n"
      "  %s grip --dry-run --group 2 --motors 123\n"
      "  %s rotate --confirm --group 2 --motors 123 --cycles 3 --seconds 2\n",
      prog, prog, prog);
}

}  // namespace

int main(int argc, char** argv) {
  const char* prog = (argc > 0 && argv[0] != nullptr) ? argv[0] : "claw_test";
  if (argc < 2) {
    printUsage(prog);
    return 2;
  }
  const std::string sub = argv[1];
  if (sub == "-h" || sub == "--help" || sub == "help") {
    printUsage(prog);
    return 0;
  }
  for (std::size_t i = 0; i < kEntryCount; ++i) {
    if (sub != kEntries[i].name) continue;
    // 重新拼 argv：把 "<prog> <sub>" 当成子程序的 argv[0]，这样它自己的
    // usage() 打印出来的仍然是一条可以直接复制粘贴运行的完整命令。
    const std::string self = std::string(prog) + " " + sub;
    std::vector<std::string> store;
    store.reserve(static_cast<std::size_t>(argc));
    store.push_back(self);
    for (int k = 2; k < argc; ++k) store.emplace_back(argv[k] == nullptr ? "" : argv[k]);
    std::vector<char*> sub_argv;
    sub_argv.reserve(store.size());
    for (std::string& s : store) sub_argv.push_back(s.data());
    return kEntries[i].fn(static_cast<int>(sub_argv.size()), sub_argv.data());
  }
  std::fprintf(stderr, "未知子命令: %s\n\n", sub.c_str());
  printUsage(prog);
  return 2;
}