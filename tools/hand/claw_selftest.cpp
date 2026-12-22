// =============================================================================
//  claw_selftest.cpp  ——  手爪离线自测合集（子命令分发，完全不需要硬件）
//
//  由原 HANDS/Hands_ctl_NEW/tests/ 下 4 个 selftest_* 程序合并而成：
//    codec  logic  position  sim
//
//  合并方式：每个原文件整体包进各自的具名 namespace，原 main 改名为
//  run_cli()，本文件只做子命令分发。
//
//  用法: ./claw_selftest              跑全部 4 组
//        ./claw_selftest codec        只跑编解码
// =============================================================================
#include <cstdio>
#include <cstring>
#include <string>

namespace {

struct Entry {
  const char* name;
  const char* brief;
  int (*fn)();
};

}  // namespace

// 各合并单元的入口（定义在 tests/hand/*.cpp 内）
namespace claw_selftest_codec {
int run_cli();
}
namespace claw_selftest_logic {
int run_cli();
}
namespace claw_selftest_position {
int run_cli();
}
namespace claw_selftest_sim {
int run_cli();
}

namespace {

const Entry kEntries[] = {
    {"codec", "纯编解码自测：CRC8 / 帧打包解包 / 命令码表", claw_selftest_codec::run_cli},
    {"logic", "位置控制纯逻辑：斜坡 / 堵转看门狗 / 限位", claw_selftest_logic::run_cli},
    {"position", "位置环仿真：闭环响应 / 超调 / 稳态误差", claw_selftest_position::run_cli},
    {"sim", "整机仿真：三路联动 / 状态机 / 日志", claw_selftest_sim::run_cli},
};

constexpr std::size_t kEntryCount = sizeof(kEntries) / sizeof(kEntries[0]);

void printUsage(const char* prog) {
  std::printf("手爪离线自测合集（不需要硬件）—— 用法: %s [子命令]\n\n子命令:\n", prog);
  for (std::size_t i = 0; i < kEntryCount; ++i) {
    std::printf("  %-10s %s\n", kEntries[i].name, kEntries[i].brief);
  }
  std::printf("\n不给子命令 = 依次跑全部 %zu 组。\n", kEntryCount);
}

int runAll() {
  int bad = 0;
  for (std::size_t i = 0; i < kEntryCount; ++i) {
    std::printf("\n======================== %s ========================\n", kEntries[i].name);
    if (kEntries[i].fn() != 0) {
      ++bad;
      std::printf("---- %s 有失败 ----\n", kEntries[i].name);
    }
  }
  std::printf("\n全部自测结束：%zu 组，%d 组失败\n", kEntryCount, bad);
  return bad == 0 ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
  const char* prog = (argc > 0 && argv[0] != nullptr) ? argv[0] : "claw_selftest";
  if (argc < 2) return runAll();
  const std::string sub = argv[1];
  if (sub == "-h" || sub == "--help" || sub == "help") {
    printUsage(prog);
    return 0;
  }
  if (sub == "all") return runAll();
  for (std::size_t i = 0; i < kEntryCount; ++i) {
    if (sub == kEntries[i].name) return kEntries[i].fn();
  }
  std::fprintf(stderr, "未知子命令: %s\n\n", sub.c_str());
  printUsage(prog);
  return 2;
}