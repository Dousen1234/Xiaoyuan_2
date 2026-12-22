// =============================================================================
//  time_util.cpp  ——  单调时钟与 Ctrl+C 中断标志
// =============================================================================
#include "time_util.h"

#include <ctime>

namespace hands {
namespace {

double monotonic_seconds() {
  timespec ts{};
  ::clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

void on_sigint(int) { g_interrupt = 1; }

}  // namespace

volatile std::sig_atomic_t g_interrupt = 0;

double now_seconds() {
  static const double epoch = monotonic_seconds();
  return monotonic_seconds() - epoch;
}

void install_interrupt_handler() {
  struct sigaction sa{};
  sa.sa_handler = on_sigint;
  sigemptyset(&sa.sa_mask);
  sa.sa_flags = 0;   // ★ 不设 SA_RESTART，让阻塞 read() 返回 EINTR
  ::sigaction(SIGINT, &sa, nullptr);
  ::sigaction(SIGTERM, &sa, nullptr);
}

}  // namespace hands
