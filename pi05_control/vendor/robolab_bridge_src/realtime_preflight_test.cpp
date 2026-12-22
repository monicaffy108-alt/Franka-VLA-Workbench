#include "thread_placement.hpp"

#include <iostream>
#include <stdexcept>

int main() {
  try {
    const int original_policy = sched_getscheduler(0);
    sched_param original_param{}; sched_getparam(0, &original_param);
    {
      ScopedControlPriority priority;
      sched_param current{};
      if (sched_getscheduler(0) != SCHED_FIFO || sched_getparam(0, &current) ||
          current.sched_priority != maximum_fifo_priority()) return 5;
    }
    sched_param restored{};
    if (sched_getscheduler(0) != original_policy || sched_getparam(0, &restored) ||
        restored.sched_priority != original_param.sched_priority) return 6;
    lock_control_memory();
    const auto result = verify_realtime_wakeup_jitter(200, 500.0);
    if (result.max_lateness_us < 0 || result.p99_lateness_us < 0 ||
        result.p99_lateness_us > result.max_lateness_us) {
      return 1;
    }
    bool rejected = false;
    try {
      verify_realtime_wakeup_jitter(99, 500.0);
    } catch (const std::runtime_error&) {
      rejected = true;
    }
    if (!rejected) return 2;

    const int policy_before_rejection = sched_getscheduler(0);
    rejected = false;
    try {
      verify_realtime_wakeup_jitter(100, -1.0);
    } catch (const std::runtime_error&) {
      rejected = true;
    }
    if (!rejected || sched_getscheduler(0) != policy_before_rejection) return 3;

    std::cout << "realtime preflight: max=" << result.max_lateness_us
              << "us p99=" << result.p99_lateness_us << "us\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 4;
  }
}
