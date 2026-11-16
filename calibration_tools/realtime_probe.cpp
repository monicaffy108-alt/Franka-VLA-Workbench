// Copyright 2026 The RPent Authors. Apache-2.0.
// Host-only scheduler probe. Never connects to a robot.
#include "realtime_setup.h"
#include <time.h>
#include <algorithm>
#include <array>
#include <iostream>

int main() {
  try {
    std::array<double, 2000> delays{};
    prepare_realtime_memory_and_cpu();
    sched_param params{};
    params.sched_priority = 80;
    if (sched_setscheduler(0, SCHED_FIFO, &params))
      throw std::runtime_error(std::string("SCHED_FIFO: ")+std::strerror(errno));
    timespec wake{};
    clock_gettime(CLOCK_MONOTONIC, &wake);
    for (auto& delay : delays) {
      wake.tv_nsec += 1000000;
      if (wake.tv_nsec >= 1000000000) { ++wake.tv_sec; wake.tv_nsec -= 1000000000; }
      int result;
      do { result = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &wake, nullptr); }
      while (result == EINTR);
      if (result) throw std::runtime_error("clock_nanosleep failed");
      timespec now{};
      clock_gettime(CLOCK_MONOTONIC, &now);
      delay = (now.tv_sec-wake.tv_sec)*1e6 + (now.tv_nsec-wake.tv_nsec)/1000.0;
    }
    // Restore normal scheduling before output or exit-time runtime work.
    params.sched_priority = 0;
    sched_setscheduler(0, SCHED_OTHER, &params);
    std::sort(delays.begin(), delays.end());
    std::cout << "{\"samples\":2000,\"max_lateness_us\":" << delays.back()
              << ",\"p99_lateness_us\":" << delays[1979]
              << ",\"over_500us\":" << std::count_if(delays.begin(), delays.end(), [](double d){return d>500;})
              << ",\"memory_locked\":true}\n";
    return delays.back()>500 ? 1 : 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
