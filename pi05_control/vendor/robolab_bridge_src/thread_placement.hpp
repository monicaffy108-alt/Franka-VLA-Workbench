#pragma once
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <time.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <stdexcept>
#include <string>
#include <vector>
#include <iostream>

// Call only after creating non-RT workers: they must not inherit the RT CPU.
// Unset leaves standalone/mock users' existing affinity unchanged.
inline int pin_control_thread_from_env() {
  const char* value = std::getenv("PI05_CONTROL_CPU");
  if (!value) return -1;
  char* end = nullptr;
  errno = 0;
  const long cpu = std::strtol(value, &end, 10);
  if (errno || end == value || *end || cpu < 0 || cpu >= CPU_SETSIZE)
    throw std::runtime_error("PI05_CONTROL_CPU must be a valid CPU index");
  cpu_set_t mask;
  CPU_ZERO(&mask);
  CPU_SET(cpu, &mask);
  const int result = pthread_setaffinity_np(pthread_self(), sizeof(mask), &mask);
  if (result) throw std::runtime_error(std::string("control CPU affinity: ") + std::strerror(result));
  return static_cast<int>(cpu);
}


inline int maximum_fifo_priority() {
  const int priority = sched_get_priority_max(SCHED_FIFO);
  if (priority < 1) throw std::runtime_error("cannot determine maximum FIFO priority");
  return priority;
}

// Set only the calling thread, after non-RT workers have been created.
class ScopedControlPriority {
  int policy_; sched_param param_{};
 public:
  ScopedControlPriority() : policy_(sched_getscheduler(0)) {
    if (policy_ < 0 || sched_getparam(0, &param_))
      throw std::runtime_error("cannot read control scheduling policy");
    sched_param target{}; target.sched_priority = maximum_fifo_priority();
    if (sched_setscheduler(0, SCHED_FIFO, &target))
      throw std::runtime_error(std::string("control maximum SCHED_FIFO priority: ") +
          std::strerror(errno) + "; raise rtprio to 99 or grant CAP_SYS_NICE");
    sched_param actual{};
    if (sched_getscheduler(0) != SCHED_FIFO || sched_getparam(0, &actual) ||
        actual.sched_priority != target.sched_priority) {
      sched_setscheduler(0, policy_, &param_);
      throw std::runtime_error("control maximum FIFO priority verification failed");
    }
  }
  ~ScopedControlPriority() {
    if (sched_setscheduler(0, policy_, &param_))
      std::cerr << "control scheduler restore failed: " << std::strerror(errno) << '\n';
  }
  ScopedControlPriority(const ScopedControlPriority&) = delete;
  ScopedControlPriority& operator=(const ScopedControlPriority&) = delete;
};

struct RealtimePreflightResult {
  double max_lateness_us{0};
  double p99_lateness_us{0};
  std::size_t over_500us{0};
};

inline void lock_control_memory() {
  if (mlockall(MCL_CURRENT | MCL_FUTURE))
    throw std::runtime_error(std::string("control memory lock: ") + std::strerror(errno) +
        "; raise the memlock limit before enabling Franka motion");
  volatile char prefault[64 * 1024];
  for (std::size_t i = 0; i < sizeof(prefault); i += 4096) prefault[i] = 0;
}

// Exercise the selected CPU under FIFO scheduling before opening the 1 kHz
// libfranka control loop. Failure is fail-closed: no robot motion has started.
inline RealtimePreflightResult verify_realtime_wakeup_jitter(
    std::size_t samples = 1000, double maximum_lateness_us = 500.0) {
  if (samples < 100) throw std::runtime_error("realtime preflight requires at least 100 samples");
  const int previous_policy = sched_getscheduler(0);
  sched_param previous_priority{};
  if (previous_policy < 0 || sched_getparam(0, &previous_priority))
    throw std::runtime_error("cannot read control thread scheduling policy");

  std::vector<double> lateness(samples);
  sched_param realtime_priority{};
  realtime_priority.sched_priority = maximum_fifo_priority();
  if (sched_setscheduler(0, SCHED_FIFO, &realtime_priority))
    throw std::runtime_error(std::string("control SCHED_FIFO preflight: ") +
        std::strerror(errno));

  timespec wake{};
  clock_gettime(CLOCK_MONOTONIC, &wake);
  try {
    for (double& value : lateness) {
      wake.tv_nsec += 1000000;
      if (wake.tv_nsec >= 1000000000) { ++wake.tv_sec; wake.tv_nsec -= 1000000000; }
      int result = 0;
      do { result = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &wake, nullptr); }
      while (result == EINTR);
      if (result) throw std::runtime_error(std::string("realtime preflight sleep: ") + std::strerror(result));
      timespec now{};
      clock_gettime(CLOCK_MONOTONIC, &now);
      value = (now.tv_sec - wake.tv_sec) * 1e6 + (now.tv_nsec - wake.tv_nsec) / 1000.0;
    }
  } catch (...) {
    sched_setscheduler(0, previous_policy, &previous_priority);
    throw;
  }
  if (sched_setscheduler(0, previous_policy, &previous_priority))
    throw std::runtime_error("cannot restore control thread scheduling policy");

  std::sort(lateness.begin(), lateness.end());
  RealtimePreflightResult result;
  result.max_lateness_us = lateness.back();
  result.p99_lateness_us = lateness[(lateness.size() * 99) / 100 - 1];
  result.over_500us = static_cast<std::size_t>(
      std::count_if(lateness.begin(), lateness.end(), [](double value) { return value > 500.0; }));
  if (result.max_lateness_us > maximum_lateness_us)
    throw std::runtime_error("realtime preflight exceeded " +
        std::to_string(maximum_lateness_us) + " us: max=" +
        std::to_string(result.max_lateness_us) + " us");
  return result;
}
