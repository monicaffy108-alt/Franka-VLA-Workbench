// Copyright 2026 The RPent Authors. Apache-2.0.
#pragma once
#include <sys/mman.h>
#include <sched.h>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>

// Call outside the controller callback after loading model and other resources.
inline void prepare_realtime_memory_and_cpu() {
  if (const char* cpu_env = std::getenv("RPENT_CONTROL_CPU")) {
    size_t used = 0;
    const int cpu = std::stoi(cpu_env, &used);
    if (used != std::strlen(cpu_env) || cpu < 0 || cpu >= CPU_SETSIZE)
      throw std::runtime_error("Invalid RPENT_CONTROL_CPU");
    cpu_set_t cpus;
    CPU_ZERO(&cpus);
    CPU_SET(cpu, &cpus);
    if (sched_setaffinity(0, sizeof(cpus), &cpus))
      throw std::runtime_error(std::string("CPU affinity: ")+std::strerror(errno));
  }
  // Native process mappings fit under a much smaller memlock limit than Python.
  if (mlockall(MCL_CURRENT | MCL_FUTURE))
    throw std::runtime_error(std::string("mlockall: ") + std::strerror(errno) +
        "; check memlock limit, worker stack size and malloc arenas");
  volatile char prefault[64*1024];
  for (size_t i=0; i<sizeof(prefault); i+=4096) prefault[i] = 0;
}

// libfranka raises the calling thread to FIFO and leaves it there. Restore
// scheduling and affinity before non-RT work or creating another worker on rearm.
class RealtimeSession {
 public:
  RealtimeSession() {
    policy_ = sched_getscheduler(0);
    if (policy_ < 0 || sched_getparam(0, &priority_) ||
        sched_getaffinity(0, sizeof(affinity_), &affinity_)) {
      throw std::runtime_error("Cannot save thread realtime settings");
    }
    try {
      prepare_realtime_memory_and_cpu();
      locked_ = true;
    } catch (...) {
      sched_setaffinity(0, sizeof(affinity_), &affinity_);
      throw;
    }
  }
  ~RealtimeSession() {
    sched_setscheduler(0, policy_, &priority_);
    sched_setaffinity(0, sizeof(affinity_), &affinity_);
    if (locked_) munlockall();
  }
  RealtimeSession(const RealtimeSession&) = delete;
  RealtimeSession& operator=(const RealtimeSession&) = delete;

 private:
  int policy_{SCHED_OTHER};
  sched_param priority_{};
  cpu_set_t affinity_{};
  bool locked_{false};
};
