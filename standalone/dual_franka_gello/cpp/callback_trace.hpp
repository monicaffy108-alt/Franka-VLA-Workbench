// Copyright 2026 The RPent Authors.
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace dual_franka_gello {

struct CallbackSample {
  double entered_s{}, exited_s{}, robot_period_s{}, success_rate{};
  std::uint64_t robot_time_ms{}, sequence{}, command_sequence{}, pair_sequence{}, hand_sequence{};
  int cpu{-1}, mode{};
  bool hand_hold{};
  std::array<double, 7> q{}, dq{}, target{}, reference{}, reference_velocity{}, feedforward_velocity{}, torque{};
};

// One control-thread writer. Read only after joining that thread. Storage is
// initialized before control starts; push never allocates, locks or performs I/O.
template <std::size_t Capacity>
class CallbackTrace {
 public:
  void push(CallbackSample sample) noexcept {
    samples_[total_ % Capacity] = sample;
    ++total_;
  }
  std::size_t size() const noexcept { return total_ < Capacity ? total_ : Capacity; }
  std::uint64_t total() const noexcept { return total_; }
  const CallbackSample& at(std::size_t index) const noexcept {
    return samples_[(total_ - size() + index) % Capacity];
  }
 private:
  static_assert(Capacity > 0);
  std::array<CallbackSample, Capacity> samples_{};
  std::uint64_t total_{};
};
}  // namespace dual_franka_gello
