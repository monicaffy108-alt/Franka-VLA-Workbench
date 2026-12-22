// Copyright 2026 The RPent Authors.
// SPDX-License-Identifier: Apache-2.0
#include "callback_trace.hpp"
#include <stdexcept>

int main() {
  dual_franka_gello::CallbackTrace<3> trace;
  if (trace.size() != 0) throw std::runtime_error("startup must have no fabricated samples");
  for (unsigned i = 1; i <= 8; ++i) {
    dual_franka_gello::CallbackSample sample;
    sample.sequence = i;
    sample.entered_s = i * 0.001;
    sample.robot_time_ms = 100 + i;
    trace.push(sample);
  }
  if (trace.size() != 3 || trace.total() != 8)
    throw std::runtime_error("history must remain bounded with total preserved");
  for (unsigned i = 0; i < 3; ++i) {
    if (trace.at(i).sequence != i + 6 || trace.at(i).robot_time_ms != i + 106)
      throw std::runtime_error("wrapped history must preserve chronological clock pairs");
  }
}
