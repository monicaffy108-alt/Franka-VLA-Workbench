// Copyright 2026 The RPent Authors.
// SPDX-License-Identifier: Apache-2.0
// Compare with the actual local RoboLab implementation, not a copied test oracle.
#include "control_core.hpp"
#include "robolab_motion.hpp"

#include <fstream>
#include <iostream>

int main(int argc, char** argv) {
  try {
    if (argc != 3) throw std::runtime_error("expected upstream and standalone config paths");
    std::ifstream upstream_file(argv[1]), local_file(argv[2]);
    auto raw = pi05::json::parse(upstream_file);
    const auto local_raw = dual_franka_gello::Json::parse(local_file);
    const auto cfg = dual_franka_gello::ControllerConfig::from_json(local_raw);
    // Isolate algorithm parity from deliberately retained tuning differences.
    raw["max_velocity"] = cfg.max_velocity;
    raw["max_acceleration"] = cfg.max_acceleration;
    raw["teleop_joint_kp"] = cfg.kp;
    raw["teleop_velocity_feedforward"] = cfg.velocity_feedforward;
    raw["teleop_reference_lead_limit_rad"] = cfg.max_reference_lead_rad;
    raw["cmd_filter_alpha"] = cfg.target_filter_alpha;
    raw["home_max_velocity"] = .5;
    const pi05::Config upstream_cfg(raw);
    const auto initial = local_raw.at("mock_initial_q").get<pi05::Joints>();
    pi05::RobolabMotion upstream(upstream_cfg, initial);
    dual_franka_gello::TorqueFollower local(cfg, initial);
    for (int tick = 0; tick < 6000; ++tick) {
      auto measured = initial, velocity = pi05::Joints{}, target = initial;
      for (std::size_t j = 0; j < 7; ++j) {
        measured[j] += .015 * std::sin(tick * .002 + j);
        velocity[j] = .03 * std::cos(tick * .002 + j);
        target[j] += .08 * std::sin(tick * .003 + j);
      }
      upstream.synchronize(measured, velocity);
      local.synchronize(measured, velocity);
      if (tick < 1000 || (tick >= 2000 && tick < 3000) ||
          (tick >= 4000 && tick < 5000)) {
        const bool home = tick >= 2000 && tick < 3000;
        upstream.target(target, home);
        local.target(target, home);
      } else if (tick < 5000) {
        upstream.hold();
        local.hold();
      } else {
        upstream.stop();
        local.stop();
      }
      const bool done = local.update();
      // RoboLab torque control uses one reference step per received callback.
      if (upstream.update(tick % 17 == 0 ? .003 : .001) != done ||
          upstream.hold_ready() != local.hold_ready()) {
        throw std::runtime_error("state transition differs at tick " + std::to_string(tick));
      }
      const auto actual = local.torques(), expected = upstream.torques();
      for (std::size_t j = 0; j < 7; ++j) {
        if (std::abs(local.reference()[j] - upstream.position()[j]) > 1e-12 ||
            std::abs(actual[j] - expected[j]) > 1e-10) {
          throw std::runtime_error("reference/torque differs at tick " + std::to_string(tick));
        }
      }
    }
    // The enabled adaptation must leave ordinary interior tracking identical.
    // Explicitly disabled adaptation must also match the source at a boundary.
    auto disabled_cfg = cfg;
    disabled_cfg.boundary_margin_rad = 0.0;
    auto boundary_initial = initial;
    boundary_initial[6] = cfg.upper[6] - .2;
    auto boundary_target = boundary_initial;
    boundary_target[6] = cfg.upper[6];
    pi05::RobolabMotion upstream_edge(upstream_cfg, boundary_initial);
    dual_franka_gello::TorqueFollower local_edge(disabled_cfg, boundary_initial);
    upstream_edge.target(boundary_target);
    local_edge.target(boundary_target);
    for (int tick = 0; tick < 1500; ++tick) {
      auto measured = boundary_initial;
      auto velocity = pi05::Joints{};
      measured[6] = std::min(cfg.upper[6], boundary_initial[6] + tick * .0005);
      velocity[6] = .5;
      upstream_edge.synchronize(measured, velocity);
      local_edge.synchronize(measured, velocity);
      upstream_edge.update();
      local_edge.update();
      for (std::size_t j = 0; j < 7; ++j) {
        if (std::abs(local_edge.reference()[j] - upstream_edge.position()[j]) > 1e-12 ||
            std::abs(local_edge.torques()[j] - upstream_edge.torques()[j]) > 1e-10)
          throw std::runtime_error("disabled boundary adaptation differs from RoboLab");
      }
    }
    std::cout << "RoboLab matched 6000 interior and 1500 disabled-boundary callbacks\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
