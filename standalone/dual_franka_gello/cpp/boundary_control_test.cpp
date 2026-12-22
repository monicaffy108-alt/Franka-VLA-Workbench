// Copyright 2026 The RPent Authors.
// SPDX-License-Identifier: Apache-2.0
#include "control_core.hpp"
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace dual_franka_gello;

void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

int main(int argc, char** argv) {
  try {
    if (argc != 2) throw std::runtime_error("expected arm config");
    std::ifstream input(argv[1]);
    const auto raw = Json::parse(input);
    const auto config = ControllerConfig::from_json(raw);
    require(config.boundary_margin_rad > 0, "production config must enable boundary braking");
    const auto initial = raw.at("mock_initial_q").get<Joints>();
    unsigned scenarios = 0;
    for (std::size_t joint = 0; joint < 7; ++joint) {
      for (int sign : {-1, 1}) {
        const double limit = sign > 0 ? config.upper[joint] : config.lower[joint];
        const double stop = limit - sign * config.boundary_margin_rad;
        auto q = initial, target = initial;
        q[joint] = stop - sign * 0.4;
        target[joint] = limit;  // GELLO can keep asking for the physical boundary.
        TorqueFollower follower(config, q);
        follower.target(target);
        double peak_speed = 0;
        for (int tick = 0; tick < 2500; ++tick) {
          follower.synchronize(q, Joints{});
          follower.update();
          const double step = sign * (follower.reference()[joint] - q[joint]);
          require(step >= -1e-12 && step <= config.max_velocity[joint] * .001 + 1e-12,
                  "reference jumped or reversed on approach");
          peak_speed = std::max(peak_speed, step / .001);
          q = follower.reference();
          require(sign * (q[joint] - stop) <= 1e-12, "reference crossed the inner stop");
        }
        require(peak_speed > .49 && std::abs(q[joint] - stop) < 1e-9,
                "approach must retain cruise speed and reach inner stop");
        require(std::abs(follower.feedforward_velocity()[joint]) < 1e-10,
                "old outward feedforward survived at inner stop");
        target[joint] = stop - sign * .3;
        follower.target(target);
        follower.update();
        require(sign * (follower.reference()[joint] - q[joint]) < -.00049,
                "inward command was trapped or slowed by the nearby boundary");
        ++scenarios;

        // Starting inside the reserved margin must not reset/jump the reference.
        q[joint] = limit - sign * .01;
        target[joint] = limit;
        TorqueFollower inside(config, q);
        inside.target(target);
        inside.synchronize(q, Joints{});
        inside.update();
        require(sign * (inside.reference()[joint] - q[joint]) < 0 &&
                std::abs(inside.reference()[joint] - q[joint]) <= .0005 + 1e-12,
                "starting inside margin must retreat with ordinary slew bound");
        ++scenarios;
        TorqueFollower paused(config, q);
        paused.hold();
        paused.synchronize(q, Joints{});
        paused.update();
        require(paused.reference() == q && std::abs(paused.torques()[joint]) < 1e-12,
                "stationary HOLD inside margin must not initiate an unsolicited retreat");
        target[joint] = limit - sign * .4;
        paused.target(target, true);
        paused.update();
        require(sign * (paused.reference()[joint] - q[joint]) < -.00019 &&
                std::abs(paused.feedforward_velocity()[joint]) < 1e-12,
                "home must leave margin with original home speed and no feedforward");
        ++scenarios;

        // Stored position error may not defeat the velocity envelope. Exercise
        // this in HOLD as well: freezing a reference is not a braking guarantee.
        q[joint] = stop;
        TorqueFollower loaded(config, q);
        Joints dq{};
        q[joint] = stop - sign * .12;
        dq[joint] = sign * .5;
        loaded.synchronize(q, dq);
        loaded.update();
        require(sign * loaded.torques()[joint] < 0,
                "stored PD error must not push outward above boundary speed envelope");
        ++scenarios;
      }
    }

    // Integrate the actual controller against scalar inertia plants, not a copy
    // of the braking formula. This is regression evidence, not a Panda dynamics
    // or camera-payload certification. Test both edges, all seven gains, and
    // sensor delays with outward speed already at 0.5 rad/s. The .05 inertia
    // plant uses 1 ms: its unchanged kd=20 loop is unstable even in the interior
    // with a constant 4 ms delay (reproduced with boundary adaptation disabled).
    // Larger inertia plants also exercise a constant 4 ms feedback delay.
    for (std::size_t joint = 0; joint < 7; ++joint) {
      for (int sign : {-1, 1}) {
        for (double inertia : {.05, .2, 1.0, 2.0}) {
          for (int delay : {0, inertia == .05 ? 1 : 4}) {
            auto q = initial, target = initial;
            Joints dq{};
            const double limit = sign > 0 ? config.upper[joint] : config.lower[joint];
            q[joint] = limit - sign * .4;
            dq[joint] = sign * .5;
            target[joint] = limit;
            TorqueFollower follower(config, q);
            follower.target(target);
            std::array<Joints, 5> q_history{}, dq_history{};
            q_history.fill(q); dq_history.fill(dq);
            for (int tick = 0; tick < 4000; ++tick) {
              const auto old = (tick + 5 - delay) % 5;
              q_history[tick % 5] = q; dq_history[tick % 5] = dq;
              follower.synchronize(q_history[old], dq_history[old]);
              follower.update();
              const double torque = follower.torques()[joint];
              require(std::isfinite(torque) && std::abs(torque) <= config.max_torque[joint],
                      "braking bypassed torque bound");
              dq[joint] += torque / inertia * .001;
              q[joint] += dq[joint] * .001;
              require(sign * (q[joint] - limit) < 0, "inertia plant crossed physical limit");
            }
            if (std::abs(dq[joint]) >= .01) {
              std::cerr << "unsettled joint=" << joint + 1 << " sign=" << sign
                        << " inertia=" << inertia << " delay_ms=" << delay
                        << " q=" << q[joint] << " dq=" << dq[joint] << '\n';
              throw std::runtime_error("plant did not settle near the boundary");
            }
            ++scenarios;
          }
        }
      }
    }


    // Concrete J7 regression: same initial outward velocity, inertia and target;
    // old reference-only speed limiting overshoots the hard bound, adaptation
    // brakes before it. No kinematic plant clamp can hide an overshoot here.
    for (int sign : {-1, 1}) {
      double max_outward[2]{};
      for (int enabled = 0; enabled < 2; ++enabled) {
        auto cfg = config;
        if (!enabled) cfg.boundary_margin_rad = 0;
        auto q = initial, goal = initial;
        Joints dq{};
        const double limit = sign > 0 ? cfg.upper[6] : cfg.lower[6];
        q[6] = limit - sign * .4;
        dq[6] = sign * .5;
        goal[6] = limit;
        TorqueFollower follower(cfg, q);
        follower.target(goal);
        max_outward[enabled] = -1.0;
        for (int tick = 0; tick < 4000; ++tick) {
          follower.synchronize(q, dq);
          follower.update();
          dq[6] += follower.torques()[6] / .2 * .001;
          q[6] += dq[6] * .001;
          max_outward[enabled] = std::max(max_outward[enabled], sign * (q[6] - limit));
        }
      }
      require(max_outward[0] > 0, "J7 regression fixture did not reproduce the old overshoot");
      require(max_outward[1] < 0, "J7 boundary controller did not prevent the reproduced overshoot");
      std::cout << "J7 direction=" << sign << " old beyond bound=" << max_outward[0]
                << " new beyond bound=" << max_outward[1] << " rad\n";
      ++scenarios;
    }

    for (double margin : {-1.0, 2.0, std::numeric_limits<double>::infinity(),
                          std::numeric_limits<double>::quiet_NaN()}) {
      auto bad = raw;
      bad["control"]["boundary_margin_rad"] = margin;
      bool rejected = false;
      try { ControllerConfig::from_json(bad); } catch (const std::exception&) { rejected = true; }
      require(rejected, "invalid boundary margin accepted");
    }
    std::cout << "Boundary controller: " << scenarios << " approach/reversal/plant cases passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
