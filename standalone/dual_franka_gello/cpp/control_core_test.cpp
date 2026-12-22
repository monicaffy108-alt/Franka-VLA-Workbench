#include "control_core.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

using dual_franka_gello::ControllerConfig;
using dual_franka_gello::Joints;
using dual_franka_gello::Json;
using dual_franka_gello::SpscQueue;
using dual_franka_gello::TorqueFollower;

namespace {

void require(bool condition, const char* message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

ControllerConfig config() {
  return ControllerConfig::from_json(Json{{"control",
                                           {{"joint_lower", {-2, -2, -2, -2, -2, -2, -2}},
                                            {"joint_upper", {2, 2, 2, 2, 2, 2, 2}},
                                            {"max_velocity", {.3, .3, .3, .3, .3, .3, .3}},
                                            {"max_acceleration", {1, 1, 1, 1, 1, 1, 1}},
                                            {"kp", {100, 100, 100, 100, 100, 100, 100}},
                                            {"kd", {20, 20, 20, 20, 20, 20, 20}},
                                            {"max_torque", {60, 60, 60, 60, 60, 60, 60}},
                                            {"command_timeout_s", .25},
                                            {"max_reference_lead_rad", .1}}}});
}

}  // namespace

int main() {
  try {
    SpscQueue<int, 4> queue;
    require(queue.push(1) && queue.push(2) && queue.push(3), "queue should accept capacity-1 items");
    require(!queue.push(4), "queue must not overwrite unread data");
    int value = 0;
    require(queue.pop(value) && value == 1, "queue order mismatch");

    const auto cfg = config();
    Joints initial{};
    TorqueFollower follower(cfg, initial);
    follower.synchronize(initial, Joints{});
    follower.hold();
    require(follower.hold_ready(), "stationary hold should be ready");

    Joints target{};
    target[0] = 1.0;
    follower.target(target);
    follower.update();
    require(std::abs(follower.reference()[0] - 0.0003) < 1e-12,
            "reference must advance by the configured one-cycle velocity limit");
    const auto torque = follower.torques();
    require(torque[0] > 0.0 && torque[0] <= 60.0, "torque must track and remain bounded");

    // Zero must disable pursuit clamping, not lock pursuit to measured q.
    auto uncapped_cfg = cfg;
    uncapped_cfg.max_reference_lead_rad = 0.0;
    uncapped_cfg.max_velocity.fill(0.5);
    TorqueFollower uncapped(uncapped_cfg, initial);
    uncapped.target(target);
    for (int cycle = 0; cycle < 400; ++cycle) uncapped.update();
    require(std::abs(uncapped.reference()[0] - 0.2) < 1e-12,
            "disabled lead cap must allow pursuit beyond the old 0.12 rad band");
    TorqueFollower capped(cfg, initial);
    capped.target(target);
    for (int cycle = 0; cycle < 1000; ++cycle) capped.update();
    require(std::abs(capped.reference()[0] - cfg.max_reference_lead_rad) < 1e-12,
            "enabled lead cap must still bound pursuit");

    // Home uses RoboLab's lower reference speed and original damping-only PD.
    auto home_cfg = cfg;
    home_cfg.velocity_feedforward = 1.0;
    TorqueFollower home(home_cfg, initial);
    home.target(target, true);
    home.update();
    require(std::abs(home.reference()[0] - 0.0003) < 1e-12,
            "home must respect the lower configured 0.3 rad/s joint limit");
    require(std::abs(home.torques()[0] - 120.0 * 0.0003) < 1e-12,
            "home must use original PD gain without velocity feedforward");
    auto faster_home_cfg = home_cfg;
    faster_home_cfg.max_velocity.fill(0.7);
    TorqueFollower faster_home(faster_home_cfg, initial);
    faster_home.target(target, true);
    faster_home.update();
    require(std::abs(faster_home.reference()[0] - 0.0005) < 1e-12,
            "home must cap reference advance at 0.5 rad/s even with higher joint limits");
    home.hold();
    const auto held = home.reference();
    home.update();
    require(home.reference() == held, "hold must freeze an unfinished home");
    home.synchronize(held, Joints{});
    home.target(target);
    home.update();
    require(std::abs(home.reference()[0] - held[0] - 0.0003) < 1e-12,
            "teleop must restore its configured speed after home");

    // A held arm can deflect from its reference. Resume must not snap the
    // reference to measured q (which would bypass the one-cycle slew bound).
    follower.hold();
    const auto before_resume = follower.reference();
    Joints deflected = initial;
    deflected[0] = -0.05;
    follower.synchronize(deflected, Joints{});
    follower.target(target);
    require(follower.reference() == before_resume, "resume reset the held reference");
    follower.update();
    require(std::abs(follower.reference()[0] - before_resume[0]) <= 0.0003 + 1e-12,
            "resume bypassed the per-cycle reference step");

    follower.stop();
    require(follower.stopping(), "stop must be irreversible for the control session");
    follower.target(initial);
    require(follower.stopping(), "target must not re-arm a stopped session");
    std::cout << "control_core_test passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
