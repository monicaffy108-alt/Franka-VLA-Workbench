// Copyright 2026 The RPent Authors.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     https://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
// Read-only libfranka state probe: no control, recovery, gripper or setters.
#include <franka/robot.h>
#include <franka/model.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <iostream>
#include <stdexcept>

// Serialize a robot-state array, rejecting values that JSON cannot represent.
template <typename T>
void array_json(const T& values) {
  std::cout << "[";
  for (std::size_t index = 0; index < values.size(); ++index) {
    if (index != 0) {
      std::cout << ",";
    }
    if (!std::isfinite(values[index])) {
      throw std::runtime_error("Robot state contains a non-finite value");
    }
    std::cout << values[index];
  }
  std::cout << "]";
}

// Read one state from the selected robot; stdout is reserved for the JSON record.
int main(int argc, char** argv) {
  if (argc != 2 && !(argc == 3 && std::string(argv[2]) == "--dynamics")) {
    std::cerr << "Usage: read_franka_state ROBOT_IP [--dynamics]\n";
    return 2;
  }
  try {
    franka::Robot robot(argv[1], franka::RealtimeConfig::kIgnore);
    auto state = robot.readOnce();
    const auto now = std::chrono::system_clock::now().time_since_epoch();
    std::cout << std::setprecision(17)
              << "{\"host_time_s\":" << std::chrono::duration<double>(now).count()
              << ",\"robot_time_ms\":" << state.time.toMSec()
              << ",\"robot_mode\":" << static_cast<int>(state.robot_mode)
              << ",\"has_errors\":"
              << (bool(state.current_errors) ? "true" : "false")
              << ",\"O_T_EE\":";
    array_json(state.O_T_EE);
    std::cout << ",\"F_T_EE\":";
    array_json(state.F_T_EE);
    std::cout << ",\"F_T_NE\":";
    array_json(state.F_T_NE);
    std::cout << ",\"EE_T_K\":";
    array_json(state.EE_T_K);
    std::cout << ",\"q\":";
    array_json(state.q);
    std::cout << ",\"dq\":";
    array_json(state.dq);
    std::cout << ",\"tau_J\":";
    array_json(state.tau_J);
    std::cout << ",\"tau_J_d\":";
    array_json(state.tau_J_d);
    std::cout << ",\"tau_ext_hat_filtered\":";
    array_json(state.tau_ext_hat_filtered);
    std::cout << ",\"m_ee\":" << state.m_ee << ",\"m_load\":" << state.m_load
              << ",\"m_total\":" << state.m_total << ",\"F_x_Ctotal\":";
    array_json(state.F_x_Ctotal);
    std::cout << ",\"F_x_Cee\":";
    array_json(state.F_x_Cee);
    std::cout << ",\"F_x_Cload\":";
    array_json(state.F_x_Cload);
    std::cout << ",\"I_ee\":";
    array_json(state.I_ee);
    std::cout << ",\"I_load\":";
    array_json(state.I_load);
    if (argc == 3) {
      const auto model = robot.loadModel();
      std::cout << ",\"gravity\":";
      array_json(model.gravity(state));
      // Evaluate configured-load alternatives without any robot setter or motion.
      // Gravity is affine in payload mass and first moments about the flange.
      const std::array<double, 3> zero_center{{0., 0., 0.}};
      std::cout << ",\"gravity_without_tool\":";
      array_json(model.gravity(state.q, 0., zero_center));
      std::cout << ",\"gravity_unit_mass\":";
      array_json(model.gravity(state.q, 1., zero_center));
      const char* moment_keys[] = {"gravity_unit_moment_x", "gravity_unit_moment_y",
                                   "gravity_unit_moment_z"};
      for (std::size_t axis = 0; axis < 3; ++axis) {
        auto center = zero_center;
        center[axis] = 1.;
        std::cout << ",\"" << moment_keys[axis] << "\":";
        array_json(model.gravity(state.q, 1., center));
      }
      std::cout << ",\"coriolis\":";
      array_json(model.coriolis(state));
      std::cout << ",\"zero_jacobian\":";
      array_json(model.zeroJacobian(franka::Frame::kEndEffector, state));
    }
    std::cout << ",\"control_command_success_rate\":" << state.control_command_success_rate
              << ",\"current_errors\":" << std::string(state.current_errors)
              << ",\"last_motion_errors\":" << std::string(state.last_motion_errors);
    std::cout << "}" << std::endl;
  } catch (const std::exception& error) {
    std::cerr << error.what() << std::endl;
    return 1;
  }
}
