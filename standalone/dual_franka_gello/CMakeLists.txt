cmake_minimum_required(VERSION 3.16)
project(dual_franka_gello LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(DFG_BUILD_ARM_DAEMON "Build the libfranka arm daemon" ON)

find_package(Threads REQUIRED)
find_package(nlohmann_json 3.11 REQUIRED CONFIG)

add_executable(dual_franka_control_core_test cpp/control_core_test.cpp)
target_include_directories(dual_franka_control_core_test PRIVATE cpp)
target_link_libraries(dual_franka_control_core_test PRIVATE nlohmann_json::nlohmann_json Threads::Threads)
target_compile_options(dual_franka_control_core_test PRIVATE -Wall -Wextra -Wpedantic)

if(DFG_BUILD_ARM_DAEMON)
  find_package(Franka 0.9.1 EXACT REQUIRED)
  add_executable(dual_franka_arm_daemon cpp/arm_daemon.cpp)
  target_include_directories(dual_franka_arm_daemon PRIVATE cpp)
  target_link_libraries(dual_franka_arm_daemon PRIVATE
    Franka::Franka nlohmann_json::nlohmann_json Threads::Threads)
  target_compile_options(dual_franka_arm_daemon PRIVATE -Wall -Wextra -Wpedantic)
  add_executable(dual_franka_hand_command_test cpp/hand_command_test.cpp)
  target_link_libraries(dual_franka_hand_command_test PRIVATE
    Franka::Franka nlohmann_json::nlohmann_json Threads::Threads)
  target_compile_options(dual_franka_hand_command_test PRIVATE -Wall -Wextra -Wpedantic)
endif()

enable_testing()
add_test(NAME dual_franka_control_core_test COMMAND dual_franka_control_core_test)

if(DFG_BUILD_ARM_DAEMON)
  add_test(NAME dual_franka_hand_command_test COMMAND dual_franka_hand_command_test)
  set_tests_properties(dual_franka_hand_command_test PROPERTIES TIMEOUT 15)
endif()

# Optional offline differential test; RoboLab remains unnecessary at runtime.
set(DFG_ROBOLAB_SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/robolab-collecting-pipeline"
    CACHE PATH "Local RoboLab reference checkout for differential tests")
if(EXISTS "${DFG_ROBOLAB_SOURCE}/cpp/bridge/robolab_motion.hpp" AND
   EXISTS "${DFG_ROBOLAB_SOURCE}/vendor/cppdeps/ruckig-0.15.3/include/ruckig/ruckig.hpp")
  add_executable(dual_franka_robolab_parity_test cpp/robolab_parity_test.cpp)
  target_include_directories(dual_franka_robolab_parity_test PRIVATE cpp)
  target_include_directories(dual_franka_robolab_parity_test SYSTEM PRIVATE
    "${DFG_ROBOLAB_SOURCE}/cpp/bridge"
    "${DFG_ROBOLAB_SOURCE}/vendor/cppdeps/ruckig-0.15.3/include")
  target_link_libraries(dual_franka_robolab_parity_test PRIVATE nlohmann_json::nlohmann_json)
  target_compile_options(dual_franka_robolab_parity_test PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME dual_franka_robolab_parity_test COMMAND dual_franka_robolab_parity_test
    "${DFG_ROBOLAB_SOURCE}/configs/latency/responsive_recording/bridge.trial.json"
    "${CMAKE_CURRENT_SOURCE_DIR}/config/arm.left.json")
else()
  message(STATUS "Local RoboLab source/dependency unavailable; differential test disabled")
endif()

add_executable(dual_franka_callback_trace_test cpp/callback_trace_test.cpp)
target_compile_options(dual_franka_callback_trace_test PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME dual_franka_callback_trace_test COMMAND dual_franka_callback_trace_test)

add_executable(dual_franka_boundary_control_test cpp/boundary_control_test.cpp)
target_link_libraries(dual_franka_boundary_control_test PRIVATE nlohmann_json::nlohmann_json)
target_compile_options(dual_franka_boundary_control_test PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME dual_franka_boundary_control_test COMMAND dual_franka_boundary_control_test
  "${CMAKE_CURRENT_SOURCE_DIR}/config/arm.left.json")
