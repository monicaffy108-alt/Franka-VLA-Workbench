cmake_minimum_required(VERSION 3.16)
project(rpent_pi05_control LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
option(PI05_WITH_FRANKA "Build the real libfranka backend" ON)
option(PI05_FETCH_DEPS "Fetch pinned Ruckig/JSON dependencies" OFF)

set(PI05_VENDOR_DIR "${CMAKE_CURRENT_SOURCE_DIR}/vendor")
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(BUILD_PYTHON_MODULE OFF CACHE BOOL "" FORCE)
set(BUILD_CLOUD_CLIENT OFF CACHE BOOL "" FORCE)
if(EXISTS "${PI05_VENDOR_DIR}/ruckig-0.15.3/CMakeLists.txt" AND
   EXISTS "${PI05_VENDOR_DIR}/json-3.11.3/CMakeLists.txt")
  add_subdirectory(vendor/ruckig-0.15.3 EXCLUDE_FROM_ALL)
  add_subdirectory(vendor/json-3.11.3 EXCLUDE_FROM_ALL)
elseif(PI05_FETCH_DEPS)
  include(FetchContent)
  FetchContent_Declare(ruckig URL https://codeload.github.com/pantor/ruckig/tar.gz/refs/tags/v0.15.3
    URL_HASH SHA256=949c8b0b3227cf3f71a9750126b2952ba3a7af43e3be85505a853ebd17671166)
  FetchContent_Declare(json URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz)
  FetchContent_MakeAvailable(ruckig json)
else()
  find_package(ruckig 0.15 REQUIRED CONFIG)
  find_package(nlohmann_json 3.11 REQUIRED CONFIG)
endif()
find_package(Threads REQUIRED)

set(PI05_ROBOLAB_SRC "${CMAKE_CURRENT_SOURCE_DIR}/vendor/robolab_bridge_src")
add_executable(robolab_pi05_franka_bridge "${PI05_ROBOLAB_SRC}/bridge.cpp")
target_include_directories(robolab_pi05_franka_bridge PRIVATE "${PI05_ROBOLAB_SRC}")
target_link_libraries(robolab_pi05_franka_bridge PRIVATE
  ruckig::ruckig nlohmann_json::nlohmann_json Threads::Threads)
target_compile_options(robolab_pi05_franka_bridge PRIVATE -Wall -Wextra -Wpedantic)

if(PI05_WITH_FRANKA)
  find_package(Franka REQUIRED)
  set(GRIPPERS_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(GRIPPERS_BUILD_TESTS OFF CACHE BOOL "" FORCE)
  set(GRIPPERS_BUILD_FAKE OFF CACHE BOOL "" FORCE)
  add_subdirectory(vendor/robotiq_grippers/sdk_cpp
    "${CMAKE_CURRENT_BINARY_DIR}/robotiq_sdk")
  target_sources(robolab_pi05_franka_bridge PRIVATE
    "${PI05_ROBOLAB_SRC}/robotiq_gripper.cpp")
  target_link_libraries(robolab_pi05_franka_bridge PRIVATE
    Robotiq::grippers Franka::Franka)
  target_compile_definitions(robolab_pi05_franka_bridge PRIVATE PI05_WITH_FRANKA=1)

  # Standalone gripper ownership for calibration; no libfranka control loop.
  add_executable(pi05_gripper_tool
    "${PI05_ROBOLAB_SRC}/gripper_tool.cpp"
    "${PI05_ROBOLAB_SRC}/robotiq_gripper.cpp")
  target_include_directories(pi05_gripper_tool PRIVATE "${PI05_ROBOLAB_SRC}")
  target_link_libraries(pi05_gripper_tool PRIVATE
    Robotiq::grippers nlohmann_json::nlohmann_json Threads::Threads)

endif()

enable_testing()
add_executable(robolab_bridge_core_test "${PI05_ROBOLAB_SRC}/core_test.cpp")
target_include_directories(robolab_bridge_core_test PRIVATE "${PI05_ROBOLAB_SRC}")
target_link_libraries(robolab_bridge_core_test PRIVATE
  ruckig::ruckig nlohmann_json::nlohmann_json Threads::Threads)
add_test(NAME robolab_bridge_core_test COMMAND robolab_bridge_core_test)
add_executable(robolab_realtime_preflight_test
  "${PI05_ROBOLAB_SRC}/realtime_preflight_test.cpp")
target_include_directories(robolab_realtime_preflight_test PRIVATE "${PI05_ROBOLAB_SRC}")
target_link_libraries(robolab_realtime_preflight_test PRIVATE Threads::Threads)
add_test(NAME robolab_realtime_preflight_test COMMAND robolab_realtime_preflight_test)

# The original RoboLab Cartesian planner runs only outside the RT torque loop.
find_package(Eigen3 REQUIRED)
set(PI05_CARTESIAN_SRC "${CMAKE_CURRENT_SOURCE_DIR}/vendor/robolab_cartesian")
if(NOT PI05_WITH_FRANKA)
  # Publish FK/Jacobian feedback in the mock so Cartesian tasks can round-trip.
  target_sources(robolab_pi05_franka_bridge PRIVATE
    "${PI05_CARTESIAN_SRC}/src/cartesian_control/jacobian_calculator.cpp")
  target_include_directories(robolab_pi05_franka_bridge PRIVATE "${PI05_CARTESIAN_SRC}/include")
  target_link_libraries(robolab_pi05_franka_bridge PRIVATE Eigen3::Eigen)
  target_compile_definitions(robolab_pi05_franka_bridge PRIVATE PI05_MOCK_KINEMATICS=1)
endif()
add_executable(robolab_cartesian_plan
  adapters/cartesian_plan.cpp
  "${PI05_CARTESIAN_SRC}/src/cartesian_control/cartesian_controller.cpp"
  "${PI05_CARTESIAN_SRC}/src/cartesian_control/jacobian_calculator.cpp")
target_include_directories(robolab_cartesian_plan PRIVATE "${PI05_CARTESIAN_SRC}/include")
target_link_libraries(robolab_cartesian_plan PRIVATE Eigen3::Eigen nlohmann_json::nlohmann_json)
target_compile_options(robolab_cartesian_plan PRIVATE -Wall -Wextra -Wpedantic)
add_executable(robolab_cartesian_core_test
  adapters/cartesian_core_test.cpp
  "${PI05_CARTESIAN_SRC}/src/cartesian_control/cartesian_controller.cpp"
  "${PI05_CARTESIAN_SRC}/src/cartesian_control/jacobian_calculator.cpp")
target_include_directories(robolab_cartesian_core_test PRIVATE "${PI05_CARTESIAN_SRC}/include")
target_link_libraries(robolab_cartesian_core_test PRIVATE Eigen3::Eigen)
add_test(NAME robolab_cartesian_core_test COMMAND robolab_cartesian_core_test)

# Deterministic task lifecycle tests: no sockets, hardware, or wall-clock sleeps.
add_executable(robolab_task_executor_test adapters/task_executor_test.cpp)
target_include_directories(robolab_task_executor_test PRIVATE "${PI05_ROBOLAB_SRC}")
target_link_libraries(robolab_task_executor_test PRIVATE ruckig::ruckig nlohmann_json::nlohmann_json)
target_compile_options(robolab_task_executor_test PRIVATE -UNDEBUG)
add_test(NAME robolab_task_executor_test COMMAND robolab_task_executor_test
  "${CMAKE_CURRENT_SOURCE_DIR}/config/bridge.mock.json")

# Capability inspection must exit before opening sockets or hardware.
add_test(NAME robolab_bridge_capabilities
  COMMAND robolab_pi05_franka_bridge --capabilities)
set_tests_properties(robolab_bridge_capabilities PROPERTIES
  PASS_REGULAR_EXPRESSION "\"task_control_version\":1" TIMEOUT 5)

add_executable(robolab_network_priority_test adapters/network_priority_test.cpp)
target_include_directories(robolab_network_priority_test PRIVATE "${PI05_ROBOLAB_SRC}")
target_link_libraries(robolab_network_priority_test PRIVATE Threads::Threads)
target_compile_options(robolab_network_priority_test PRIVATE -UNDEBUG -Wall -Wextra -Wpedantic)
add_test(NAME robolab_network_priority_test COMMAND robolab_network_priority_test)
