cmake_minimum_required(VERSION 3.16)
project(rpent_calibration_reader LANGUAGES CXX)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
find_package(Franka REQUIRED)
add_executable(read_franka_state read_right_state.cpp)
target_compile_features(read_franka_state PRIVATE cxx_std_17)
target_link_libraries(read_franka_state PRIVATE Franka::Franka)
add_executable(realtime_probe realtime_probe.cpp)
target_compile_features(realtime_probe PRIVATE cxx_std_17)


find_path(FREENECT2_INCLUDE_DIR libfreenect2/libfreenect2.hpp
  PATHS "$ENV{HOME}/.local/include" /usr/local/include)
find_library(FREENECT2_LIBRARY freenect2
  PATHS "$ENV{HOME}/.local/lib" /usr/local/lib)
find_package(PNG QUIET)
find_package(Threads QUIET)
if (FREENECT2_INCLUDE_DIR AND FREENECT2_LIBRARY AND PNG_FOUND AND Threads_FOUND)
  add_executable(kinect_camera_service kinect_camera_service.cpp)
  target_compile_features(kinect_camera_service PRIVATE cxx_std_17)
  target_include_directories(kinect_camera_service PRIVATE "${FREENECT2_INCLUDE_DIR}")
  target_link_libraries(kinect_camera_service PRIVATE "${FREENECT2_LIBRARY}" PNG::PNG Threads::Threads)
  set_target_properties(kinect_camera_service PROPERTIES
    BUILD_RPATH "$ENV{HOME}/.local/lib"
  )
else()
  message(STATUS "Skipping kinect_camera_service: libfreenect2, libpng, or threads not found")
endif()
