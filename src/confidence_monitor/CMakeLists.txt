cmake_minimum_required(VERSION 3.8)
project(confidence_monitor)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(confidence_monitor_msgs REQUIRED)
find_package(ZLIB REQUIRED)

set(PCM_WARNINGS -Wall -Wextra -Wpedantic -Werror)

# Core library: plain C++, no ROS dependency (brief section 4). The ROS nodes
# (milestone 6) and offline_runner (milestone 5) link against it.
add_library(confidence_monitor_core
  src/replay_reader.cpp
  src/signals.cpp
  src/state_machine.cpp
  src/monitor.cpp
)
target_include_directories(confidence_monitor_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(confidence_monitor_core PRIVATE ZLIB::ZLIB)
target_compile_options(confidence_monitor_core PRIVATE ${PCM_WARNINGS})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_skeleton test/test_skeleton.cpp)
  # Warnings as errors on our own targets only, not on vendored gtest.
  target_compile_options(test_skeleton PRIVATE ${PCM_WARNINGS})
  target_link_libraries(test_skeleton ${confidence_monitor_msgs_TARGETS})

  # The core's State and Cause values must equal the MonitorState.msg constants.
  ament_add_gtest(test_message_constants test/test_message_constants.cpp)
  target_compile_options(test_message_constants PRIVATE ${PCM_WARNINGS})
  target_link_libraries(test_message_constants
    ${confidence_monitor_msgs_TARGETS} confidence_monitor_core)

  foreach(name test_rolling_window test_signals test_replay_reader test_replay_data
    test_state_machine test_monitor test_monitor_replay_data)
    ament_add_gtest(${name} test/${name}.cpp)
    target_compile_options(${name} PRIVATE ${PCM_WARNINGS})
    target_link_libraries(${name} confidence_monitor_core)
  endforeach()
  # The reader tests write their own gzip fixtures.
  target_link_libraries(test_replay_reader ZLIB::ZLIB)

  # Committed replay files from milestone 2 (data/replay/ at the repo root).
  get_filename_component(PCM_REPLAY_DATA_DIR
    "${CMAKE_CURRENT_SOURCE_DIR}/../../data/replay" ABSOLUTE)
  foreach(name test_replay_data test_monitor_replay_data)
    target_compile_definitions(${name} PRIVATE
      PCM_REPLAY_DATA_DIR="${PCM_REPLAY_DATA_DIR}")
  endforeach()
endif()

ament_package()
