cmake_minimum_required(VERSION 3.8)
project(confidence_monitor)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(confidence_monitor_msgs REQUIRED)
find_package(ZLIB REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

set(PCM_WARNINGS -Wall -Wextra -Wpedantic -Werror)

# Core library: plain C++, no ROS dependency (brief section 4). The ROS nodes
# (milestone 6) and offline_runner (milestone 5) link against it.
add_library(confidence_monitor_core
  src/replay_reader.cpp
  src/signals.cpp
  src/state_machine.cpp
  src/monitor.cpp
  src/scenario.cpp
  src/offline_run.cpp
  src/calibration.cpp
)
target_include_directories(confidence_monitor_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(confidence_monitor_core PRIVATE ZLIB::ZLIB)
# Linked into the shared node library below.
set_target_properties(confidence_monitor_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_options(confidence_monitor_core PRIVATE ${PCM_WARNINGS})

# Config file loading (YAML). Kept out of the core so the core needs nothing
# beyond the standard library and zlib.
add_library(confidence_monitor_config src/config.cpp)
target_link_libraries(confidence_monitor_config
  PUBLIC confidence_monitor_core
  PRIVATE yaml-cpp::yaml-cpp)
target_compile_options(confidence_monitor_config PRIVATE ${PCM_WARNINGS})
set_target_properties(confidence_monitor_config PROPERTIES POSITION_INDEPENDENT_CODE ON)

# Runs the core over a scenario without ROS (milestone 5).
add_executable(offline_runner src/offline_runner.cpp)
target_link_libraries(offline_runner confidence_monitor_config)
target_compile_options(offline_runner PRIVATE ${PCM_WARNINGS})

# ROS 2 adapters (milestone 6): message conversions and the two nodes, built
# as components. rclcpp_components_register_node also generates the
# monitor_node and replay_node executables.
add_library(confidence_monitor_ros SHARED
  src/ros_conversions.cpp
  src/monitor_node.cpp
  src/replay_node.cpp
)
target_include_directories(confidence_monitor_ros PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(confidence_monitor_ros PUBLIC
  confidence_monitor_config
  rclcpp::rclcpp
  rclcpp_components::component
  ${std_msgs_TARGETS}
  ${vision_msgs_TARGETS}
  ${confidence_monitor_msgs_TARGETS}
)
target_compile_options(confidence_monitor_ros PRIVATE ${PCM_WARNINGS})
rclcpp_components_register_node(confidence_monitor_ros
  PLUGIN "confidence_monitor::MonitorNode"
  EXECUTABLE monitor_node)
rclcpp_components_register_node(confidence_monitor_ros
  PLUGIN "confidence_monitor::ReplayNode"
  EXECUTABLE replay_node)

# Committed replay files from milestone 2 (data/replay/ at the repo root).
get_filename_component(PCM_REPLAY_DATA_DIR
  "${CMAKE_CURRENT_SOURCE_DIR}/../../data/replay" ABSOLUTE)

# Sets the signal thresholds from clean images and evaluates them on
# held-out images (milestone 7). Reads manifest.json with yaml-cpp.
add_executable(calibrate_baseline src/calibrate_baseline.cpp)
target_link_libraries(calibrate_baseline confidence_monitor_config yaml-cpp::yaml-cpp)
target_compile_options(calibrate_baseline PRIVATE ${PCM_WARNINGS})

# Plays the held-out step streams of milestone 8 for every compared variant.
add_executable(run_step_streams src/run_step_streams.cpp)
target_link_libraries(run_step_streams confidence_monitor_config)
target_compile_options(run_step_streams PRIVATE ${PCM_WARNINGS})

install(TARGETS offline_runner calibrate_baseline run_step_streams
  DESTINATION lib/${PROJECT_NAME})
install(TARGETS confidence_monitor_ros
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
# The replay data goes with the package, so the launch file finds it
# wherever the workspace is (DECISIONS 37).
install(DIRECTORY ${PCM_REPLAY_DATA_DIR}/ DESTINATION share/${PROJECT_NAME}/replay)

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
    test_state_machine test_monitor test_monitor_replay_data test_scenario
    test_offline_run test_calibration)
    ament_add_gtest(${name} test/${name}.cpp)
    target_compile_options(${name} PRIVATE ${PCM_WARNINGS})
    target_link_libraries(${name} confidence_monitor_core)
  endforeach()

  foreach(name test_config test_offline_replay_data)
    ament_add_gtest(${name} test/${name}.cpp)
    target_compile_options(${name} PRIVATE ${PCM_WARNINGS})
    target_link_libraries(${name} confidence_monitor_config)
  endforeach()
  # Recomputes config/baseline.yaml from the replay data (about a minute).
  ament_add_gtest(test_baseline_replay_data test/test_baseline_replay_data.cpp TIMEOUT 600)
  target_compile_options(test_baseline_replay_data PRIVATE ${PCM_WARNINGS})
  target_link_libraries(test_baseline_replay_data confidence_monitor_config yaml-cpp::yaml-cpp)
  get_filename_component(PCM_RESULTS_DIR
    "${CMAKE_CURRENT_SOURCE_DIR}/../../results/calibration" ABSOLUTE)
  target_compile_definitions(test_baseline_replay_data PRIVATE
    PCM_REPLAY_DATA_DIR="${PCM_REPLAY_DATA_DIR}"
    PCM_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config"
    PCM_RESULTS_DIR="${PCM_RESULTS_DIR}")

  # The reader tests write their own gzip fixtures.
  target_link_libraries(test_replay_reader ZLIB::ZLIB)

  foreach(name test_replay_data test_monitor_replay_data test_offline_replay_data)
    target_compile_definitions(${name} PRIVATE
      PCM_REPLAY_DATA_DIR="${PCM_REPLAY_DATA_DIR}")
  endforeach()
  set(PCM_CONFIG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/config")
  foreach(name test_config test_offline_replay_data)
    target_compile_definitions(${name} PRIVATE PCM_CONFIG_DIR="${PCM_CONFIG_DIR}")
  endforeach()

  # ROS adapters (milestone 6). These tests start nodes in-process and drive
  # them with simulated time, so they do not depend on wall-clock timing.
  find_package(rosgraph_msgs REQUIRED)
  # Each node test gets its own ROS domain, so tests run in parallel, or a
  # demo running in the same Codespace, cannot see each other's topics.
  set(PCM_DOMAIN_ID 61)
  foreach(name test_ros_conversions test_monitor_node test_replay_node)
    ament_add_gtest(${name} test/${name}.cpp TIMEOUT 120
      ENV ROS_DOMAIN_ID=${PCM_DOMAIN_ID})
    math(EXPR PCM_DOMAIN_ID "${PCM_DOMAIN_ID} + 1")
    target_compile_options(${name} PRIVATE ${PCM_WARNINGS})
    target_link_libraries(${name} confidence_monitor_ros ${rosgraph_msgs_TARGETS})
    target_compile_definitions(${name} PRIVATE
      PCM_REPLAY_DATA_DIR="${PCM_REPLAY_DATA_DIR}"
      PCM_CONFIG_DIR="${PCM_CONFIG_DIR}")
  endforeach()

  # The built offline_runner, run twice on the committed noise_ramp scenario:
  # the two output files must be byte-identical (brief section 7, step 5).
  ament_add_test(test_offline_runner_twice
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND ${CMAKE_COMMAND}
    -DRUNNER=$<TARGET_FILE:offline_runner>
    -DCONFIG_DIR=${PCM_CONFIG_DIR}
    -DREPLAY_DIR=${PCM_REPLAY_DATA_DIR}
    -DOUT_DIR=${CMAKE_CURRENT_BINARY_DIR}/offline_runner_twice
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/run_offline_runner_twice.cmake)

  # The whole milestone 8 evaluation, rerun: the committed results/evaluation
  # and results/figures must be what the committed code and data give.
  get_filename_component(PCM_REPO_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
  ament_add_test(test_evaluation_reproduces
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    TIMEOUT 300
    COMMAND ${CMAKE_COMMAND}
    -DSCRIPT=${PCM_REPO_DIR}/tools/run_evaluation.sh
    -DBIN_DIR=$<TARGET_FILE_DIR:offline_runner>
    -DRESULTS_DIR=${PCM_REPO_DIR}/results
    -DOUT_DIR=${CMAKE_CURRENT_BINARY_DIR}/evaluation_check
    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/check_evaluation.cmake)
endif()

ament_package()
