cmake_minimum_required(VERSION 3.8)
project(confidence_monitor)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(confidence_monitor_msgs REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_skeleton test/test_skeleton.cpp)
  # Warnings as errors on our own targets only, not on vendored gtest.
  target_compile_options(test_skeleton PRIVATE -Wall -Wextra -Wpedantic -Werror)
  target_link_libraries(test_skeleton ${confidence_monitor_msgs_TARGETS})
endif()

ament_package()
