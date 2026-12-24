// Copyright 2026 Dhrgam AL Kafaf
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// replay_node (milestone 6): it publishes the scenario's frames in order,
// one per frame period of simulated time, converted exactly as
// to_detection_array does, and stops at the end of the scenario.

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <fstream>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "confidence_monitor/config.hpp"
#include "confidence_monitor/replay_node.hpp"
#include "confidence_monitor/ros_conversions.hpp"
#include "confidence_monitor/scenario.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"

namespace cm = confidence_monitor;
using vision_msgs::msg::Detection2DArray;

namespace
{

const char kConfigDir[] = PCM_CONFIG_DIR;
const char kReplayDir[] = PCM_REPLAY_DATA_DIR;
constexpr std::int64_t kMs = 1000000;

std::string write_file(const std::string & name, const std::string & text)
{
  const std::string path = testing::TempDir() + "pcm_replay_" + name;
  std::ofstream(path) << text;
  return path;
}

// Two short segments at 10 Hz: 3 clean frames, then 2 noisy ones.
std::string small_scenario()
{
  return write_file(
    "small.yaml",
    "name: small\n"
    "rate_hz: 10.0\n"
    "segments:\n"
    "  - {condition: evaluation/clean, frames: 3}\n"
    "  - {condition: evaluation/gaussian_noise_5, frames: 2}\n");
}

rclcpp::NodeOptions options(const std::vector<std::string> & extra)
{
  std::vector<std::string> args = {
    "--ros-args", "--params-file", std::string(kConfigDir) + "/replay.yaml",
    "-p", std::string("replay_dir:=") + kReplayDir};
  args.insert(args.end(), extra.begin(), extra.end());
  rclcpp::NodeOptions o;
  o.use_global_arguments(false);
  o.arguments(args);
  return o;
}

void expect_node_error(const std::vector<std::string> & extra, const std::string & needle)
{
  try {
    cm::ReplayNode node(options(extra));
    ADD_FAILURE() << "expected an error containing '" << needle << "'";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find(needle), std::string::npos) << e.what();
  }
}

class RosTest : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

}  // namespace

TEST_F(RosTest, BadParametersAreErrors)
{
  const std::string sc = "scenario_file:=" + small_scenario();
  expect_node_error({}, "scenario_file: missing");
  expect_node_error({"-p", sc, "-p", "rate:=5.0"}, "rate: unknown key");
  expect_node_error({"-p", sc, "-p", "wait_for_subscriber:=1"}, "wait_for_subscriber");
  expect_node_error({"-p", "scenario_file:=/nonexistent.yaml"}, "cannot open file");
  const std::string missing_condition = write_file(
    "missing.yaml",
    "name: missing\nrate_hz: 10.0\nsegments:\n  - {condition: evaluation/snow_1, frames: 3}\n");
  expect_node_error({"-p", "scenario_file:=" + missing_condition}, "snow_1");
}

TEST_F(RosTest, PublishesTheScenarioInOrderThenStops)
{
  auto node = std::make_shared<cm::ReplayNode>(
    options({"-p", "scenario_file:=" + small_scenario(), "-p", "use_sim_time:=true"}));
  auto driver = std::make_shared<rclcpp::Node>("pcm_test_replay_driver");
  auto clock_pub = driver->create_publisher<rosgraph_msgs::msg::Clock>(
    "/clock", rclcpp::ClockQoS());
  std::vector<Detection2DArray> received;
  auto sub = driver->create_subscription<Detection2DArray>(
    "/detections", rclcpp::QoS(100).reliable(),
    [&received](const Detection2DArray & msg) {received.push_back(msg);});
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(driver);

  const auto spin_until = [&executor](const std::function<bool()> & done) {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
      while (!done() && std::chrono::steady_clock::now() < deadline) {
        executor.spin_some(std::chrono::milliseconds(10));
      }
      return done();
    };
  ASSERT_TRUE(
    spin_until(
      [&]() {
        return clock_pub->get_subscription_count() > 0 && sub->get_publisher_count() > 0;
      }));

  const cm::Scenario scenario = cm::load_scenario(small_scenario());
  const auto frames = cm::load_scenario_frames(scenario, kReplayDir);
  ASSERT_EQ(frames.size(), 5u);

  // One frame per 100 ms of simulated time; 15 ms past each timer period.
  for (std::size_t k = 0; k < 8; ++k) {
    const std::int64_t t = static_cast<std::int64_t>(k + 1) * 100 * kMs + 15 * kMs;
    rosgraph_msgs::msg::Clock clock;
    clock.clock = rclcpp::Time(t, RCL_ROS_TIME);
    clock_pub->publish(clock);
    ASSERT_TRUE(spin_until([&]() {return node->now().nanoseconds() == t;}));
    const std::size_t want = std::min<std::size_t>(k + 1, frames.size());
    ASSERT_TRUE(spin_until([&]() {return received.size() >= want;})) << "step " << k;
    executor.spin_all(std::chrono::milliseconds(100));
    ASSERT_EQ(received.size(), want) << "step " << k;
    if (k < frames.size()) {
      EXPECT_EQ(rclcpp::Time(received.back().header.stamp).nanoseconds(), t);
    }
  }
  EXPECT_TRUE(node->done());
  EXPECT_EQ(node->published(), 5u);

  for (std::size_t k = 0; k < frames.size(); ++k) {
    Detection2DArray want = cm::to_detection_array(frames[k].frame, received[k].header);
    EXPECT_EQ(received[k].header.frame_id, "camera");
    EXPECT_EQ(received[k], want) << "frame " << k;
  }
  // The noisy segment continues at the scenario's position (DECISIONS 27):
  // step 3 is frame 3 of gaussian_noise_5, not frame 0.
  EXPECT_EQ(frames[3].condition, "evaluation/gaussian_noise_5");
  EXPECT_EQ(frames[3].frame.index, 3u);
}
