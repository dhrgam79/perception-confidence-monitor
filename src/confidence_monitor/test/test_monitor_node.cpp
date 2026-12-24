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

// monitor_node (milestone 6): parameters from config/monitor.yaml, the
// errors for bad parameters, and the node's output on the noise_ramp
// scenario compared message by message with the core run directly. The node
// runs in-process on simulated time that the test advances, so nothing here
// depends on wall-clock timing; wall time only bounds how long a wait may take.

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <functional>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "confidence_monitor/config.hpp"
#include "confidence_monitor/monitor_node.hpp"
#include "confidence_monitor/ros_conversions.hpp"
#include "confidence_monitor/scenario.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"

namespace cm = confidence_monitor;
using confidence_monitor_msgs::msg::MonitorState;
using vision_msgs::msg::Detection2DArray;

namespace
{

const char kConfigDir[] = PCM_CONFIG_DIR;
const char kReplayDir[] = PCM_REPLAY_DATA_DIR;

std::string config_file(const std::string & name)
{
  return std::string(kConfigDir) + "/" + name;
}

std::string write_file(const std::string & name, const std::string & text)
{
  const std::string path = testing::TempDir() + "pcm_node_" + name;
  std::ofstream(path) << text;
  return path;
}

// Bands that nothing breaches: the monitor is NOMINAL once the window is full.
std::string open_thresholds()
{
  return write_file(
    "open_thresholds.yaml",
    "thresholds:\n"
    "  mean_kept_confidence: {degraded: {}, unsafe: {}}\n"
    "  kept_detections_per_frame: {degraded: {}, unsafe: {}}\n"
    "  low_confidence_share: {degraded: {}, unsafe: {}}\n");
}

rclcpp::NodeOptions options(const std::vector<std::string> & extra)
{
  std::vector<std::string> args = {"--ros-args", "--params-file", config_file("monitor.yaml")};
  args.insert(args.end(), extra.begin(), extra.end());
  rclcpp::NodeOptions o;
  o.use_global_arguments(false);
  o.arguments(args);
  return o;
}

std::shared_ptr<cm::MonitorNode> make_node(const std::vector<std::string> & extra)
{
  return std::make_shared<cm::MonitorNode>(options(extra));
}

// Expects construction to throw std::runtime_error mentioning `needle`.
void expect_node_error(const std::vector<std::string> & extra, const std::string & needle)
{
  try {
    make_node(extra);
    ADD_FAILURE() << "expected an error containing '" << needle << "'";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find(needle), std::string::npos) << e.what();
  }
}

void expect_band_eq(const cm::Band & a, const cm::Band & b)
{
  EXPECT_EQ(a.low, b.low);
  EXPECT_EQ(a.high, b.high);
}

void expect_bounds_eq(const cm::SignalBounds & a, const cm::SignalBounds & b)
{
  expect_band_eq(a.degraded, b.degraded);
  expect_band_eq(a.unsafe, b.unsafe);
}

// NaN-aware equality for the signal fields.
bool same_value(double a, double b)
{
  return (std::isnan(a) && std::isnan(b)) || a == b;
}

class RosTest : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

// Publishes /clock and detections, and records every MonitorState.
class Harness
{
public:
  explicit Harness(const std::shared_ptr<cm::MonitorNode> & monitor)
  : monitor_(monitor), driver_(std::make_shared<rclcpp::Node>("pcm_test_driver"))
  {
    clock_pub_ = driver_->create_publisher<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::ClockQoS());
    det_pub_ = driver_->create_publisher<Detection2DArray>(
      monitor->settings().input_topic, rclcpp::QoS(10).reliable());
    state_sub_ = driver_->create_subscription<MonitorState>(
      monitor->settings().output_topic, rclcpp::QoS(1000).reliable(),
      [this](const MonitorState & msg) {received.push_back(msg);});
    executor_.add_node(monitor_);
    executor_.add_node(driver_);
    // Discovery: every endpoint matched before the test starts.
    spin_until(
      [this]() {
        return clock_pub_->get_subscription_count() > 0 &&
               det_pub_->get_subscription_count() > 0 && state_sub_->get_publisher_count() > 0;
      }, "discovery");
  }

  // Spins until `done` holds; fails the test after 10 s of wall time.
  bool spin_until(const std::function<bool()> & done, const std::string & what)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!done()) {
      if (std::chrono::steady_clock::now() > deadline) {
        ADD_FAILURE() << "timed out waiting for " << what;
        return false;
      }
      executor_.spin_some(std::chrono::milliseconds(10));
    }
    return true;
  }

  // Sets simulated time, waits until the monitor's clock shows it, then runs
  // whatever that made due (a tick) and waits until its output arrived. After
  // this, nothing more is published until a message is sent or time moves.
  bool set_time(std::int64_t ns)
  {
    rosgraph_msgs::msg::Clock clock;
    clock.clock = rclcpp::Time(ns, RCL_ROS_TIME);
    clock_pub_->publish(clock);
    const bool ok = spin_until(
      [this, ns]() {return monitor_->now().nanoseconds() == ns;},
      "time " + std::to_string(ns));
    executor_.spin_all(std::chrono::milliseconds(100));
    return ok && all_arrived();
  }

  // Publishes one valid message and waits until its MonitorState arrived;
  // afterwards received.back() is that message's output.
  bool send(const Detection2DArray & msg)
  {
    const std::size_t frames = monitor_->frames_received();
    det_pub_->publish(msg);
    return spin_until(
      [this, frames]() {
        return monitor_->frames_received() > frames && received.size() == monitor_->published();
      }, "a state");
  }

  // Publishes a message the monitor must reject, and waits until it did.
  bool send_rejected(const Detection2DArray & msg)
  {
    const std::size_t rejected = monitor_->rejected();
    det_pub_->publish(msg);
    return spin_until([this, rejected]() {return monitor_->rejected() > rejected;}, "rejection");
  }

  bool all_arrived()
  {
    return spin_until(
      [this]() {return received.size() == monitor_->published();}, "published states");
  }

  std::vector<MonitorState> received;

private:
  std::shared_ptr<cm::MonitorNode> monitor_;
  rclcpp::Node::SharedPtr driver_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
  rclcpp::Publisher<Detection2DArray>::SharedPtr det_pub_;
  rclcpp::Subscription<MonitorState>::SharedPtr state_sub_;
};

std_msgs::msg::Header header_at(std::int64_t ns)
{
  std_msgs::msg::Header h;
  h.stamp = rclcpp::Time(ns, RCL_ROS_TIME);
  h.frame_id = "camera";
  return h;
}

Detection2DArray message_at(const cm::Frame & frame, std::int64_t ns)
{
  return cm::to_detection_array(frame, header_at(ns));
}

cm::Frame one_car(double score)
{
  cm::Frame f;
  f.detections.push_back(cm::Detection{3, score, {0.0, 0.0, 10.0, 10.0}});
  return f;
}

constexpr std::int64_t kMs = 1000000;

}  // namespace

// The node and offline_runner read monitor.yaml through different code
// (rclcpp parameters vs yaml-cpp) and must arrive at the same parameters.
TEST_F(RosTest, ParametersMatchTheOfflineLoader)
{
  const auto node = make_node({"-p",
        "thresholds_file:=" + config_file("baseline_provisional.yaml")});
  const cm::MonitorParams a = node->monitor_params();
  const cm::MonitorParams b = cm::load_monitor_params(config_file("monitor.yaml"),
    config_file("baseline_provisional.yaml"));
  EXPECT_EQ(a.window_frames, b.window_frames);
  EXPECT_EQ(a.signals.temperature, b.signals.temperature);
  EXPECT_EQ(a.signals.keep_threshold, b.signals.keep_threshold);
  EXPECT_EQ(a.signals.min_score, b.signals.min_score);
  EXPECT_EQ(a.hysteresis.k_up, b.hysteresis.k_up);
  EXPECT_EQ(a.hysteresis.k_down, b.hysteresis.k_down);
  EXPECT_EQ(a.stale_timeout_ns, b.stale_timeout_ns);
  expect_bounds_eq(a.thresholds.mean_kept_confidence, b.thresholds.mean_kept_confidence);
  expect_bounds_eq(a.thresholds.kept_per_frame, b.thresholds.kept_per_frame);
  expect_bounds_eq(a.thresholds.low_confidence_share, b.thresholds.low_confidence_share);
  // And the values themselves, so a change to the file is a visible change.
  EXPECT_EQ(a.window_frames, 30u);
  EXPECT_EQ(a.hysteresis.k_up, 5u);
  EXPECT_EQ(a.hysteresis.k_down, 30u);
  EXPECT_EQ(a.stale_timeout_ns, 500 * kMs);
}

TEST_F(RosTest, NodeOnlySettingsFromMonitorYaml)
{
  const auto node = make_node({"-p",
        "thresholds_file:=" + config_file("baseline_provisional.yaml")});
  const cm::MonitorNodeSettings & s = node->settings();
  EXPECT_EQ(s.input_topic, "/detections");
  EXPECT_EQ(s.output_topic, "/monitor/state");
  EXPECT_EQ(s.tick_period_ns, 100 * kMs);
  EXPECT_EQ(s.thresholds_file, config_file("baseline_provisional.yaml"));
  // Every node-only key the loader accepts is a parameter of the node.
  for (const char * key : cm::kMonitorNodeOnlyKeys) {
    EXPECT_TRUE(node->has_parameter(key)) << key;
  }
}

// The class filter equals the driving classes the replay was exported with.
TEST_F(RosTest, ClassFilterMatchesTheReplayManifest)
{
  std::ifstream file(std::string(kReplayDir) + "/manifest.json");
  std::stringstream text;
  text << file.rdbuf();
  const std::string json = text.str();
  const std::size_t key = json.find("\"driving_class_ids\"");
  ASSERT_NE(key, std::string::npos);
  const std::size_t open = json.find('[', key);
  const std::size_t close = json.find(']', open);
  std::stringstream list(json.substr(open + 1, close - open - 1));
  std::set<std::string> ids;
  for (std::string item; std::getline(list, item, ','); ) {
    item.erase(0, item.find_first_not_of(" \n\t"));
    item.erase(item.find_last_not_of(" \n\t") + 1);
    ids.insert(item);
  }
  ASSERT_EQ(ids.size(), 8u);
  const auto node = make_node({"-p",
        "thresholds_file:=" + config_file("baseline_provisional.yaml")});
  EXPECT_EQ(node->settings().class_filter, ids);
}

TEST_F(RosTest, BadParametersAreErrors)
{
  const std::string th = "thresholds_file:=" + config_file("baseline_provisional.yaml");
  expect_node_error({}, "thresholds_file: missing");
  expect_node_error({"-p", th, "-p", "window_frame:=30"}, "window_frame: unknown key");
  expect_node_error({"-p", th, "-p", "k_up:=0"}, "k_up: must be at least 1");
  expect_node_error({"-p", th, "-p", "k_down:=2.5"}, "k_down: expected an integer");
  expect_node_error({"-p", th, "-p", "temperature:=warm"}, "temperature: expected a number");
  expect_node_error({"-p", th, "-p", "class_filter:=[1,3]"}, "class_filter: expected a list");
  expect_node_error({"-p", th, "-p", "input_topic:=''"}, "input_topic: must not be empty");
  expect_node_error({"-p", th, "-p", "tick_period_ms:=0"}, "tick_period_ms: must be at least 1");
  // Values the core rejects (validate) are errors too.
  expect_node_error({"-p", th, "-p", "keep_threshold:=1.5"}, "keep_threshold");
  expect_node_error({"-p", "thresholds_file:=/nonexistent.yaml"}, "cannot open file");

  // A parameter file without one of the keys.
  const std::string partial = write_file(
    "partial.yaml",
    "monitor_node:\n  ros__parameters:\n    window_frames: 30\n");
  try {
    cm::MonitorNode node(
      rclcpp::NodeOptions().use_global_arguments(false).arguments(
        {"--ros-args", "--params-file", partial, "-p", th}));
    ADD_FAILURE() << "expected an error";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find("temperature: missing"), std::string::npos) << e.what();
  }
}

TEST_F(RosTest, IntegerIsAcceptedForADouble)
{
  const auto node =
    make_node({"-p", "thresholds_file:=" + config_file("baseline_provisional.yaml"), "-p",
        "temperature:=1"});
  EXPECT_EQ(node->monitor_params().signals.temperature, 1.0);
}

// The node publishes exactly what the core computes, on all 700 frames of
// noise_ramp with the provisional thresholds: same state, cause, signals,
// frames in state and reason on every frame, stamped with the input's stamp.
TEST_F(RosTest, NoiseRampMatchesTheCoreFrameByFrame)
{
  // Ticks every 10 s of simulated time: no heartbeat between 100 ms frames.
  auto node = make_node(
    {"-p", "thresholds_file:=" + config_file("baseline_provisional.yaml"), "-p",
      "use_sim_time:=true",
      "-p", "tick_period_ms:=10000"});
  Harness h(node);

  const cm::Scenario scenario = cm::load_scenario(config_file("scenarios/noise_ramp.yaml"));
  const auto frames = cm::load_scenario_frames(scenario, kReplayDir);
  ASSERT_EQ(frames.size(), 700u);
  const std::int64_t period = cm::frame_period_ns(scenario.rate_hz);

  cm::Monitor core(cm::load_monitor_params(config_file("monitor.yaml"),
    config_file("baseline_provisional.yaml")));
  std::size_t n_nominal = 0;
  std::size_t n_degraded_or_worse = 0;
  for (std::size_t k = 0; k < frames.size(); ++k) {
    const std::int64_t t = static_cast<std::int64_t>(k + 1) * period;
    ASSERT_TRUE(h.set_time(t));
    ASSERT_TRUE(h.send(message_at(frames[k].frame, t)));
    ASSERT_EQ(h.received.size(), k + 1) << "an extra message at step " << k;

    const MonitorState want = cm::to_monitor_state(core.on_frame(frames[k].frame, t),
        header_at(t));
    const MonitorState & got = h.received.back();
    ASSERT_EQ(got.state, want.state) << "step " << k;
    ASSERT_EQ(got.cause, want.cause) << "step " << k;
    ASSERT_TRUE(same_value(got.mean_kept_confidence, want.mean_kept_confidence)) << k;
    ASSERT_TRUE(same_value(got.kept_detections_per_frame, want.kept_detections_per_frame)) << k;
    ASSERT_TRUE(same_value(got.low_confidence_share, want.low_confidence_share)) << k;
    ASSERT_EQ(got.window_size, want.window_size);
    ASSERT_EQ(got.frames_in_state, want.frames_in_state) << "step " << k;
    ASSERT_EQ(got.reason, want.reason) << "step " << k;
    ASSERT_EQ(rclcpp::Time(got.header.stamp).nanoseconds(), t);
    ASSERT_EQ(got.header.frame_id, "camera");
    n_nominal += got.state == MonitorState::NOMINAL;
    n_degraded_or_worse += got.state >= MonitorState::DEGRADED;
  }
  // The run exercises more than one state.
  EXPECT_GT(n_nominal, 0u);
  EXPECT_GT(n_degraded_or_worse, 0u);
}

// Warm-up, heartbeat, staleness, a rejected message and the restart after it.
TEST_F(RosTest, StalenessHeartbeatAndRejectedInput)
{
  auto node = make_node(
    {"-p", "thresholds_file:=" + open_thresholds(), "-p", "use_sim_time:=true",
      "-p", "window_frames:=3"});
  Harness h(node);
  const auto last = [&h]() {return h.received.back();};

  // Warm-up: NO_INPUT until the third frame, then NOMINAL. Ticks run every
  // 100 ms; the frames come just after each tick.
  for (int k = 1; k <= 3; ++k) {
    const std::int64_t t = k * 100 * kMs + kMs;
    ASSERT_TRUE(h.set_time(t));
    ASSERT_TRUE(h.send(message_at(one_car(0.9), t)));
    EXPECT_EQ(rclcpp::Time(last().header.stamp).nanoseconds(), t);
    if (k < 3) {
      EXPECT_EQ(last().state, MonitorState::NO_INPUT);
      EXPECT_EQ(last().reason, "warming up (" + std::to_string(k) + "/3 frames)");
    }
  }
  EXPECT_EQ(last().state, MonitorState::NOMINAL);
  EXPECT_DOUBLE_EQ(last().kept_detections_per_frame, 1.0);

  // Time moves without crossing a tick (the last one ran at 300 ms):
  // nothing is published. The tick at 400 ms then runs at 402 ms, 101 ms
  // after the last message, and re-publishes NOMINAL as a heartbeat,
  // stamped with the tick's time.
  std::size_t before = h.received.size();
  ASSERT_TRUE(h.set_time(399 * kMs));
  EXPECT_EQ(h.received.size(), before);
  ASSERT_TRUE(h.set_time(402 * kMs));
  ASSERT_EQ(h.received.size(), before + 1);
  EXPECT_EQ(last().state, MonitorState::NOMINAL);
  EXPECT_EQ(rclcpp::Time(last().header.stamp).nanoseconds(), 402 * kMs);
  EXPECT_EQ(last().header.frame_id, "camera");

  // More than stale_timeout (500 ms) after the last frame (301 ms): the
  // tick at 900 ms reports NO_INPUT.
  ASSERT_TRUE(h.set_time(902 * kMs));
  EXPECT_EQ(last().state, MonitorState::NO_INPUT);
  EXPECT_NE(last().reason.find("input stale"), std::string::npos) << last().reason;

  // A malformed message is not a frame: nothing is published for it.
  Detection2DArray bad = message_at(one_car(0.9), 905 * kMs);
  bad.detections[0].results[0].hypothesis.score = 1.5;
  before = h.received.size();
  ASSERT_TRUE(h.send_rejected(bad));
  ASSERT_TRUE(h.all_arrived());
  EXPECT_EQ(h.received.size(), before);
  EXPECT_EQ(node->frames_received(), 3u);

  // Valid input again: the monitor warms up from an empty window.
  ASSERT_TRUE(h.set_time(950 * kMs));
  ASSERT_TRUE(h.send(message_at(one_car(0.9), 950 * kMs)));
  EXPECT_EQ(last().state, MonitorState::NO_INPUT);
  EXPECT_EQ(last().reason, "warming up (1/3 frames)");
}
