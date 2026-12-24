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

#include "confidence_monitor/monitor_node.hpp"

#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "confidence_monitor/config.hpp"
#include "confidence_monitor/ros_conversions.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace confidence_monitor
{

namespace
{

using rclcpp::ParameterType;

// Reads one required parameter. Every parameter is declared without a
// default, so a value missing from the parameter file is an error instead
// of a silent default (brief section 5: no hard-coded parameters).
class ParameterReader
{
public:
  explicit ParameterReader(rclcpp::Node & node)
  : node_(node) {}

  std::int64_t integer(const std::string & name, std::int64_t min_value)
  {
    const rclcpp::ParameterValue value = declare(name);
    if (value.get_type() != ParameterType::PARAMETER_INTEGER) {
      fail(name, "expected an integer");
    }
    const std::int64_t v = value.get<std::int64_t>();
    if (v < min_value) {
      fail(name, "must be at least " + std::to_string(min_value));
    }
    return v;
  }

  // An integer is accepted for a double, as in the YAML loader, so
  // "temperature: 1" means 1.0 for the node and for offline_runner alike.
  double number(const std::string & name)
  {
    const rclcpp::ParameterValue value = declare(name);
    if (value.get_type() == ParameterType::PARAMETER_DOUBLE) {
      return value.get<double>();
    }
    if (value.get_type() == ParameterType::PARAMETER_INTEGER) {
      return static_cast<double>(value.get<std::int64_t>());
    }
    fail(name, "expected a number");
  }

  std::string text(const std::string & name)
  {
    const rclcpp::ParameterValue value = declare(name);
    if (value.get_type() != ParameterType::PARAMETER_STRING) {
      fail(name, "expected a string");
    }
    const std::string v = value.get<std::string>();
    if (v.empty()) {
      fail(name, "must not be empty");
    }
    return v;
  }

  std::vector<std::string> text_list(const std::string & name)
  {
    const rclcpp::ParameterValue value = declare(name);
    if (value.get_type() != ParameterType::PARAMETER_STRING_ARRAY) {
      fail(name, "expected a list of strings (quote numbers, e.g. [\"1\", \"3\"])");
    }
    const std::vector<std::string> v = value.get<std::vector<std::string>>();
    if (v.empty()) {
      fail(name, "must not be empty");
    }
    return v;
  }

private:
  rclcpp::ParameterValue declare(const std::string & name)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    descriptor.dynamic_typing = true;
    const rclcpp::ParameterValue value =
      node_.declare_parameter(name, rclcpp::ParameterValue{}, descriptor);
    if (value.get_type() == ParameterType::PARAMETER_NOT_SET) {
      fail(name, "missing");
    }
    return value;
  }

  [[noreturn]] void fail(const std::string & name, const std::string & what) const
  {
    throw std::runtime_error(
            std::string(node_.get_name()) + ": parameter " + name + ": " + what);
  }

  rclcpp::Node & node_;
};

// Every parameter set for this node must be one the node declared, so a
// typo in the parameter file fails loudly (DECISIONS 26).
void reject_unknown_parameters(rclcpp::Node & node)
{
  const auto & overrides = node.get_node_parameters_interface()->get_parameter_overrides();
  for (const auto & item : overrides) {
    if (!node.has_parameter(item.first)) {
      throw std::runtime_error(
              std::string(node.get_name()) + ": parameter " + item.first + ": unknown key");
    }
  }
}

// Same conversion and limits as load_monitor_params.
std::int64_t ms_to_ns(std::int64_t ms, const std::string & name, const rclcpp::Node & node)
{
  constexpr std::int64_t kMaxMs = std::numeric_limits<std::int64_t>::max() / 1000000;
  if (ms > kMaxMs) {
    throw std::runtime_error(
            std::string(node.get_name()) + ": parameter " + name + ": too large");
  }
  return ms * 1000000;
}

}  // namespace

MonitorNode::MonitorNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("monitor_node", options)
{
  ParameterReader read(*this);
  MonitorParams params{};
  params.window_frames = static_cast<std::size_t>(read.integer("window_frames", 1));
  params.signals.temperature = read.number("temperature");
  params.signals.keep_threshold = read.number("keep_threshold");
  params.signals.min_score = read.number("min_score");
  params.hysteresis.k_up = static_cast<std::size_t>(read.integer("k_up", 1));
  params.hysteresis.k_down = static_cast<std::size_t>(read.integer("k_down", 1));
  params.stale_timeout_ns =
    ms_to_ns(read.integer("stale_timeout_ms", 1), "stale_timeout_ms", *this);

  // The node-only keys of monitor.yaml (config.hpp lists them for the loader).
  settings_.input_topic = read.text("input_topic");
  settings_.output_topic = read.text("output_topic");
  for (const std::string & id : read.text_list("class_filter")) {
    settings_.class_filter.insert(id);
  }
  settings_.tick_period_ns =
    ms_to_ns(read.integer("tick_period_ms", 1), "tick_period_ms", *this);
  // Not in monitor.yaml: the launch file sets it, because the path depends
  // on where the package is installed.
  settings_.thresholds_file = read.text("thresholds_file");
  reject_unknown_parameters(*this);

  params.thresholds = load_thresholds(settings_.thresholds_file);
  try {
    monitor_ = std::make_unique<Monitor>(params);
  } catch (const std::invalid_argument & e) {
    throw std::runtime_error(std::string(get_name()) + ": " + e.what());
  }

  // Input: best effort, as camera and detector streams usually are. A best
  // effort subscription also accepts a reliable publisher (DECISIONS 35).
  subscription_ = create_subscription<vision_msgs::msg::Detection2DArray>(
    settings_.input_topic, rclcpp::SensorDataQoS(),
    [this](const vision_msgs::msg::Detection2DArray & msg) {on_detections(msg);});
  // Output: reliable, so a consumer does not miss a state change.
  publisher_ = create_publisher<confidence_monitor_msgs::msg::MonitorState>(
    settings_.output_topic, rclcpp::QoS(10).reliable());
  // The node's clock, so the timer follows simulated time when
  // use_sim_time is set (the tests rely on this).
  timer_ = create_timer(
    std::chrono::nanoseconds(settings_.tick_period_ns), [this]() {on_tick();});

  RCLCPP_INFO(
    get_logger(), "monitoring %s -> %s, W=%zu, %zu classes, thresholds %s",
    settings_.input_topic.c_str(), settings_.output_topic.c_str(), params.window_frames,
    settings_.class_filter.size(), settings_.thresholds_file.c_str());
}

void MonitorNode::on_detections(const vision_msgs::msg::Detection2DArray & msg)
{
  const InputConversion input =
    from_detection_array(msg, settings_.class_filter, frames_received_);
  if (!input.error.empty()) {
    ++rejected_;
    // Not counted as a frame: if bad input persists, the staleness check
    // takes the monitor to NO_INPUT (DECISIONS 34).
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "message rejected: %s", input.error.c_str());
    return;
  }
  ++frames_received_;
  last_frame_id_ = msg.header.frame_id;
  const MonitorOutput output = monitor_->on_frame(input.frame, now().nanoseconds());
  publish(output, msg.header);
}

void MonitorNode::on_tick()
{
  const std::int64_t now_ns = now().nanoseconds();
  const MonitorOutput output = monitor_->on_tick(now_ns);
  // Publish when the tick changed the state (input went stale), and as a
  // heartbeat when nothing was published for a tick period (DECISIONS 36).
  const bool changed = !last_published_state_ || output.state != *last_published_state_;
  const bool quiet = !last_publish_ns_ || now_ns - *last_publish_ns_ >= settings_.tick_period_ns;
  if (changed || quiet) {
    std_msgs::msg::Header header;
    header.stamp = now();
    header.frame_id = last_frame_id_;
    publish(output, header);
  }
}

void MonitorNode::publish(const MonitorOutput & output, const std_msgs::msg::Header & header)
{
  if (last_published_state_ && output.state != *last_published_state_) {
    RCLCPP_INFO(
      get_logger(), "%s -> %s: %s", to_string(*last_published_state_),
      to_string(output.state), output.reason.c_str());
  }
  publisher_->publish(to_monitor_state(output, header));
  ++published_;
  last_publish_ns_ = now().nanoseconds();
  last_published_state_ = output.state;
}

}  // namespace confidence_monitor

RCLCPP_COMPONENTS_REGISTER_NODE(confidence_monitor::MonitorNode)
