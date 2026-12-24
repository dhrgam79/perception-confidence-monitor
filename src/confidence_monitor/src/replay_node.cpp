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

#include "confidence_monitor/replay_node.hpp"

#include <chrono>
#include <cstdint>
#include <exception>
#include <stdexcept>
#include <string>

#include "confidence_monitor/config.hpp"
#include "confidence_monitor/ros_conversions.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace confidence_monitor
{

namespace
{

// Required parameters with a fixed type; no defaults in code.
template<typename T>
T required(rclcpp::Node & node, const std::string & name)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  try {
    node.declare_parameter<T>(name, descriptor);
    return node.get_parameter(name).get_value<T>();
  } catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException &) {
    throw std::runtime_error(std::string(node.get_name()) + ": parameter " + name + ": missing");
  } catch (const rclcpp::exceptions::InvalidParameterTypeException & e) {
    throw std::runtime_error(
            std::string(node.get_name()) + ": parameter " + name + ": " + e.what());
  }
}

}  // namespace

ReplayNode::ReplayNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("replay_node", options)
{
  const auto scenario_file = required<std::string>(*this, "scenario_file");
  const auto replay_dir = required<std::string>(*this, "replay_dir");
  const auto output_topic = required<std::string>(*this, "output_topic");
  frame_id_ = required<std::string>(*this, "frame_id");
  wait_for_subscriber_ = required<bool>(*this, "wait_for_subscriber");
  for (const auto & item : get_node_parameters_interface()->get_parameter_overrides()) {
    if (!has_parameter(item.first)) {
      throw std::runtime_error(
              std::string(get_name()) + ": parameter " + item.first + ": unknown key");
    }
  }

  try {
    scenario_ = load_scenario(scenario_file);
    frames_ = load_scenario_frames(scenario_, replay_dir);
  } catch (const std::exception & e) {
    throw std::runtime_error(std::string(get_name()) + ": " + e.what());
  }

  // Reliable, so no frame is lost between replay and monitor on one machine.
  publisher_ = create_publisher<vision_msgs::msg::Detection2DArray>(
    output_topic, rclcpp::QoS(10).reliable());
  // The node's clock, so replay follows simulated time when use_sim_time
  // is set.
  timer_ = create_timer(
    std::chrono::nanoseconds(frame_period_ns(scenario_.rate_hz)), [this]() {on_timer();});

  RCLCPP_INFO(
    get_logger(), "scenario %s: %zu frames in %zu segments at %.1f Hz -> %s",
    scenario_.name.c_str(), frames_.size(), scenario_.segments.size(), scenario_.rate_hz,
    output_topic.c_str());
}

void ReplayNode::on_timer()
{
  if (done()) {
    return;
  }
  if (next_ == 0 && wait_for_subscriber_ && publisher_->get_subscription_count() == 0) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "waiting for a subscriber");
    return;
  }
  const ScenarioFrame & f = frames_[next_];
  if (next_ == 0 || f.segment != frames_[next_ - 1].segment) {
    RCLCPP_INFO(
      get_logger(), "step %zu: segment %zu, %s (severity %d), %zu frames",
      f.step, f.segment, f.condition.c_str(), f.severity,
      scenario_.segments[f.segment].frames);
  }
  std_msgs::msg::Header header;
  header.stamp = now();
  header.frame_id = frame_id_;
  publisher_->publish(to_detection_array(f.frame, header));
  ++next_;
  if (done()) {
    RCLCPP_INFO(get_logger(), "scenario %s finished after %zu frames", scenario_.name.c_str(),
      next_);
    timer_->cancel();
  }
}

}  // namespace confidence_monitor

RCLCPP_COMPONENTS_REGISTER_NODE(confidence_monitor::ReplayNode)
