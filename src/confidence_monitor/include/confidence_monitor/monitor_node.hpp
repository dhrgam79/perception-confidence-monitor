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

// monitor_node: subscribes to a Detection2DArray topic, runs the core
// Monitor on every message and publishes MonitorState (brief section 6.4,
// milestone 6). A thin adapter: the logic is in the ROS-free core library.

#ifndef CONFIDENCE_MONITOR__MONITOR_NODE_HPP_
#define CONFIDENCE_MONITOR__MONITOR_NODE_HPP_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <set>
#include <string>

#include "confidence_monitor/monitor.hpp"
#include "confidence_monitor_msgs/msg/monitor_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

namespace confidence_monitor
{

/// Settings that only the node has (the rest is MonitorParams).
struct MonitorNodeSettings
{
  std::string input_topic;
  std::string output_topic;
  std::set<std::string> class_filter;
  std::int64_t tick_period_ns{0};
  std::string thresholds_file;
};

class MonitorNode : public rclcpp::Node
{
public:
  /// Reads every parameter (all required, no defaults in code) and throws
  /// std::runtime_error if one is missing, has the wrong type or range, or
  /// if the parameter file sets a parameter this node does not have.
  explicit MonitorNode(const rclcpp::NodeOptions & options);

  const MonitorParams & monitor_params() const noexcept {return monitor_->params();}
  const MonitorNodeSettings & settings() const noexcept {return settings_;}
  /// Messages accepted as frames, rejected as malformed, and MonitorState
  /// messages published, since the node started.
  std::size_t frames_received() const noexcept {return frames_received_;}
  std::size_t rejected() const noexcept {return rejected_;}
  std::size_t published() const noexcept {return published_;}

private:
  void on_detections(const vision_msgs::msg::Detection2DArray & msg);
  void on_tick();
  void publish(const MonitorOutput & output, const std_msgs::msg::Header & header);

  MonitorNodeSettings settings_;
  std::unique_ptr<Monitor> monitor_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr subscription_;
  rclcpp::Publisher<confidence_monitor_msgs::msg::MonitorState>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::size_t frames_received_{0};
  std::size_t rejected_{0};
  std::size_t published_{0};
  std::string last_frame_id_;
  std::optional<std::int64_t> last_publish_ns_;
  std::optional<State> last_published_state_;
};

}  // namespace confidence_monitor

#endif  // CONFIDENCE_MONITOR__MONITOR_NODE_HPP_
