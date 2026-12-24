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

// replay_node: plays a scenario from the committed replay CSVs as
// vision_msgs/Detection2DArray at the scenario's frame rate (brief section
// 6.7, milestone 6). It stands in for a live detector node.

#ifndef CONFIDENCE_MONITOR__REPLAY_NODE_HPP_
#define CONFIDENCE_MONITOR__REPLAY_NODE_HPP_

#include <cstddef>
#include <string>
#include <vector>

#include "confidence_monitor/scenario.hpp"
#include "rclcpp/rclcpp.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

namespace confidence_monitor
{

class ReplayNode : public rclcpp::Node
{
public:
  /// Reads every parameter (all required) and loads the whole scenario
  /// before publishing anything; throws std::runtime_error on any problem.
  explicit ReplayNode(const rclcpp::NodeOptions & options);

  const Scenario & scenario() const noexcept {return scenario_;}
  /// Frames published so far.
  std::size_t published() const noexcept {return next_;}
  bool done() const noexcept {return next_ >= frames_.size();}

private:
  void on_timer();

  Scenario scenario_;
  std::vector<ScenarioFrame> frames_;
  std::string frame_id_;
  bool wait_for_subscriber_{true};
  std::size_t next_{0};
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace confidence_monitor

#endif  // CONFIDENCE_MONITOR__REPLAY_NODE_HPP_
