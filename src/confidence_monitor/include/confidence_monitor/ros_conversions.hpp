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

// Conversions between ROS 2 messages and the core's plain structs (milestone 6).
// The nodes are thin adapters around these functions, so the conversions can
// be tested without a running node.

#ifndef CONFIDENCE_MONITOR__ROS_CONVERSIONS_HPP_
#define CONFIDENCE_MONITOR__ROS_CONVERSIONS_HPP_

#include <cstddef>
#include <set>
#include <string>

#include "confidence_monitor/detection.hpp"
#include "confidence_monitor/monitor.hpp"
#include "confidence_monitor_msgs/msg/monitor_state.hpp"
#include "std_msgs/msg/header.hpp"
#include "vision_msgs/msg/bounding_box2_d.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

namespace confidence_monitor
{

/// xyxy corners (the replay's format) -> center and size (vision_msgs).
vision_msgs::msg::BoundingBox2D to_bounding_box_2d(const BoundingBox & box);

/// center and size (vision_msgs) -> xyxy corners. theta is ignored: the
/// replay has axis-aligned boxes only, and the monitor never reads boxes.
BoundingBox to_xyxy(const vision_msgs::msg::BoundingBox2D & box);

/// One replay frame as a Detection2DArray: one Detection2D per detection, with
/// one hypothesis whose class_id is the COCO id as a decimal string and whose
/// score is the raw detector score.
vision_msgs::msg::Detection2DArray to_detection_array(
  const Frame & frame, const std_msgs::msg::Header & header);

/// Result of converting one input message.
struct InputConversion
{
  Frame frame;                 ///< Detections that passed the class filter.
  std::size_t n_filtered{0};   ///< Detections dropped by the class filter.
  std::string error;           ///< Non-empty: the message is malformed; use none of it.
};

/// Detection2DArray -> core Frame (DECISIONS 33). For each detection the
/// hypothesis with the highest score is used (the first one on a tie). The
/// message is rejected as a whole if a detection has no hypothesis or any
/// hypothesis has a score that is not a finite value in [0, 1]. Detections
/// whose class_id is not in class_filter are dropped. class_id is stored in
/// Detection::class_id when it is a decimal integer and as -1 otherwise; the
/// core never reads it. frame.index is left at frame_index; image_id is 0,
/// because the message does not carry it.
InputConversion from_detection_array(
  const vision_msgs::msg::Detection2DArray & msg,
  const std::set<std::string> & class_filter,
  std::size_t frame_index);

/// Core output -> MonitorState. An empty signal (S1 or S3 with nothing to
/// average, or all three before the first frame) is published as NaN.
/// frames_in_state saturates at the uint32 maximum.
confidence_monitor_msgs::msg::MonitorState to_monitor_state(
  const MonitorOutput & output, const std_msgs::msg::Header & header);

}  // namespace confidence_monitor

#endif  // CONFIDENCE_MONITOR__ROS_CONVERSIONS_HPP_
