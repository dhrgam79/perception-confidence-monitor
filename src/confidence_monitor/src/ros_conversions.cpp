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

#include "confidence_monitor/ros_conversions.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <system_error>

namespace confidence_monitor
{

namespace
{

std::int64_t parse_class_id(const std::string & text)
{
  std::int64_t value = 0;
  const char * end = text.data() + text.size();
  const auto result = std::from_chars(text.data(), end, value);
  if (text.empty() || result.ec != std::errc{} || result.ptr != end) {
    return -1;
  }
  return value;
}

double or_nan(const std::optional<double> & value)
{
  return value ? *value : std::numeric_limits<double>::quiet_NaN();
}

}  // namespace

vision_msgs::msg::BoundingBox2D to_bounding_box_2d(const BoundingBox & box)
{
  vision_msgs::msg::BoundingBox2D out;
  out.center.position.x = 0.5 * (box.x_min + box.x_max);
  out.center.position.y = 0.5 * (box.y_min + box.y_max);
  out.center.theta = 0.0;
  out.size_x = box.x_max - box.x_min;
  out.size_y = box.y_max - box.y_min;
  return out;
}

BoundingBox to_xyxy(const vision_msgs::msg::BoundingBox2D & box)
{
  BoundingBox out;
  out.x_min = box.center.position.x - 0.5 * box.size_x;
  out.y_min = box.center.position.y - 0.5 * box.size_y;
  out.x_max = box.center.position.x + 0.5 * box.size_x;
  out.y_max = box.center.position.y + 0.5 * box.size_y;
  return out;
}

vision_msgs::msg::Detection2DArray to_detection_array(
  const Frame & frame, const std_msgs::msg::Header & header)
{
  vision_msgs::msg::Detection2DArray msg;
  msg.header = header;
  msg.detections.reserve(frame.detections.size());
  for (const Detection & d : frame.detections) {
    vision_msgs::msg::Detection2D det;
    det.header = header;
    det.bbox = to_bounding_box_2d(d.box);
    vision_msgs::msg::ObjectHypothesisWithPose hypothesis;
    hypothesis.hypothesis.class_id = std::to_string(d.class_id);
    hypothesis.hypothesis.score = d.score;
    det.results.push_back(hypothesis);
    msg.detections.push_back(det);
  }
  return msg;
}

InputConversion from_detection_array(
  const vision_msgs::msg::Detection2DArray & msg,
  const std::set<std::string> & class_filter,
  std::size_t frame_index)
{
  InputConversion out;
  out.frame.index = frame_index;
  for (std::size_t i = 0; i < msg.detections.size(); ++i) {
    const auto & results = msg.detections[i].results;
    if (results.empty()) {
      out.error = "detection " + std::to_string(i) + " has no hypothesis";
      out.frame.detections.clear();
      return out;
    }
    std::size_t best = 0;
    for (std::size_t j = 0; j < results.size(); ++j) {
      const double score = results[j].hypothesis.score;
      if (!std::isfinite(score) || score < 0.0 || score > 1.0) {
        out.error = "detection " + std::to_string(i) + " has a score outside [0, 1]";
        out.frame.detections.clear();
        return out;
      }
      if (score > results[best].hypothesis.score) {
        best = j;
      }
    }
    const auto & hypothesis = results[best].hypothesis;
    if (class_filter.count(hypothesis.class_id) == 0) {
      ++out.n_filtered;
      continue;
    }
    Detection d;
    d.class_id = parse_class_id(hypothesis.class_id);
    d.score = hypothesis.score;
    d.box = to_xyxy(msg.detections[i].bbox);
    out.frame.detections.push_back(d);
  }
  return out;
}

confidence_monitor_msgs::msg::MonitorState to_monitor_state(
  const MonitorOutput & output, const std_msgs::msg::Header & header)
{
  confidence_monitor_msgs::msg::MonitorState msg;
  msg.header = header;
  msg.state = static_cast<std::uint8_t>(output.state);
  msg.cause = static_cast<std::uint8_t>(output.cause);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  msg.mean_kept_confidence = output.signals ? or_nan(output.signals->mean_kept_confidence) : nan;
  msg.kept_detections_per_frame = output.signals ? output.signals->kept_per_frame : nan;
  msg.low_confidence_share = output.signals ? or_nan(output.signals->low_confidence_share) : nan;
  constexpr std::size_t kMax = std::numeric_limits<std::uint32_t>::max();
  msg.window_size = static_cast<std::uint32_t>(std::min(output.window_size, kMax));
  msg.frames_in_state = static_cast<std::uint32_t>(std::min(output.frames_in_state, kMax));
  msg.reason = output.reason;
  return msg;
}

}  // namespace confidence_monitor
