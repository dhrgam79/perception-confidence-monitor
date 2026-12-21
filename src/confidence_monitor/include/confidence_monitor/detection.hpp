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

#ifndef CONFIDENCE_MONITOR__DETECTION_HPP_
#define CONFIDENCE_MONITOR__DETECTION_HPP_

#include <cstddef>
#include <cstdint>
#include <vector>

namespace confidence_monitor
{

/// Axis-aligned box in original-image pixels (x_min, y_min, x_max, y_max).
struct BoundingBox
{
  double x_min{0.0};
  double y_min{0.0};
  double x_max{0.0};
  double y_max{0.0};
};

/// One detection as a detector publishes it. Plain struct, no ROS types.
struct Detection
{
  std::int64_t class_id{0};  ///< COCO category id.
  double score{0.0};         ///< Raw detector score in [0, 1].
  BoundingBox box{};
};

/// Everything the monitor is allowed to see for one input frame.
struct Frame
{
  std::size_t index{0};      ///< Position in the replay (0-based, contiguous).
  std::int64_t image_id{0};  ///< COCO image id.
  std::vector<Detection> detections;
};

/// Offline ground-truth label for one detection. Never given to the monitor.
struct DetectionLabel
{
  bool tp{false};       ///< Matched a ground-truth object (COCO protocol, IoU 0.5).
  bool ignored{false};  ///< Matched a COCO crowd region: neither TP nor FP.
};

/// A replayed frame: the monitor's input plus the ground truth used only by
/// the offline evaluation. Keeping the two apart means the monitor cannot
/// read a TP flag by accident: it only ever receives `frame`.
struct ReplayFrame
{
  Frame frame;
  std::int64_t n_gt_driving{0};        ///< Ground-truth driving objects in the image.
  std::vector<DetectionLabel> labels;  ///< labels[i] belongs to frame.detections[i].
};

}  // namespace confidence_monitor

#endif  // CONFIDENCE_MONITOR__DETECTION_HPP_
