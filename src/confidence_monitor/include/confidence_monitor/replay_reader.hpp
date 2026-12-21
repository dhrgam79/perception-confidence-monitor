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

#ifndef CONFIDENCE_MONITOR__REPLAY_READER_HPP_
#define CONFIDENCE_MONITOR__REPLAY_READER_HPP_

#include <stdexcept>
#include <string>
#include <vector>

#include "confidence_monitor/detection.hpp"

namespace confidence_monitor
{

/// Thrown when a replay file cannot be opened or breaks the format in
/// docs/EXPORT.md. The message names the file and, where known, the line.
class ReplayFormatError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

/// Reads one replay condition: the per-detection file and the per-frame file
/// written by tools/export_replay.py. Files may be gzip-compressed or plain.
///
/// Returns one ReplayFrame per row of the frames file, in file order, so
/// images with zero detections still produce a frame. Every row is checked:
/// exact headers, contiguous frame indices, matching image ids, detections
/// grouped by frame in order, scores in [0, 1], well-formed boxes, tp and
/// ignored in {0, 1} and never both 1, and n_det equal to the detections
/// actually read. Any violation throws ReplayFormatError; nothing is skipped.
std::vector<ReplayFrame> read_replay(
  const std::string & detections_path,
  const std::string & frames_path);

/// Convenience for the committed layout: reads
/// {replay_dir}/{condition}.csv.gz and {replay_dir}/{condition}_frames.csv.gz,
/// where condition is e.g. "evaluation/fog_3".
std::vector<ReplayFrame> read_replay_condition(
  const std::string & replay_dir,
  const std::string & condition);

}  // namespace confidence_monitor

#endif  // CONFIDENCE_MONITOR__REPLAY_READER_HPP_
