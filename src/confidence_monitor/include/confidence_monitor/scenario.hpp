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


#ifndef CONFIDENCE_MONITOR__SCENARIO_HPP_
#define CONFIDENCE_MONITOR__SCENARIO_HPP_

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "confidence_monitor/detection.hpp"

namespace confidence_monitor
{

/// One stretch of a scenario: `frames` consecutive frames of one replay
/// condition, e.g. "evaluation/fog_3" (brief section 6.7).
struct Segment
{
  std::string condition;
  std::size_t frames{0};
};

/// A scenario file (config/scenarios/*.yaml), already parsed.
struct Scenario
{
  std::string name;
  double rate_hz{0.0};  ///< Frames per second the replay is played at.
  std::vector<Segment> segments;
};

/// Throws std::invalid_argument if the scenario cannot be played: no name,
/// rate not finite and > 0, no segments, a segment with an empty condition
/// or zero frames.
void validate(const Scenario & scenario);

/// Severity of a condition name: the number after its last underscore, or 0
/// when there is none ("evaluation/fog_3" -> 3, "evaluation/clean" -> 0).
int condition_severity(const std::string & condition);

/// Time between frames at rate_hz, rounded to the nearest nanosecond.
/// Throws std::invalid_argument unless the result is at least 1 ns.
std::int64_t frame_period_ns(double rate_hz);

/// One frame of a played scenario. It holds the detector output only: the
/// replay's TP flags and ground-truth counts are not copied, so nothing that
/// runs a scenario can hand them to the monitor (DECISIONS 12).
struct ScenarioFrame
{
  std::size_t step{0};     ///< Position in the scenario, 0-based.
  std::size_t segment{0};  ///< Index into Scenario::segments.
  std::string condition;
  int severity{0};
  Frame frame;             ///< frame.index is the frame's position in its condition.
};

/// Lays the segments end to end. A segment does not restart its condition at
/// frame 0: it takes the frames at the scenario's current position, so a
/// ramp such as clean x200 -> noise_1 x100 shows image 200 next, now with
/// noise, as a camera would, and no image repeats while the scenario is
/// shorter than its conditions. Past a condition's end the position wraps
/// around to its frame 0.
///
/// `conditions` maps each condition name to its frames in replay order.
/// Throws std::invalid_argument if the scenario is invalid, a condition is
/// missing from the map, or a condition has no frames.
std::vector<ScenarioFrame> expand_scenario(
  const Scenario & scenario,
  const std::map<std::string, std::vector<Frame>> & conditions);

/// Reads every condition the scenario uses from replay_dir (the
/// data/replay folder) and expands the scenario. Throws ReplayFormatError
/// on a bad file and std::invalid_argument as expand_scenario does.
std::vector<ScenarioFrame> load_scenario_frames(
  const Scenario & scenario,
  const std::string & replay_dir);

}  // namespace confidence_monitor

#endif  // CONFIDENCE_MONITOR__SCENARIO_HPP_
