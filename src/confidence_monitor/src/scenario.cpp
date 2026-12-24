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


#include "confidence_monitor/scenario.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "confidence_monitor/replay_reader.hpp"

namespace confidence_monitor
{

void validate(const Scenario & scenario)
{
  if (scenario.name.empty()) {
    throw std::invalid_argument("scenario name must not be empty");
  }
  if (!std::isfinite(scenario.rate_hz) || !(scenario.rate_hz > 0.0)) {
    throw std::invalid_argument("scenario rate_hz must be finite and > 0");
  }
  if (scenario.segments.empty()) {
    throw std::invalid_argument("scenario must have at least one segment");
  }
  for (std::size_t i = 0; i < scenario.segments.size(); ++i) {
    const Segment & segment = scenario.segments[i];
    const std::string where = "scenario segment " + std::to_string(i);
    if (segment.condition.empty()) {
      throw std::invalid_argument(where + " has no condition");
    }
    if (segment.frames == 0) {
      throw std::invalid_argument(where + " must have at least 1 frame");
    }
  }
}

int condition_severity(const std::string & condition)
{
  const std::size_t underscore = condition.rfind('_');
  if (underscore == std::string::npos || underscore + 1 == condition.size() ||
    condition.find('/', underscore) != std::string::npos)
  {
    return 0;
  }
  int severity = 0;
  for (std::size_t i = underscore + 1; i < condition.size(); ++i) {
    const char c = condition[i];
    if (c < '0' || c > '9' || severity > 1000) {
      return 0;
    }
    severity = severity * 10 + (c - '0');
  }
  return severity;
}

std::int64_t frame_period_ns(double rate_hz)
{
  if (!std::isfinite(rate_hz) || !(rate_hz > 0.0)) {
    throw std::invalid_argument("rate_hz must be finite and > 0");
  }
  const double period = std::round(1e9 / rate_hz);
  if (!(period >= 1.0) ||
    period > static_cast<double>(std::numeric_limits<std::int64_t>::max() / 2))
  {
    throw std::invalid_argument("rate_hz gives a frame period outside 1 ns .. 146 years");
  }
  return static_cast<std::int64_t>(period);
}

std::vector<ScenarioFrame> expand_scenario(
  const Scenario & scenario,
  const std::map<std::string, std::vector<Frame>> & conditions)
{
  validate(scenario);
  std::vector<ScenarioFrame> out;
  std::size_t step = 0;
  for (std::size_t s = 0; s < scenario.segments.size(); ++s) {
    const Segment & segment = scenario.segments[s];
    const auto found = conditions.find(segment.condition);
    if (found == conditions.end()) {
      throw std::invalid_argument("condition not loaded: " + segment.condition);
    }
    const std::vector<Frame> & frames = found->second;
    if (frames.empty()) {
      throw std::invalid_argument("condition has no frames: " + segment.condition);
    }
    const int severity = condition_severity(segment.condition);
    for (std::size_t i = 0; i < segment.frames; ++i, ++step) {
      ScenarioFrame f;
      f.step = step;
      f.segment = s;
      f.condition = segment.condition;
      f.severity = severity;
      f.frame = frames[step % frames.size()];
      out.push_back(std::move(f));
    }
  }
  return out;
}

std::vector<ScenarioFrame> load_scenario_frames(
  const Scenario & scenario,
  const std::string & replay_dir)
{
  validate(scenario);
  std::map<std::string, std::vector<Frame>> conditions;
  for (const Segment & segment : scenario.segments) {
    if (conditions.count(segment.condition) != 0) {
      continue;
    }
    std::vector<Frame> frames;
    for (ReplayFrame & f : read_replay_condition(replay_dir, segment.condition)) {
      frames.push_back(std::move(f.frame));  // labels and n_gt stay behind
    }
    conditions.emplace(segment.condition, std::move(frames));
  }
  return expand_scenario(scenario, conditions);
}

}  // namespace confidence_monitor
