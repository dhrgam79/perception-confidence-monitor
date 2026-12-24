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


#include "confidence_monitor/config.hpp"

#include <yaml-cpp/yaml.h>

#include <cstdint>
#include <iterator>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace confidence_monitor
{

namespace
{

// Wraps a YAML node with the file name and key path, so every error says
// exactly where it is.
struct Node
{
  YAML::Node yaml;
  std::string file;
  std::string path;  // e.g. "thresholds.kept_detections_per_frame.unsafe"

  [[noreturn]] void fail(const std::string & what) const
  {
    throw ConfigError(file + ": " + (path.empty() ? "top level" : path) + ": " + what);
  }

  void require_map() const
  {
    if (!yaml.IsMap()) {
      fail("expected a map");
    }
  }

  // Every key of this map must be in `allowed`.
  void only_keys(const std::set<std::string> & allowed) const
  {
    require_map();
    for (const auto & item : yaml) {
      const std::string key = item.first.as<std::string>();
      if (allowed.count(key) == 0) {
        Node{item.second, file, join(key)}.fail("unknown key");
      }
    }
  }

  std::string join(const std::string & key) const
  {
    return path.empty() ? key : path + "." + key;
  }

  std::optional<Node> optional_child(const std::string & key) const
  {
    require_map();
    const YAML::Node child = yaml[key];
    if (!child) {
      return std::nullopt;
    }
    return Node{child, file, join(key)};
  }

  Node child(const std::string & key) const
  {
    std::optional<Node> c = optional_child(key);
    if (!c) {
      Node{YAML::Node(), file, join(key)}.fail("missing");
    }
    return *c;
  }

  double as_double() const
  {
    if (!yaml.IsScalar()) {
      fail("expected a number");
    }
    try {
      return yaml.as<double>();
    } catch (const YAML::Exception &) {
      fail("expected a number, got '" + yaml.Scalar() + "'");
    }
  }

  // Integers are read as signed 64-bit, so "-5" is rejected instead of
  // wrapping around to a huge unsigned value, and "5.5" is rejected.
  std::int64_t as_int(std::int64_t min_value) const
  {
    if (!yaml.IsScalar()) {
      fail("expected an integer");
    }
    std::int64_t value = 0;
    try {
      value = yaml.as<std::int64_t>();
    } catch (const YAML::Exception &) {
      fail("expected an integer, got '" + yaml.Scalar() + "'");
    }
    if (value < min_value) {
      fail("must be at least " + std::to_string(min_value));
    }
    return value;
  }

  std::string as_string() const
  {
    if (!yaml.IsScalar()) {
      fail("expected a string");
    }
    return yaml.Scalar();
  }
};

Node load_file(const std::string & path)
{
  try {
    return Node{YAML::LoadFile(path), path, ""};
  } catch (const YAML::BadFile &) {
    throw ConfigError(path + ": cannot open file");
  } catch (const YAML::Exception & e) {
    throw ConfigError(path + ": not valid YAML: " + e.what());
  }
}

Band read_band(const Node & node)
{
  node.only_keys({"low", "high"});
  Band band;
  if (const auto low = node.optional_child("low")) {
    band.low = low->as_double();
  }
  if (const auto high = node.optional_child("high")) {
    band.high = high->as_double();
  }
  return band;
}

SignalBounds read_bounds(const Node & node)
{
  node.only_keys({"degraded", "unsafe"});
  SignalBounds bounds;
  bounds.degraded = read_band(node.child("degraded"));
  bounds.unsafe = read_band(node.child("unsafe"));
  return bounds;
}

// Converts a validation error into a ConfigError that names the file.
template<typename T>
void validate_in(const T & value, const std::string & file)
{
  try {
    validate(value);
  } catch (const std::invalid_argument & e) {
    throw ConfigError(file + ": " + e.what());
  }
}

}  // namespace

Thresholds load_thresholds(const std::string & path)
{
  const Node root = load_file(path);
  root.only_keys({"thresholds", "source"});
  const Node t = root.child("thresholds");
  // Keys use the MonitorState.msg field names.
  t.only_keys({"mean_kept_confidence", "kept_detections_per_frame", "low_confidence_share"});
  Thresholds thresholds;
  thresholds.mean_kept_confidence = read_bounds(t.child("mean_kept_confidence"));
  thresholds.kept_per_frame = read_bounds(t.child("kept_detections_per_frame"));
  thresholds.low_confidence_share = read_bounds(t.child("low_confidence_share"));
  validate_in(thresholds, path);
  return thresholds;
}

MonitorParams load_monitor_params(
  const std::string & params_path,
  const std::string & thresholds_path,
  const std::string & node_name)
{
  const Node root = load_file(params_path);
  const Node p = root.child(node_name).child("ros__parameters");
  std::set<std::string> keys = {
    "window_frames", "temperature", "keep_threshold", "min_score",
    "k_up", "k_down", "stale_timeout_ms"};
  // Node-only keys are allowed here but read by monitor_node alone.
  keys.insert(std::begin(kMonitorNodeOnlyKeys), std::end(kMonitorNodeOnlyKeys));
  p.only_keys(keys);

  // Upper limit on stale_timeout_ms so the conversion to nanoseconds
  // cannot overflow.
  constexpr std::int64_t kMaxMs = std::numeric_limits<std::int64_t>::max() / 1000000;

  MonitorParams params{};
  params.window_frames = static_cast<std::size_t>(p.child("window_frames").as_int(1));
  params.signals.temperature = p.child("temperature").as_double();
  params.signals.keep_threshold = p.child("keep_threshold").as_double();
  params.signals.min_score = p.child("min_score").as_double();
  params.hysteresis.k_up = static_cast<std::size_t>(p.child("k_up").as_int(1));
  params.hysteresis.k_down = static_cast<std::size_t>(p.child("k_down").as_int(1));
  const Node stale = p.child("stale_timeout_ms");
  const std::int64_t stale_ms = stale.as_int(1);
  if (stale_ms > kMaxMs) {
    stale.fail("too large");
  }
  params.stale_timeout_ns = stale_ms * 1000000;
  params.thresholds = load_thresholds(thresholds_path);
  validate_in(params, params_path);
  return params;
}

Scenario load_scenario(const std::string & path)
{
  const Node root = load_file(path);
  root.only_keys({"name", "rate_hz", "segments"});
  Scenario scenario;
  scenario.name = root.child("name").as_string();
  scenario.rate_hz = root.child("rate_hz").as_double();
  const Node segments = root.child("segments");
  if (!segments.yaml.IsSequence()) {
    segments.fail("expected a list");
  }
  for (std::size_t i = 0; i < segments.yaml.size(); ++i) {
    const Node item{segments.yaml[i], path, segments.path + "[" + std::to_string(i) + "]"};
    item.only_keys({"condition", "frames"});
    Segment segment;
    segment.condition = item.child("condition").as_string();
    segment.frames = static_cast<std::size_t>(item.child("frames").as_int(1));
    scenario.segments.push_back(segment);
  }
  validate_in(scenario, path);
  return scenario;
}

}  // namespace confidence_monitor
