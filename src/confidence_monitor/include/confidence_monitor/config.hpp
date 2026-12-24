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


#ifndef CONFIDENCE_MONITOR__CONFIG_HPP_
#define CONFIDENCE_MONITOR__CONFIG_HPP_

#include <stdexcept>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "confidence_monitor/calibration.hpp"
#include "confidence_monitor/monitor.hpp"
#include "confidence_monitor/scenario.hpp"
#include "confidence_monitor/state_machine.hpp"

namespace confidence_monitor
{

/// A config file that cannot be read, is not valid YAML, or does not have
/// the expected keys and types. The message names the file and the key.
class ConfigError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

/// Node name under which config/monitor.yaml keeps the monitor's
/// ros__parameters. The ROS node (milestone 6) reads the same block, so the
/// offline runner and the node cannot run with different values.
inline constexpr const char * kMonitorNodeName = "monitor_node";

/// Keys of monitor_node's parameter block that only the ROS node reads
/// (milestone 6): topics, the class filter and the heartbeat period.
/// load_monitor_params accepts them, so offline_runner and the node can share
/// one file (DECISIONS 26), but does not read or check them; monitor_node does.
inline constexpr const char * kMonitorNodeOnlyKeys[] = {
  "input_topic", "output_topic", "class_filter", "tick_period_ms"};

/// Reads a thresholds file (config/baseline*.yaml): a `thresholds` map with
/// one entry per signal, each with a `degraded` and an `unsafe` band whose
/// `low` and `high` are optional. A top-level `source` map is allowed for
/// provenance and is not interpreted. Any other key is an error.
Thresholds load_thresholds(const std::string & path);

/// Reads `<node_name>.ros__parameters` from a ROS 2 parameter file
/// (config/monitor.yaml) and the thresholds from `thresholds_path`, then
/// validates the result. Unknown parameter names are errors, so a typo
/// cannot silently leave a default in place.
MonitorParams load_monitor_params(
  const std::string & params_path,
  const std::string & thresholds_path,
  const std::string & node_name = kMonitorNodeName);

/// Like load_monitor_params, without a thresholds file: every band of the
/// result is empty. calibrate_baseline starts from it, because the
/// thresholds are what it computes.
MonitorParams load_monitor_settings(
  const std::string & params_path,
  const std::string & node_name = kMonitorNodeName);

/// One signal configuration that calibrate_baseline calibrates and
/// evaluates (config/calibration.yaml, `variants`).
struct CalibrationVariant
{
  std::string name;
  std::size_t window_frames{0};
  /// Also draw calibration windows from the 250-image calibration split,
  /// not only from the calibration half of the evaluation clean images.
  bool pool_calibration_split{false};
  SignalSides sides;
};

/// config/calibration.yaml (milestone 7).
struct CalibrationConfig
{
  CalibrationSettings settings;  ///< period_ns comes from stream_rate_hz.
  std::string clean_condition;        ///< Split into calibration and held-out halves.
  std::string calibration_split_condition;  ///< Pooled in by pool_calibration_split.
  /// Corrupted conditions evaluated on the held-out images. Each must hold
  /// the same images as clean_condition, in the same order.
  std::vector<std::string> corrupted_conditions;
  std::size_t calibration_images{0};  ///< Of the clean_condition images.
  std::size_t eval_streams{0};        ///< Streams per held-out condition.
  std::size_t separation_windows{0};  ///< Windows per condition for the AUC table.
  double target_not_nominal{0.0};     ///< Operating point written to baseline.yaml.
  std::vector<double> curve_targets;  ///< Operating points in the reported curve.
  std::string baseline_variant;       ///< Variant written to baseline.yaml.
  std::vector<CalibrationVariant> variants;
};

/// Reads and checks config/calibration.yaml: unknown keys are errors,
/// variant names are unique, baseline_variant names one of them, and every
/// target is in (0, 1).
CalibrationConfig load_calibration_config(const std::string & path);

/// config/evaluation.yaml (milestone 8): the held-out step streams that
/// run_step_streams plays. Each stream is a random order of the held-out
/// images (the split of config/calibration.yaml): clean_frames clean, then
/// corrupted_frames under one condition.
struct EvaluationConfig
{
  std::uint64_t seed{0};
  std::size_t streams{0};           ///< Random image orders per condition.
  std::size_t clean_frames{0};      ///< Clean frames before the step.
  std::size_t corrupted_frames{0};  ///< Frames after the step.
  std::int64_t period_ns{0};        ///< From rate_hz.
  /// Calibration variants to play; each needs a thresholds file written by
  /// calibrate_baseline. The first must be calibration.yaml's baseline_variant.
  std::vector<std::string> variants;
  /// Conditions after the step. The clean condition is allowed: those
  /// streams have no step at all and measure false alarms.
  std::vector<std::string> conditions;
};

/// Reads and checks config/evaluation.yaml: unknown keys are errors, counts
/// are at least 1, and variant and condition names are non-empty and unique.
/// Whether clean_frames + corrupted_frames fits the held-out images, and
/// whether the variants exist, is checked by run_step_streams.
EvaluationConfig load_evaluation_config(const std::string & path);

/// Reads a scenario file (config/scenarios/*.yaml) and validates it.
Scenario load_scenario(const std::string & path);

}  // namespace confidence_monitor

#endif  // CONFIDENCE_MONITOR__CONFIG_HPP_
