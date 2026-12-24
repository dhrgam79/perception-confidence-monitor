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
#include <string>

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

/// Reads a scenario file (config/scenarios/*.yaml) and validates it.
Scenario load_scenario(const std::string & path);

}  // namespace confidence_monitor

#endif  // CONFIDENCE_MONITOR__CONFIG_HPP_
