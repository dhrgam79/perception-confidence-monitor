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


#ifndef CONFIDENCE_MONITOR__OFFLINE_RUN_HPP_
#define CONFIDENCE_MONITOR__OFFLINE_RUN_HPP_

#include <cstdint>
#include <optional>
#include <ostream>
#include <string>
#include <vector>

#include "confidence_monitor/monitor.hpp"
#include "confidence_monitor/scenario.hpp"

namespace confidence_monitor
{

/// Shortest decimal text that reads back as exactly `value` (std::to_chars,
/// which ignores the locale). Empty for an empty optional.
std::string format_double(double value);
std::string format_double(const std::optional<double> & value);

/// One CSV field: quoted, with inner quotes doubled, only if it holds a
/// comma, a quote or a line break (RFC 4180).
std::string csv_field(const std::string & text);

/// Column names of the per-frame CSV, in order.
const std::vector<std::string> & offline_csv_columns();

/// Runs one fresh Monitor over the scenario frames and writes one CSV row
/// per frame, with a header row first. Frame k is given the time
/// k * period_ns, so the output depends only on the inputs and is
/// byte-identical between runs.
///
/// Throws std::invalid_argument if the parameters are invalid, period_ns is
/// not > 0, or period_ns is longer than params.stale_timeout_ns (every frame
/// would then count as stale and the monitor would never leave NO_INPUT).
void write_offline_csv(
  const MonitorParams & params,
  const std::vector<ScenarioFrame> & frames,
  std::int64_t period_ns,
  std::ostream & out);

}  // namespace confidence_monitor

#endif  // CONFIDENCE_MONITOR__OFFLINE_RUN_HPP_
