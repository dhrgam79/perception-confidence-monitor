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


#include "confidence_monitor/offline_run.hpp"

#include <array>
#include <charconv>
#include <cstddef>
#include <locale>
#include <stdexcept>
#include <system_error>

namespace confidence_monitor
{

std::string format_double(double value)
{
  // 32 characters hold any double in shortest form ("-1.2345678901234567e-308").
  std::array<char, 32> buffer{};
  const auto result = std::to_chars(buffer.data(), buffer.data() + buffer.size(), value);
  if (result.ec != std::errc{}) {
    throw std::runtime_error("could not format a double");
  }
  return std::string(buffer.data(), result.ptr);
}

std::string format_double(const std::optional<double> & value)
{
  return value ? format_double(*value) : std::string();
}

std::string csv_field(const std::string & text)
{
  if (text.find_first_of(",\"\r\n") == std::string::npos) {
    return text;
  }
  std::string quoted = "\"";
  for (const char c : text) {
    if (c == '"') {
      quoted += '"';
    }
    quoted += c;
  }
  quoted += '"';
  return quoted;
}

const std::vector<std::string> & offline_csv_columns()
{
  static const std::vector<std::string> columns = {
    "step",
    "time_ns",
    "segment",
    "condition",
    "severity",
    "frame_index",
    "image_id",
    "n_det",
    "mean_kept_confidence",
    "kept_detections_per_frame",
    "low_confidence_share",
    "state",
    "cause",
    "frames_in_state",
    "reason",
  };
  return columns;
}

void write_offline_csv(
  const MonitorParams & params,
  const std::vector<ScenarioFrame> & frames,
  std::int64_t period_ns,
  std::ostream & out)
{
  validate(params);
  if (period_ns <= 0) {
    throw std::invalid_argument("period_ns must be > 0");
  }
  if (period_ns > params.stale_timeout_ns) {
    throw std::invalid_argument(
            "the frame period (" + std::to_string(period_ns) +
            " ns) is longer than stale_timeout (" + std::to_string(params.stale_timeout_ns) +
            " ns): every frame would be stale");
  }

  // Integers go through the stream; the classic locale keeps them free of
  // digit grouping whatever locale the caller's stream carries.
  const std::locale caller_locale = out.imbue(std::locale::classic());

  const std::vector<std::string> & columns = offline_csv_columns();
  for (std::size_t i = 0; i < columns.size(); ++i) {
    out << (i == 0 ? "" : ",") << columns[i];
  }
  out << '\n';

  Monitor monitor(params);
  for (const ScenarioFrame & f : frames) {
    const std::int64_t now_ns = static_cast<std::int64_t>(f.step) * period_ns;
    const MonitorOutput o = monitor.on_frame(f.frame, now_ns);
    const std::optional<Signals> & s = o.signals;
    out << f.step << ',' << now_ns << ',' << f.segment << ',' << csv_field(f.condition) << ',' <<
      f.severity << ',' << f.frame.index << ',' << f.frame.image_id << ',' <<
      f.frame.detections.size() << ',' <<
      (s ? format_double(s->mean_kept_confidence) : std::string()) << ',' <<
      (s ? format_double(s->kept_per_frame) : std::string()) << ',' <<
      (s ? format_double(s->low_confidence_share) : std::string()) << ',' <<
      to_string(o.state) << ',' << csv_field(to_string(o.cause)) << ',' <<
      o.frames_in_state << ',' << csv_field(o.reason) << '\n';
  }
  out.imbue(caller_locale);
}

}  // namespace confidence_monitor
