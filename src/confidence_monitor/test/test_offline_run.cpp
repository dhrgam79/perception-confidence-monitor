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


#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <locale>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "confidence_monitor/monitor.hpp"
#include "confidence_monitor/offline_run.hpp"
#include "confidence_monitor/scenario.hpp"

using confidence_monitor::Band;
using confidence_monitor::csv_field;
using confidence_monitor::Detection;
using confidence_monitor::format_double;
using confidence_monitor::Frame;
using confidence_monitor::Hysteresis;
using confidence_monitor::Monitor;
using confidence_monitor::MonitorOutput;
using confidence_monitor::MonitorParams;
using confidence_monitor::offline_csv_columns;
using confidence_monitor::ScenarioFrame;
using confidence_monitor::SignalParams;
using confidence_monitor::to_string;
using confidence_monitor::write_offline_csv;

namespace
{

constexpr std::int64_t kPeriod = 100 * 1000 * 1000;  // 10 Hz

Frame make_frame(const std::vector<double> & scores)
{
  Frame frame;
  for (const double score : scores) {
    Detection d;
    d.score = score;
    frame.detections.push_back(d);
  }
  return frame;
}

// Window of 1 frame, T = 1, tau = 0.3. S1 degraded below 0.7, unsafe below
// 0.5; k_up = 1, k_down = 2, so a single bad frame escalates and the state
// is held for one clear frame before stepping down.
MonitorParams small_params()
{
  MonitorParams p{};
  p.window_frames = 1;
  p.signals = SignalParams{1.0, 0.3, 0.05};
  p.thresholds.mean_kept_confidence.degraded = Band{0.7, std::nullopt};
  p.thresholds.mean_kept_confidence.unsafe = Band{0.5, std::nullopt};
  p.hysteresis = Hysteresis{1, 2};
  p.stale_timeout_ns = 500 * 1000 * 1000;
  return p;
}

std::vector<ScenarioFrame> scenario_frames(const std::vector<Frame> & frames)
{
  std::vector<ScenarioFrame> out;
  for (std::size_t i = 0; i < frames.size(); ++i) {
    ScenarioFrame f;
    f.step = i;
    f.segment = i < 2 ? 0 : 1;
    f.condition = i < 2 ? "evaluation/clean" : "evaluation/fog_2";
    f.severity = i < 2 ? 0 : 2;
    f.frame = frames[i];
    f.frame.index = 10 + i;
    f.frame.image_id = 5000 + static_cast<std::int64_t>(i);
    out.push_back(f);
  }
  return out;
}

// Splits one CSV line into fields, undoing RFC 4180 quoting.
std::vector<std::string> split_csv(const std::string & line)
{
  std::vector<std::string> fields(1);
  bool quoted = false;
  for (std::size_t i = 0; i < line.size(); ++i) {
    const char c = line[i];
    if (quoted) {
      if (c == '"' && i + 1 < line.size() && line[i + 1] == '"') {
        fields.back() += '"';
        ++i;
      } else if (c == '"') {
        quoted = false;
      } else {
        fields.back() += c;
      }
    } else if (c == '"') {
      quoted = true;
    } else if (c == ',') {
      fields.emplace_back();
    } else {
      fields.back() += c;
    }
  }
  return fields;
}

std::vector<std::vector<std::string>> run_csv(
  const MonitorParams & params, const std::vector<ScenarioFrame> & frames)
{
  std::ostringstream out;
  write_offline_csv(params, frames, kPeriod, out);
  std::istringstream in(out.str());
  std::vector<std::vector<std::string>> rows;
  for (std::string line; std::getline(in, line); ) {
    rows.push_back(split_csv(line));
  }
  return rows;
}

// good: S1 0.8 (clear). bad: S1 0.6 (degraded). worse: S1 0.4 (unsafe).
const Frame kGood = make_frame({0.8, 0.8, 0.1});
const Frame kBad = make_frame({0.6, 0.6, 0.1});
const Frame kWorse = make_frame({0.4, 0.1});
const Frame kEmpty = make_frame({});

// Grouping every 3 digits with an apostrophe: 1234567 -> 1'234'567.
struct GroupingPunct : std::numpunct<char>
{
  char do_thousands_sep() const override {return '\'';}
  std::string do_grouping() const override {return "\3";}
  char do_decimal_point() const override {return ',';}
};

}  // namespace

TEST(OfflineRun, FormatDoubleIsShortestAndRoundTrips)
{
  EXPECT_EQ(format_double(0.1), "0.1");
  EXPECT_EQ(format_double(1.0), "1");
  EXPECT_EQ(format_double(0.0), "0");
  EXPECT_EQ(format_double(-2.5), "-2.5");
  for (const double v : {1.0 / 3.0, 8.633333333333333, 0.741234567891234, 1e-300}) {
    EXPECT_EQ(std::strtod(format_double(v).c_str(), nullptr), v) << format_double(v);
  }
  EXPECT_EQ(format_double(std::optional<double>{}), "");
  EXPECT_EQ(format_double(std::optional<double>{0.25}), "0.25");
}

TEST(OfflineRun, CsvFieldQuotesOnlyWhenNeeded)
{
  EXPECT_EQ(csv_field("NOMINAL"), "NOMINAL");
  EXPECT_EQ(csv_field("S1 mean_kept_confidence"), "S1 mean_kept_confidence");
  EXPECT_EQ(csv_field("a, b"), "\"a, b\"");
  EXPECT_EQ(csv_field("say \"hi\""), "\"say \"\"hi\"\"\"");
  EXPECT_EQ(csv_field("two\nlines"), "\"two\nlines\"");
  EXPECT_EQ(csv_field(""), "");
}

TEST(OfflineRun, HeaderLists15Columns)
{
  const auto rows = run_csv(small_params(), scenario_frames({kGood}));
  ASSERT_EQ(rows.size(), 2u);
  EXPECT_EQ(rows[0], offline_csv_columns());
  EXPECT_EQ(rows[0].size(), 15u);
  EXPECT_EQ(rows[0].front(), "step");
  EXPECT_EQ(rows[0].back(), "reason");
}

TEST(OfflineRun, RowsCarryTheScenarioKeysAndTheMonitorOutput)
{
  const std::vector<Frame> frames = {kGood, kBad, kGood, kGood, kWorse, kEmpty};
  const auto rows = run_csv(small_params(), scenario_frames(frames));
  ASSERT_EQ(rows.size(), frames.size() + 1);

  // The same frames through a Monitor directly, at the same times.
  Monitor monitor(small_params());
  for (std::size_t i = 0; i < frames.size(); ++i) {
    SCOPED_TRACE(i);
    const std::vector<std::string> & r = rows[i + 1];
    ASSERT_EQ(r.size(), 15u);
    const MonitorOutput o = monitor.on_frame(frames[i], static_cast<std::int64_t>(i) * kPeriod);
    EXPECT_EQ(r[0], std::to_string(i));
    EXPECT_EQ(r[1], std::to_string(static_cast<std::int64_t>(i) * kPeriod));
    EXPECT_EQ(r[2], i < 2 ? "0" : "1");
    EXPECT_EQ(r[3], i < 2 ? "evaluation/clean" : "evaluation/fog_2");
    EXPECT_EQ(r[4], i < 2 ? "0" : "2");
    EXPECT_EQ(r[5], std::to_string(10 + i));
    EXPECT_EQ(r[6], std::to_string(5000 + i));
    EXPECT_EQ(r[7], std::to_string(frames[i].detections.size()));
    EXPECT_EQ(r[8], format_double(o.signals->mean_kept_confidence));
    EXPECT_EQ(r[9], format_double(o.signals->kept_per_frame));
    EXPECT_EQ(r[10], format_double(o.signals->low_confidence_share));
    EXPECT_EQ(r[11], to_string(o.state));
    EXPECT_EQ(r[12], to_string(o.cause));
    EXPECT_EQ(r[13], std::to_string(o.frames_in_state));
    EXPECT_EQ(r[14], o.reason);
  }

  // Spot checks against hand-worked values.
  EXPECT_EQ(rows[1][11], "NOMINAL");
  EXPECT_EQ(rows[1][8], "0.8");
  EXPECT_EQ(rows[2][11], "DEGRADED");
  EXPECT_EQ(rows[2][12], "S1 mean_kept_confidence");
  EXPECT_EQ(rows[2][8], "0.6");
  // Frame 2 is clear, but k_down = 2 holds DEGRADED; the reason has a comma.
  EXPECT_EQ(rows[3][11], "DEGRADED");
  EXPECT_EQ(rows[3][14], "S1 mean_kept_confidence 0.800 back inside degraded bounds, holding");
  EXPECT_EQ(rows[4][11], "NOMINAL");
  EXPECT_EQ(rows[5][11], "UNSAFE");
  // An empty frame: S1 and S3 have no value and are written as empty fields.
  EXPECT_EQ(rows[6][7], "0");
  EXPECT_EQ(rows[6][8], "");
  EXPECT_EQ(rows[6][9], "0");
  EXPECT_EQ(rows[6][10], "");
}

TEST(OfflineRun, WarmUpRowsAreNoInput)
{
  MonitorParams p = small_params();
  p.window_frames = 3;
  const auto rows = run_csv(p, scenario_frames({kGood, kGood, kGood, kGood}));
  ASSERT_EQ(rows.size(), 5u);
  EXPECT_EQ(rows[1][11], "NO_INPUT");
  EXPECT_EQ(rows[1][14], "warming up (1/3 frames)");
  EXPECT_EQ(rows[2][11], "NO_INPUT");
  EXPECT_EQ(rows[2][14], "warming up (2/3 frames)");
  EXPECT_EQ(rows[3][11], "NOMINAL");
  EXPECT_EQ(rows[4][11], "NOMINAL");
}

TEST(OfflineRun, TwoRunsGiveIdenticalBytes)
{
  const auto frames = scenario_frames({kGood, kBad, kWorse, kGood, kEmpty, kGood, kGood});
  std::ostringstream a;
  std::ostringstream b;
  write_offline_csv(small_params(), frames, kPeriod, a);
  write_offline_csv(small_params(), frames, kPeriod, b);
  EXPECT_FALSE(a.str().empty());
  EXPECT_EQ(a.str(), b.str());
}

TEST(OfflineRun, OutputIgnoresTheStreamLocale)
{
  // Large step numbers and times would show digit grouping if the stream's
  // locale were used.
  std::vector<ScenarioFrame> frames = scenario_frames({kGood, kBad});
  frames[0].step = 1234567;
  frames[1].step = 1234568;
  std::ostringstream plain;
  write_offline_csv(small_params(), frames, kPeriod, plain);

  std::ostringstream grouped;
  const std::locale grouping(std::locale::classic(), new GroupingPunct);
  grouped.imbue(grouping);
  write_offline_csv(small_params(), frames, kPeriod, grouped);
  EXPECT_EQ(grouped.str(), plain.str());
  EXPECT_NE(plain.str().find("123456700000000"), std::string::npos);
  // The caller's locale is put back afterwards.
  grouped.str("");
  grouped << 1234567;
  EXPECT_EQ(grouped.str(), "1'234'567");
}

TEST(OfflineRun, PeriodMustBePositiveAndNoLongerThanTheStaleTimeout)
{
  const auto frames = scenario_frames({kGood});
  const MonitorParams p = small_params();
  std::ostringstream out;
  EXPECT_THROW(write_offline_csv(p, frames, 0, out), std::invalid_argument);
  EXPECT_THROW(write_offline_csv(p, frames, -1, out), std::invalid_argument);
  EXPECT_THROW(write_offline_csv(p, frames, p.stale_timeout_ns + 1, out), std::invalid_argument);
  EXPECT_NO_THROW(write_offline_csv(p, frames, p.stale_timeout_ns, out));
}

TEST(OfflineRun, InvalidParamsAreRejected)
{
  MonitorParams p = small_params();
  p.window_frames = 0;
  std::ostringstream out;
  EXPECT_THROW(write_offline_csv(p, scenario_frames({kGood}), kPeriod, out), std::invalid_argument);
}
