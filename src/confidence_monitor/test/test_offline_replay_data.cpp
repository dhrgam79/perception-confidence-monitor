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

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "confidence_monitor/config.hpp"
#include "confidence_monitor/offline_run.hpp"
#include "confidence_monitor/replay_reader.hpp"
#include "confidence_monitor/scenario.hpp"

using confidence_monitor::Band;
using confidence_monitor::frame_period_ns;
using confidence_monitor::load_monitor_params;
using confidence_monitor::load_scenario;
using confidence_monitor::load_scenario_frames;
using confidence_monitor::load_thresholds;
using confidence_monitor::MonitorParams;
using confidence_monitor::read_replay_condition;
using confidence_monitor::ReplayFrame;
using confidence_monitor::Scenario;
using confidence_monitor::ScenarioFrame;
using confidence_monitor::SignalBounds;
using confidence_monitor::SignalWindow;
using confidence_monitor::Thresholds;
using confidence_monitor::write_offline_csv;

namespace
{

const char kConfigDir[] = PCM_CONFIG_DIR;
const char kReplayDir[] = PCM_REPLAY_DATA_DIR;

MonitorParams committed_params()
{
  return load_monitor_params(std::string(kConfigDir) + "/monitor.yaml",
      std::string(kConfigDir) + "/baseline_provisional.yaml");
}

Scenario committed_scenario(const std::string & name)
{
  return load_scenario(std::string(kConfigDir) + "/scenarios/" + name + ".yaml");
}

struct Range
{
  double min{1e300};
  double max{-1e300};
  void add(double v)
  {
    min = std::min(min, v);
    max = std::max(max, v);
  }
};

// Degraded band = the signal's full range over the calibration split's full
// windows; unsafe band = that range widened by half its width on each side.
// The same rule as the fixture in test_monitor_replay_data (DECISIONS 24).
void expect_bounds_from(const SignalBounds & b, const Range & r)
{
  const double half = 0.5 * (r.max - r.min);
  EXPECT_EQ(b.degraded.low, r.min);
  EXPECT_EQ(b.degraded.high, r.max);
  EXPECT_EQ(b.unsafe.low, r.min - half);
  EXPECT_EQ(b.unsafe.high, r.max + half);
}

std::string run_scenario(const std::string & name)
{
  const Scenario s = committed_scenario(name);
  std::ostringstream out;
  write_offline_csv(
    committed_params(), load_scenario_frames(s, kReplayDir), frame_period_ns(s.rate_hz), out);
  return out.str();
}

}  // namespace

TEST(OfflineReplayData, ProvisionalThresholdsAreTheCalibrationRange)
{
  // config/baseline_provisional.yaml must be exactly what this rule gives on
  // the calibration split, with the committed signal parameters. Its numbers
  // are written in shortest round-trip form, so the comparison is exact.
  const MonitorParams p = committed_params();
  SignalWindow window(p.window_frames, p.signals);
  Range s1;
  Range s2;
  Range s3;
  for (const ReplayFrame & f : read_replay_condition(kReplayDir, "calibration/clean")) {
    window.push(f.frame);
    if (!window.full()) {
      continue;
    }
    const auto s = window.signals();
    if (s.mean_kept_confidence) {
      s1.add(*s.mean_kept_confidence);
    }
    s2.add(s.kept_per_frame);
    if (s.low_confidence_share) {
      s3.add(*s.low_confidence_share);
    }
  }
  const Thresholds t = load_thresholds(std::string(kConfigDir) + "/baseline_provisional.yaml");
  expect_bounds_from(t.mean_kept_confidence, s1);
  expect_bounds_from(t.kept_per_frame, s2);
  expect_bounds_from(t.low_confidence_share, s3);
}

TEST(OfflineReplayData, RampsPlayTheFirst700EvaluationImagesOnce)
{
  // Every condition keeps the evaluation split's image order, so step k of
  // either ramp shows the image at position k, whatever the condition.
  const auto clean = read_replay_condition(kReplayDir, "evaluation/clean");
  for (const std::string name : {"noise_ramp", "fog_ramp"}) {
    SCOPED_TRACE(name);
    const std::vector<ScenarioFrame> frames =
      load_scenario_frames(committed_scenario(name), kReplayDir);
    ASSERT_EQ(frames.size(), 700u);
    std::set<std::int64_t> images;
    for (const ScenarioFrame & f : frames) {
      EXPECT_EQ(f.frame.index, f.step);
      EXPECT_EQ(f.frame.image_id, clean.at(f.step).frame.image_id);
      images.insert(f.frame.image_id);
      const std::size_t expected_segment = f.step < 200 ? 0 : 1 + (f.step - 200) / 100;
      EXPECT_EQ(f.segment, expected_segment);
      EXPECT_EQ(f.severity, static_cast<int>(expected_segment));
    }
    EXPECT_EQ(images.size(), 700u);
    EXPECT_EQ(frames[199].condition, "evaluation/clean");
    EXPECT_EQ(
      frames[200].condition,
      name == "noise_ramp" ? "evaluation/gaussian_noise_1" : "evaluation/fog_1");
  }
}

TEST(OfflineReplayData, ScenarioFramesKeepTheReplayDetections)
{
  // Step 250 of noise_ramp is frame 250 of gaussian_noise_1, unchanged.
  const auto noise_1 = read_replay_condition(kReplayDir, "evaluation/gaussian_noise_1");
  const auto frames = load_scenario_frames(committed_scenario("noise_ramp"), kReplayDir);
  const auto & expected = noise_1.at(250).frame.detections;
  const auto & got = frames.at(250).frame.detections;
  ASSERT_EQ(got.size(), expected.size());
  for (std::size_t i = 0; i < got.size(); ++i) {
    EXPECT_EQ(got[i].class_id, expected[i].class_id);
    EXPECT_EQ(got[i].score, expected[i].score);
    EXPECT_EQ(got[i].box.x_min, expected[i].box.x_min);
    EXPECT_EQ(got[i].box.y_max, expected[i].box.y_max);
  }
}

TEST(OfflineReplayData, BothRampsAreDeterministic)
{
  for (const std::string name : {"noise_ramp", "fog_ramp"}) {
    SCOPED_TRACE(name);
    const std::string a = run_scenario(name);
    const std::string b = run_scenario(name);
    EXPECT_EQ(std::count(a.begin(), a.end(), '\n'), 701);
    EXPECT_EQ(a, b);
  }
}
