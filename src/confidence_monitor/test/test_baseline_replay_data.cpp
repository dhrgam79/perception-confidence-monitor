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

// The committed config/baseline.yaml and results/calibration/ must be what
// the committed rule gives on the committed replay data (milestone 7).

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cstddef>
#include <fstream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "confidence_monitor/calibration.hpp"
#include "confidence_monitor/config.hpp"
#include "confidence_monitor/offline_run.hpp"
#include "confidence_monitor/replay_reader.hpp"

namespace cm = confidence_monitor;

namespace
{

const char kConfigDir[] = PCM_CONFIG_DIR;
const char kReplayDir[] = PCM_REPLAY_DATA_DIR;
const char kResultsDir[] = PCM_RESULTS_DIR;

std::vector<std::vector<std::string>> read_csv(const std::string & path)
{
  std::ifstream in(path);
  EXPECT_TRUE(in) << path;
  std::vector<std::vector<std::string>> rows;
  std::string line;
  while (std::getline(in, line)) {
    std::vector<std::string> fields;
    std::stringstream ss(line);
    std::string f;
    while (std::getline(ss, f, ',')) {
      fields.push_back(f);
    }
    rows.push_back(fields);
  }
  return rows;
}

void expect_band(const cm::Band & got, const cm::Band & want)
{
  EXPECT_EQ(got.low, want.low);
  EXPECT_EQ(got.high, want.high);
}

void expect_bounds(const cm::SignalBounds & got, const cm::SignalBounds & want)
{
  expect_band(got.degraded, want.degraded);
  expect_band(got.unsafe, want.unsafe);
}

struct Fixture
{
  cm::MonitorParams settings = cm::load_monitor_settings(std::string(kConfigDir) + "/monitor.yaml");
  cm::CalibrationConfig cfg =
    cm::load_calibration_config(std::string(kConfigDir) + "/calibration.yaml");
  std::vector<cm::ReplayFrame> clean = cm::read_replay_condition(kReplayDir, cfg.clean_condition);
  cm::ImageSplit split =
    cm::split_images(clean.size(), cfg.calibration_images, cm::derive_seed(cfg.settings.seed, 1));

  const cm::CalibrationVariant & baseline() const
  {
    for (const cm::CalibrationVariant & v : cfg.variants) {
      if (v.name == cfg.baseline_variant) {
        return v;
      }
    }
    throw std::runtime_error("no baseline variant");
  }
};

}  // namespace

TEST(BaselineReplayData, SplitFileIsTheSeededSplit)
{
  const Fixture f;
  const auto rows = read_csv(std::string(kResultsDir) + "/split.csv");
  ASSERT_EQ(rows.size(), f.clean.size() + 1);
  EXPECT_EQ(rows[0], (std::vector<std::string>{"frame_index", "image_id", "half"}));
  std::vector<std::string> half(f.clean.size(), "held_out");
  for (const std::size_t i : f.split.calibration) {
    half[i] = "calibration";
  }
  for (std::size_t i = 0; i < f.clean.size(); ++i) {
    ASSERT_EQ(rows[i + 1].size(), 3u);
    EXPECT_EQ(rows[i + 1][0], std::to_string(i));
    EXPECT_EQ(rows[i + 1][1], std::to_string(f.clean[i].frame.image_id));
    EXPECT_EQ(rows[i + 1][2], half[i]);
  }
}

TEST(BaselineReplayData, BaselineYamlIsWhatTheRuleGives)
{
  // Recomputes the baseline variant's cross-validation and final windows
  // (the costly part of calibrate_baseline) and compares every threshold
  // exactly; baseline.yaml stores them in shortest round-trip form.
  const Fixture f;
  const cm::CalibrationVariant & v = f.baseline();
  ASSERT_EQ(v.window_frames, f.settings.window_frames);
  cm::FramePool pool = cm::make_pool(f.clean, f.split.calibration);
  std::vector<cm::ReplayFrame> calibration_split;
  if (v.pool_calibration_split) {
    calibration_split = cm::read_replay_condition(kReplayDir, f.cfg.calibration_split_condition);
    for (const cm::ReplayFrame & r : calibration_split) {
      pool.push_back(&r.frame);
    }
  }
  const cm::VariantCalibration c = cm::calibrate_variant(f.settings, v.sides, pool, f.cfg.settings);
  const cm::OperatingPoint op = cm::operating_point(c, v.sides, f.cfg.target_not_nominal);

  const cm::Thresholds committed = cm::load_thresholds(std::string(kConfigDir) + "/baseline.yaml");
  expect_bounds(committed.mean_kept_confidence, op.thresholds.mean_kept_confidence);
  expect_bounds(committed.kept_per_frame, op.thresholds.kept_per_frame);
  expect_bounds(committed.low_confidence_share, op.thresholds.low_confidence_share);
  EXPECT_LE(op.cv.not_nominal, f.cfg.target_not_nominal);

  // The curve's rows for this operating point hold the same tail counts,
  // and its held-out clean and fog_5 rates are what run_streams gives now.
  cm::MonitorParams params = f.settings;
  params.thresholds = op.thresholds;
  const auto rows = read_csv(std::string(kResultsDir) + "/operating_curve.csv");
  ASSERT_FALSE(rows.empty());
  const std::vector<std::string> & header = rows[0];
  const auto col = [&header](const std::string & name) {
      for (std::size_t i = 0; i < header.size(); ++i) {
        if (header[i] == name) {
          return i;
        }
      }
      ADD_FAILURE() << "no column " << name;
      return std::size_t{0};
    };
  std::size_t checked = 0;
  for (const std::string & condition : {f.cfg.clean_condition, std::string("evaluation/fog_5")}) {
    const std::vector<cm::ReplayFrame> frames = condition == f.cfg.clean_condition ?
      f.clean : cm::read_replay_condition(kReplayDir, condition);
    const cm::StreamRates r = cm::run_streams(
      params, cm::make_pool(frames, f.split.held_out), f.cfg.eval_streams,
      cm::derive_seed(f.cfg.settings.seed, 4), f.cfg.settings.period_ns);
    for (std::size_t i = 1; i < rows.size(); ++i) {
      const auto & row = rows[i];
      if (row[col("variant")] == v.name &&
        row[col("target_not_nominal")] == cm::format_double(f.cfg.target_not_nominal) &&
        row[col("condition")] == condition)
      {
        EXPECT_EQ(row[col("tail_count")], std::to_string(op.cv.tails.degraded));
        EXPECT_EQ(row[col("unsafe_tail_count")], std::to_string(op.cv.tails.unsafe));
        EXPECT_EQ(row[col("not_nominal_rate")], cm::format_double(r.not_nominal_rate()));
        EXPECT_EQ(row[col("unsafe_rate")], cm::format_double(r.unsafe_rate()));
        ++checked;
      }
    }
  }
  EXPECT_EQ(checked, 2u);
}

TEST(BaselineReplayData, VariantThresholdFilesAreWhatTheirTailCountsGive)
{
  // results/calibration/thresholds/<variant>.yaml (milestone 8): every
  // variant at the baseline target. Each file's bounds must be what its
  // recorded tail counts give on that variant's resampled windows, its tail
  // counts must be the operating curve's at the baseline target, and the
  // baseline variant's bounds must be config/baseline.yaml's. The tail
  // counts themselves come from cross-validation, which
  // BaselineYamlIsWhatTheRuleGives reruns for the baseline variant.
  const Fixture f;
  const auto rows = read_csv(std::string(kResultsDir) + "/operating_curve.csv");
  ASSERT_FALSE(rows.empty());
  const std::vector<std::string> & header = rows[0];
  const auto col = [&header](const std::string & name) {
      for (std::size_t i = 0; i < header.size(); ++i) {
        if (header[i] == name) {
          return i;
        }
      }
      ADD_FAILURE() << "no column " << name;
      return std::size_t{0};
    };
  const std::vector<cm::ReplayFrame> calibration_split =
    cm::read_replay_condition(kReplayDir, f.cfg.calibration_split_condition);
  const cm::Thresholds baseline =
    cm::load_thresholds(std::string(kConfigDir) + "/baseline.yaml");
  for (const cm::CalibrationVariant & v : f.cfg.variants) {
    SCOPED_TRACE(v.name);
    const std::string path = std::string(kResultsDir) + "/thresholds/" + v.name + ".yaml";
    const YAML::Node source = YAML::LoadFile(path)["source"];
    const cm::TailCounts tails{
      source["tail_count"].as<std::size_t>(), source["unsafe_tail_count"].as<std::size_t>()};
    EXPECT_EQ(source["window_frames"].as<std::size_t>(), v.window_frames);
    EXPECT_EQ(source["variant"].as<std::string>(), v.name);

    bool in_curve = false;
    for (std::size_t i = 1; i < rows.size(); ++i) {
      if (rows[i][col("variant")] == v.name &&
        rows[i][col("target_not_nominal")] == cm::format_double(f.cfg.target_not_nominal))
      {
        in_curve = true;
        EXPECT_EQ(rows[i][col("tail_count")], std::to_string(tails.degraded));
        EXPECT_EQ(rows[i][col("unsafe_tail_count")], std::to_string(tails.unsafe));
      }
    }
    EXPECT_TRUE(in_curve);

    cm::FramePool pool = cm::make_pool(f.clean, f.split.calibration);
    if (v.pool_calibration_split) {
      for (const cm::ReplayFrame & r : calibration_split) {
        pool.push_back(&r.frame);
      }
    }
    EXPECT_EQ(source["pool_images"].as<std::size_t>(), pool.size());
    const std::vector<cm::Signals> windows = cm::resample_windows(
      pool, v.window_frames, f.settings.signals, f.cfg.settings.resampled_windows,
      cm::derive_seed(f.cfg.settings.seed, 2));
    const cm::Thresholds want = cm::thresholds_from_windows(windows, v.sides, tails);
    const cm::Thresholds got = cm::load_thresholds(path);
    expect_bounds(got.mean_kept_confidence, want.mean_kept_confidence);
    expect_bounds(got.kept_per_frame, want.kept_per_frame);
    expect_bounds(got.low_confidence_share, want.low_confidence_share);
    if (v.name == f.cfg.baseline_variant) {
      expect_bounds(got.mean_kept_confidence, baseline.mean_kept_confidence);
      expect_bounds(got.kept_per_frame, baseline.kept_per_frame);
      expect_bounds(got.low_confidence_share, baseline.low_confidence_share);
    }
  }
}
