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

#include <fstream>
#include <iterator>
#include <string>

#include "confidence_monitor/config.hpp"

using confidence_monitor::CalibrationConfig;
using confidence_monitor::CalibrationVariant;
using confidence_monitor::ConfigError;
using confidence_monitor::load_calibration_config;
using confidence_monitor::load_monitor_params;
using confidence_monitor::load_monitor_settings;
using confidence_monitor::load_scenario;
using confidence_monitor::load_thresholds;
using confidence_monitor::MonitorParams;
using confidence_monitor::Scenario;
using confidence_monitor::Side;
using confidence_monitor::Thresholds;

namespace
{

const char kConfigDir[] = PCM_CONFIG_DIR;

std::string write_file(const std::string & name, const std::string & text)
{
  const std::string path = testing::TempDir() + "pcm_config_" + name;
  std::ofstream(path) << text;
  return path;
}

const char * const kParams =
  "monitor_node:\n"
  "  ros__parameters:\n"
  "    window_frames: 30\n"
  "    temperature: 1.043\n"
  "    keep_threshold: 0.3\n"
  "    min_score: 0.05\n"
  "    k_up: 5\n"
  "    k_down: 30\n"
  "    stale_timeout_ms: 500\n";

const char * const kThresholds =
  "thresholds:\n"
  "  mean_kept_confidence:\n"
  "    degraded: {low: 0.7, high: 0.8}\n"
  "    unsafe: {low: 0.6}\n"
  "  kept_detections_per_frame:\n"
  "    degraded: {low: 5}\n"
  "    unsafe: {}\n"
  "  low_confidence_share:\n"
  "    degraded: {high: 0.55}\n"
  "    unsafe: {high: 0.65}\n";

// kParams with one line replaced (or removed, if `with` is empty).
std::string params_with(const std::string & line, const std::string & with)
{
  std::string text = kParams;
  const std::size_t at = text.find(line);
  text.replace(at, line.size() + 1, with.empty() ? "" : with + "\n");
  return text;
}

// Expects a ConfigError whose message contains `needle`.
template<typename F>
void expect_config_error(F f, const std::string & needle)
{
  try {
    f();
    ADD_FAILURE() << "no ConfigError; expected one mentioning: " << needle;
  } catch (const ConfigError & e) {
    EXPECT_NE(std::string(e.what()).find(needle), std::string::npos) << e.what();
  }
}

MonitorParams load_params_text(const std::string & params)
{
  return load_monitor_params(write_file("p.yaml", params), write_file("t.yaml", kThresholds));
}

}  // namespace

TEST(Config, CommittedMonitorYamlHasTheBriefDefaults)
{
  const MonitorParams p = load_monitor_params(
    std::string(kConfigDir) + "/monitor.yaml",
    std::string(kConfigDir) + "/baseline.yaml");
  EXPECT_EQ(p.window_frames, 30u);
  EXPECT_EQ(p.signals.temperature, 1.043);
  EXPECT_EQ(p.signals.keep_threshold, 0.3);
  EXPECT_EQ(p.signals.min_score, 0.05);
  EXPECT_EQ(p.hysteresis.k_up, 5u);
  EXPECT_EQ(p.hysteresis.k_down, 30u);
  EXPECT_EQ(p.stale_timeout_ns, 500000000);
}

TEST(Config, CommittedScenariosAreTheTwoRamps)
{
  for (const std::string name : {"noise_ramp", "fog_ramp"}) {
    SCOPED_TRACE(name);
    const Scenario s = load_scenario(std::string(kConfigDir) + "/scenarios/" + name + ".yaml");
    const std::string corruption = name == "noise_ramp" ? "gaussian_noise" : "fog";
    EXPECT_EQ(s.name, name);
    EXPECT_EQ(s.rate_hz, 10.0);
    ASSERT_EQ(s.segments.size(), 6u);
    EXPECT_EQ(s.segments[0].condition, "evaluation/clean");
    EXPECT_EQ(s.segments[0].frames, 200u);
    for (int level = 1; level <= 5; ++level) {
      EXPECT_EQ(
        s.segments[level].condition,
        "evaluation/" + corruption + "_" + std::to_string(level));
      EXPECT_EQ(s.segments[level].frames, 100u);
    }
  }
}

TEST(Config, ThresholdBandsAreReadWithOptionalSides)
{
  const Thresholds t = load_thresholds(write_file("t.yaml", kThresholds));
  EXPECT_EQ(t.mean_kept_confidence.degraded.low, 0.7);
  EXPECT_EQ(t.mean_kept_confidence.degraded.high, 0.8);
  EXPECT_EQ(t.mean_kept_confidence.unsafe.low, 0.6);
  EXPECT_FALSE(t.mean_kept_confidence.unsafe.high);
  EXPECT_EQ(t.kept_per_frame.degraded.low, 5.0);
  EXPECT_FALSE(t.kept_per_frame.degraded.high);
  EXPECT_FALSE(t.kept_per_frame.unsafe.low);
  EXPECT_FALSE(t.kept_per_frame.unsafe.high);
  EXPECT_FALSE(t.low_confidence_share.degraded.low);
  EXPECT_EQ(t.low_confidence_share.unsafe.high, 0.65);
  // A `source` map is allowed for provenance and not interpreted.
  EXPECT_NO_THROW(
    load_thresholds(write_file("ts.yaml", std::string(kThresholds) + "source: {seed: 1}\n")));
}

TEST(Config, MonitorParamErrorsNameTheKey)
{
  expect_config_error(
    [] {load_params_text(params_with("    k_up: 5", "    k_upp: 5"));},
    "monitor_node.ros__parameters.k_upp: unknown key");
  expect_config_error(
    [] {load_params_text(params_with("    k_down: 30", ""));},
    "monitor_node.ros__parameters.k_down: missing");
  expect_config_error(
    [] {load_params_text(params_with("    window_frames: 30", "    window_frames: 3.5"));},
    "window_frames: expected an integer, got '3.5'");
  expect_config_error(
    [] {load_params_text(params_with("    k_up: 5", "    k_up: -1"));},
    "k_up: must be at least 1");
  expect_config_error(
    [] {load_params_text(params_with("    stale_timeout_ms: 500", "    stale_timeout_ms: 0"));},
    "stale_timeout_ms: must be at least 1");
  expect_config_error(
    [] {load_params_text(params_with("    temperature: 1.043", "    temperature: warm"));},
    "temperature: expected a number, got 'warm'");
  expect_config_error(
    [] {load_params_text(params_with("    min_score: 0.05", "    min_score: [0.05]"));},
    "min_score: expected a number");
  // Values that parse but fail validation (temperature must be > 0).
  expect_config_error(
    [] {load_params_text(params_with("    temperature: 1.043", "    temperature: 0"));},
    "p.yaml");
  // The parameters are under a different node name.
  expect_config_error(
    [] {
      std::string text = kParams;
      text.replace(0, 12, "other_node");
      load_params_text(text);
    },
    "monitor_node: missing");
}

TEST(Config, ThresholdErrorsNameTheKey)
{
  const std::string params = write_file("p.yaml", kParams);
  auto load_with = [&params](const std::string & thresholds) {
      load_monitor_params(params, write_file("t.yaml", thresholds));
    };
  expect_config_error(
    [&] {load_with(std::string(kThresholds) + "  s4_new_signal:\n    degraded: {}\n");},
    "thresholds.s4_new_signal: unknown key");
  expect_config_error(
    [&] {
      std::string t = kThresholds;
      t.replace(t.find("    unsafe: {}\n"), 15, "");
      load_with(t);
    },
    "thresholds.kept_detections_per_frame.unsafe: missing");
  expect_config_error(
    [&] {
      std::string t = kThresholds;
      t.replace(t.find("{low: 5}"), 8, "{lo: 5}");
      load_with(t);
    },
    "thresholds.kept_detections_per_frame.degraded.lo: unknown key");
  expect_config_error(
    [&] {
      std::string t = kThresholds;
      t.replace(t.find("{low: 0.7, high: 0.8}"), 21, "{low: 0.8, high: 0.7}");
      load_with(t);
    },
    "low above high");
  expect_config_error([&] {load_with("thresholds: []\n");}, "thresholds: expected a map");
  expect_config_error(
    [&] {load_with(std::string(kThresholds) + "notes: x\n");}, "notes: unknown key");
}

TEST(Config, ScenarioErrorsNameTheKey)
{
  const std::string good =
    "name: s\n"
    "rate_hz: 10\n"
    "segments:\n"
    "  - {condition: evaluation/clean, frames: 3}\n";
  EXPECT_EQ(load_scenario(write_file("s.yaml", good)).segments.at(0).frames, 3u);
  expect_config_error(
    [&] {load_scenario(write_file("s.yaml", good + "loop: true\n"));}, "loop: unknown key");
  expect_config_error(
    [] {
      load_scenario(
        write_file("s.yaml", "name: s\nrate_hz: 10\nsegments:\n  - {condition: c, frames: 0}\n"));
    },
    "segments[0].frames: must be at least 1");
  expect_config_error(
    [] {
      load_scenario(
        write_file("s.yaml", "name: s\nrate_hz: 10\nsegments:\n  - {condition: c, n: 2}\n"));
    },
    "segments[0].n: unknown key");
  expect_config_error(
    [] {load_scenario(write_file("s.yaml", "name: s\nrate_hz: 10\nsegments: {}\n"));},
    "segments: expected a list");
  expect_config_error(
    [] {load_scenario(write_file("s.yaml", "name: s\nrate_hz: 10\nsegments: []\n"));},
    "at least one segment");
  expect_config_error(
    [] {
      load_scenario(
        write_file("s.yaml", "name: s\nrate_hz: -1\nsegments:\n  - {condition: c, frames: 1}\n"));
    },
    "rate_hz must be finite and > 0");
}

TEST(Config, UnreadableFilesAreConfigErrors)
{
  expect_config_error(
    [] {load_scenario(testing::TempDir() + "pcm_config_does_not_exist.yaml");},
    "cannot open file");
  expect_config_error(
    [] {load_scenario(write_file("bad.yaml", "name: [unclosed\n"));}, "not valid YAML");
  expect_config_error(
    [] {load_scenario(write_file("list.yaml", "- 1\n- 2\n"));}, "top level: expected a map");
}

TEST(Config, MonitorSettingsAreTheParamsWithoutThresholds)
{
  const std::string params = std::string(kConfigDir) + "/monitor.yaml";
  const MonitorParams a = load_monitor_settings(params);
  const MonitorParams b = load_monitor_params(params, std::string(kConfigDir) + "/baseline.yaml");
  EXPECT_EQ(a.window_frames, b.window_frames);
  EXPECT_EQ(a.signals.temperature, b.signals.temperature);
  EXPECT_EQ(a.hysteresis.k_down, b.hysteresis.k_down);
  EXPECT_EQ(a.stale_timeout_ns, b.stale_timeout_ns);
  EXPECT_FALSE(a.thresholds.kept_per_frame.degraded.low);
  EXPECT_TRUE(b.thresholds.kept_per_frame.degraded.low);
}

TEST(Config, CommittedCalibrationYamlLoads)
{
  const CalibrationConfig c = load_calibration_config(std::string(kConfigDir) +
    "/calibration.yaml");
  EXPECT_EQ(c.clean_condition, "evaluation/clean");
  EXPECT_EQ(c.corrupted_conditions.size(), 10u);
  EXPECT_EQ(c.calibration_images, 375u);
  EXPECT_EQ(c.target_not_nominal, 0.05);
  EXPECT_EQ(c.settings.period_ns, 100000000);
  EXPECT_EQ(c.baseline_variant, "all_w30");
  ASSERT_FALSE(c.variants.empty());
  const CalibrationVariant & v = c.variants.front();
  EXPECT_EQ(v.name, "all_w30");
  EXPECT_EQ(v.window_frames, 30u);
  EXPECT_TRUE(v.pool_calibration_split);
  EXPECT_EQ(v.sides.mean_kept_confidence, Side::kLow);
  EXPECT_EQ(v.sides.kept_per_frame, Side::kLow);
  EXPECT_EQ(v.sides.low_confidence_share, Side::kHigh);
}

TEST(Config, CalibrationErrorsNameTheKey)
{
  const std::string good = [] {
      std::ifstream in(std::string(kConfigDir) + "/calibration.yaml");
      return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    }();
  auto load_with = [&good](const std::string & from, const std::string & to) {
      std::string text = good;
      const std::size_t at = text.find(from);
      ASSERT_NE(at, std::string::npos) << from;
      text.replace(at, from.size(), to);
      load_calibration_config(write_file("c.yaml", text));
    };
  expect_config_error(
    [&] {load_with("  seed: 20261224", "  seed: 1\n  sed: 2");}, "calibration.sed: unknown key");
  expect_config_error(
    [&] {load_with("kept_detections_per_frame: low", "kept_detections_per_frame: down");},
    "expected off, low, high or both, got 'down'");
  expect_config_error(
    [&] {load_with("baseline_variant: all_w30", "baseline_variant: nope");},
    "calibration.baseline_variant: must name one of the variants");
  expect_config_error(
    [&] {load_with("target_not_nominal: 0.05", "target_not_nominal: 1.5");},
    "calibration.target_not_nominal: must be between 0 and 1");
  expect_config_error(
    [&] {load_with("- name: all_w30_eval_only ", "- name: all_w30 ");},
    "names must be non-empty and unique");
  expect_config_error(
    [&] {load_with("max_tail_count: 4000", "max_tail_count: 20000");},
    "max_tail_count must be below resampled_windows");
  expect_config_error(
    [&] {load_with("stream_rate_hz: 10.0", "stream_rate_hz: 0");}, "calibration.stream_rate_hz");
}

TEST(Config, CommittedEvaluationYamlLoads)
{
  const confidence_monitor::EvaluationConfig e =
    confidence_monitor::load_evaluation_config(std::string(kConfigDir) + "/evaluation.yaml");
  EXPECT_EQ(e.streams, 100u);
  EXPECT_EQ(e.clean_frames, 150u);
  EXPECT_EQ(e.corrupted_frames, 225u);
  EXPECT_EQ(e.period_ns, 100000000);
  ASSERT_FALSE(e.variants.empty());
  EXPECT_EQ(e.variants.front(), "all_w30");
  ASSERT_EQ(e.conditions.size(), 11u);
  EXPECT_EQ(e.conditions.front(), "evaluation/clean");
  // Every variant is one that calibrate_baseline calibrates.
  const CalibrationConfig c = load_calibration_config(std::string(kConfigDir) +
    "/calibration.yaml");
  for (const std::string & name : e.variants) {
    bool found = false;
    for (const CalibrationVariant & v : c.variants) {
      found = found || v.name == name;
    }
    EXPECT_TRUE(found) << name;
  }
}

TEST(Config, EvaluationErrorsNameTheKey)
{
  const std::string good = [] {
      std::ifstream in(std::string(kConfigDir) + "/evaluation.yaml");
      return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    }();
  auto load_with = [&good](const std::string & from, const std::string & to) {
      std::string text = good;
      const std::size_t at = text.find(from);
      ASSERT_NE(at, std::string::npos) << from;
      text.replace(at, from.size(), to);
      confidence_monitor::load_evaluation_config(write_file("e.yaml", text));
    };
  expect_config_error(
    [&] {load_with("  streams: 100", "  streams: 100\n  stream: 2");},
    "evaluation.stream: unknown key");
  expect_config_error(
    [&] {load_with("clean_frames: 150", "clean_frames: 0");},
    "evaluation.clean_frames: must be at least 1");
  expect_config_error(
    [&] {load_with("[all_w30, s3_w30,", "[all_w30, all_w30,");},
    "evaluation.variants[1]: names must be non-empty and unique");
  expect_config_error(
    [&] {load_with("rate_hz: 10.0", "rate_hz: -1");}, "evaluation.rate_hz");
}
