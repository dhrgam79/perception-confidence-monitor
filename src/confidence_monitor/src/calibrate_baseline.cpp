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

// calibrate_baseline: sets the monitor's signal thresholds from clean
// images only and measures them on held-out images (milestone 7, brief
// section 6.5). Writes config/baseline.yaml and, in the results folder,
// split.csv, operating_curve.csv, signal_separation.csv and
// thresholds/<variant>.yaml (milestone 8). Same inputs
// give byte-identical files.

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "confidence_monitor/calibration.hpp"
#include "confidence_monitor/config.hpp"
#include "confidence_monitor/offline_run.hpp"
#include "confidence_monitor/replay_reader.hpp"
#include "confidence_monitor/scenario.hpp"

namespace cm = confidence_monitor;

namespace
{

constexpr const char * kUsage =
  "usage: calibrate_baseline --params FILE --calibration FILE --replay-dir DIR\n"
  "                          --baseline-out FILE --results-dir DIR\n"
  "\n"
  "  --params        ROS 2 parameter file with monitor_node's parameters\n"
  "                  (config/monitor.yaml)\n"
  "  --calibration   threshold rule and variants (config/calibration.yaml)\n"
  "  --replay-dir    folder with the exported replay CSVs (data/replay)\n"
  "  --baseline-out  thresholds file to write (config/baseline.yaml)\n"
  "  --results-dir   existing folder for the CSVs (results/calibration)\n";

bool parse_args(int argc, char ** argv, std::map<std::string, std::string> & args)
{
  const std::vector<std::string> names = {
    "--params", "--calibration", "--replay-dir", "--baseline-out", "--results-dir"};
  for (int i = 1; i < argc; i += 2) {
    const std::string name = argv[i];
    if (name == "-h" || name == "--help") {
      return false;
    }
    if (std::find(names.begin(), names.end(), name) == names.end()) {
      std::cerr << "calibrate_baseline: unknown option " << name << "\n";
      return false;
    }
    if (i + 1 >= argc) {
      std::cerr << "calibrate_baseline: " << name << " needs a value\n";
      return false;
    }
    if (!args.emplace(name, argv[i + 1]).second) {
      std::cerr << "calibrate_baseline: " << name << " given twice\n";
      return false;
    }
  }
  for (const std::string & n : names) {
    if (args.count(n) == 0) {
      std::cerr << "calibrate_baseline: missing " << n << "\n";
      return false;
    }
  }
  return true;
}

std::string fmt(double v) {return cm::format_double(v);}
std::string fmt(std::size_t v) {return std::to_string(v);}

// One band as a YAML flow map, leaving out a missing side.
std::string band_yaml(const cm::Band & b)
{
  std::string s = "{";
  if (b.low) {
    s += "low: " + fmt(*b.low);
  }
  if (b.high) {
    s += std::string(b.low ? ", " : "") + "high: " + fmt(*b.high);
  }
  return s + "}";
}

std::string bounds_yaml(const std::string & key, const cm::SignalBounds & b)
{
  return "  " + key + ":\n    degraded: " + band_yaml(b.degraded) + "\n    unsafe: " +
         band_yaml(b.unsafe) + "\n";
}

std::string sides_yaml(const cm::SignalSides & s)
{
  return std::string("{mean_kept_confidence: ") + cm::to_string(s.mean_kept_confidence) +
         ", kept_detections_per_frame: " + cm::to_string(s.kept_per_frame) +
         ", low_confidence_share: " + cm::to_string(s.low_confidence_share) + "}";
}

void write_file(const std::string & path, const std::string & text)
{
  std::ofstream file(path, std::ios::binary | std::ios::trunc);
  file << text;
  file.close();
  if (!file) {
    throw std::runtime_error("could not write " + path);
  }
}

// The detection file's SHA-256 as recorded in data/replay/manifest.json
// (the pytest suite checks the files against the manifest).
std::string manifest_sha(const YAML::Node & manifest, const std::string & condition)
{
  const std::string key = condition + ".csv.gz";
  const YAML::Node entry = manifest["files"][key];
  if (!entry || !entry["sha256"]) {
    throw std::runtime_error("manifest.json has no sha256 for " + key);
  }
  return entry["sha256"].as<std::string>();
}

struct Replay
{
  std::vector<cm::ReplayFrame> clean;
  std::vector<cm::ReplayFrame> calibration_split;
  std::map<std::string, std::vector<cm::ReplayFrame>> corrupted;
};

void check_same_images(
  const std::vector<cm::ReplayFrame> & a, const std::vector<cm::ReplayFrame> & b,
  const std::string & name)
{
  if (a.size() != b.size()) {
    throw std::runtime_error(name + " does not have the clean condition's frame count");
  }
  for (std::size_t i = 0; i < a.size(); ++i) {
    if (a[i].frame.image_id != b[i].frame.image_id) {
      throw std::runtime_error(name + " frame " + std::to_string(i) + " is another image");
    }
  }
}

cm::FramePool calibration_pool(
  const Replay & replay, const cm::ImageSplit & split, const cm::CalibrationVariant & v)
{
  cm::FramePool pool = cm::make_pool(replay.clean, split.calibration);
  if (v.pool_calibration_split) {
    for (const cm::ReplayFrame & f : replay.calibration_split) {
      pool.push_back(&f.frame);
    }
  }
  return pool;
}

}  // namespace

int main(int argc, char ** argv)
{
  std::map<std::string, std::string> args;
  if (!parse_args(argc, argv, args)) {
    std::cerr << kUsage;
    return 2;
  }
  try {
    const cm::MonitorParams settings = cm::load_monitor_settings(args["--params"]);
    const cm::CalibrationConfig cfg = cm::load_calibration_config(args["--calibration"]);
    const std::string & replay_dir = args["--replay-dir"];
    const std::string results = args["--results-dir"];
    const YAML::Node manifest = YAML::LoadFile(replay_dir + "/manifest.json");

    Replay replay;
    replay.clean = cm::read_replay_condition(replay_dir, cfg.clean_condition);
    replay.calibration_split =
      cm::read_replay_condition(replay_dir, cfg.calibration_split_condition);
    for (const std::string & c : cfg.corrupted_conditions) {
      replay.corrupted[c] = cm::read_replay_condition(replay_dir, c);
      check_same_images(replay.clean, replay.corrupted[c], c);
    }

    const std::uint64_t seed = cfg.settings.seed;
    const cm::ImageSplit split =
      cm::split_images(replay.clean.size(), cfg.calibration_images, cm::derive_seed(seed, 1));

    // split.csv: which half each clean image is in.
    {
      std::vector<std::string> half(replay.clean.size(), "held_out");
      for (const std::size_t i : split.calibration) {
        half[i] = "calibration";
      }
      std::string csv = "frame_index,image_id,half\n";
      for (std::size_t i = 0; i < replay.clean.size(); ++i) {
        csv += fmt(i) + "," + std::to_string(replay.clean[i].frame.image_id) + "," + half[i] +
          "\n";
      }
      write_file(results + "/split.csv", csv);
    }

    // Held-out pools: the same images under every condition, in one order,
    // so run_streams plays every condition in the same image orders.
    std::vector<std::pair<std::string, cm::FramePool>> held_out;
    held_out.emplace_back(cfg.clean_condition, cm::make_pool(replay.clean, split.held_out));
    for (const std::string & c : cfg.corrupted_conditions) {
      held_out.emplace_back(c, cm::make_pool(replay.corrupted.at(c), split.held_out));
    }

    std::vector<double> targets = cfg.curve_targets;
    targets.push_back(cfg.target_not_nominal);
    std::sort(targets.begin(), targets.end());
    targets.erase(std::unique(targets.begin(), targets.end()), targets.end());

    std::string curve =
      "variant,window_frames,mean_kept_confidence,kept_detections_per_frame,"
      "low_confidence_share,pool_images,target_not_nominal,tail_count,unsafe_tail_count,"
      "cv_not_nominal,cv_unsafe,condition,severity,frames,not_nominal_rate,unsafe_rate\n";
    std::optional<std::string> baseline_yaml;
    std::map<std::string, std::string> variant_yaml;

    for (const cm::CalibrationVariant & v : cfg.variants) {
      cm::MonitorParams base = settings;
      base.window_frames = v.window_frames;
      const bool is_baseline = v.name == cfg.baseline_variant;
      if (is_baseline && v.window_frames != settings.window_frames) {
        throw std::runtime_error(
                "baseline variant " + v.name + " has window_frames " + fmt(v.window_frames) +
                " but " + args["--params"] + " has " + fmt(settings.window_frames));
      }
      const cm::FramePool pool = calibration_pool(replay, split, v);
      const cm::VariantCalibration calibration =
        cm::calibrate_variant(base, v.sides, pool, cfg.settings);

      for (const double target : targets) {
        if (calibration.cv.front().not_nominal > target) {
          // Even the outermost bounds tried give more false alarms than
          // the target; leave this point out of the curve (a baseline
          // target that cannot be met is an error, below).
          std::cerr << "calibrate_baseline: " << v.name << " cannot meet target " <<
            fmt(target) << " (cross-validated rate at tail count 0 is " <<
            fmt(calibration.cv.front().not_nominal) << "), skipped\n";
          if (is_baseline && target == cfg.target_not_nominal) {
            throw std::runtime_error("baseline variant cannot meet target_not_nominal");
          }
          continue;
        }
        const cm::OperatingPoint op = cm::operating_point(calibration, v.sides, target);
        cm::MonitorParams params = base;
        params.thresholds = op.thresholds;
        std::cerr << "calibrate_baseline: " << v.name << " target " << fmt(target) <<
          " tail " << op.cv.tails.degraded << "/" << op.cv.tails.unsafe << ":";
        for (const auto & [condition, frames] : held_out) {
          const cm::StreamRates r = cm::run_streams(
            params, frames, cfg.eval_streams, cm::derive_seed(seed, 4), cfg.settings.period_ns);
          curve += v.name + "," + fmt(v.window_frames) + "," +
            cm::to_string(v.sides.mean_kept_confidence) + "," +
            cm::to_string(v.sides.kept_per_frame) + "," +
            cm::to_string(v.sides.low_confidence_share) + "," + fmt(pool.size()) + "," +
            fmt(target) + "," + fmt(op.cv.tails.degraded) + "," + fmt(op.cv.tails.unsafe) +
            "," + fmt(op.cv.not_nominal) + "," + fmt(op.cv.unsafe) + "," + condition + "," +
            std::to_string(cm::condition_severity(condition)) + "," + fmt(r.frames) + "," +
            fmt(r.not_nominal_rate()) + "," + fmt(r.unsafe_rate()) + "\n";
          std::cerr << " " << condition.substr(condition.find('/') + 1) << " " <<
            fmt(r.not_nominal_rate());
        }
        std::cerr << "\n";

        if (target == cfg.target_not_nominal) {
          // The file without its header comment: thresholds and provenance.
          std::string y = "thresholds:\n";
          y += bounds_yaml("mean_kept_confidence", op.thresholds.mean_kept_confidence);
          y += bounds_yaml("kept_detections_per_frame", op.thresholds.kept_per_frame);
          y += bounds_yaml("low_confidence_share", op.thresholds.low_confidence_share);
          y += "source:\n";
          y += "  generator: calibrate_baseline\n";
          y += "  variant: " + v.name + "\n";
          y += "  sides: " + sides_yaml(v.sides) + "\n";
          y += "  clean_condition: " + cfg.clean_condition + "\n";
          y += "  calibration_images: " + fmt(split.calibration.size()) + "\n";
          y += "  held_out_images: " + fmt(split.held_out.size()) + "\n";
          y += "  split_file: results/calibration/split.csv\n";
          y += std::string("  pool_calibration_split: ") +
            (v.pool_calibration_split ? "true" : "false") + "\n";
          y += "  pool_images: " + fmt(pool.size()) + "\n";
          y += "  seed: " + std::to_string(seed) + "\n";
          y += "  resampled_windows: " + fmt(cfg.settings.resampled_windows) + "\n";
          y += "  tail_count: " + fmt(op.cv.tails.degraded) + "\n";
          y += "  unsafe_tail_count: " + fmt(op.cv.tails.unsafe) + "\n";
          y += "  target_not_nominal: " + fmt(target) + "\n";
          y += "  cv_not_nominal: " + fmt(op.cv.not_nominal) + "\n";
          y += "  cv_unsafe: " + fmt(op.cv.unsafe) + "\n";
          y += "  window_frames: " + fmt(params.window_frames) + "\n";
          y += "  temperature: " + fmt(params.signals.temperature) + "\n";
          y += "  keep_threshold: " + fmt(params.signals.keep_threshold) + "\n";
          y += "  min_score: " + fmt(params.signals.min_score) + "\n";
          y += "  k_up: " + fmt(params.hysteresis.k_up) + "\n";
          y += "  k_down: " + fmt(params.hysteresis.k_down) + "\n";
          y += "  replay_sha256:\n";
          y += "    " + cfg.clean_condition + ": " + manifest_sha(manifest, cfg.clean_condition) +
            "\n";
          if (v.pool_calibration_split) {
            y += "    " + cfg.calibration_split_condition + ": " +
              manifest_sha(manifest, cfg.calibration_split_condition) + "\n";
          }
          if (is_baseline) {
            baseline_yaml = std::string(
              "# Signal thresholds of the confidence monitor (milestone 7, brief section 6.5).\n"
              "# Generated by calibrate_baseline from config/calibration.yaml and\n"
              "# config/monitor.yaml; do not edit by hand. test_baseline_replay_data\n"
              "# recomputes every threshold from the committed replay data and fails if\n"
              "# any differs. Only clean images were used: the calibration half of the\n"
              "# evaluation clean images (results/calibration/split.csv) and, if\n"
              "# pool_calibration_split is true, the 250-image calibration split. The rule\n"
              "# is in docs/DECISIONS.md (39-45).\n"
              "#\n"
              "# Keys are the MonitorState.msg field names. A band's low and high are\n"
              "# both optional; a value below low or above high breaches.\n") + y;
          }
          // Every variant at the baseline target, for the delay comparison of
          // milestone 8 (run_step_streams). Not read by the monitor.
          variant_yaml[v.name] =
            "# Signal thresholds of calibration variant " + v.name + " at the\n"
            "# baseline target (target_not_nominal in config/calibration.yaml).\n"
            "# Generated by calibrate_baseline; do not edit by hand. Read by\n"
            "# run_step_streams to compare variants (milestone 8); the monitor\n"
            "# itself uses config/baseline.yaml only. docs/DECISIONS.md 46, 49.\n" + y;
        }
      }
    }
    if (!baseline_yaml) {
      throw std::runtime_error("baseline variant was not calibrated");
    }

    // signal_separation.csv: how far each condition's windows move from
    // clean windows of the same held-out images, before any threshold or
    // hysteresis (window size of the baseline variant).
    std::string sep = "condition,severity,signal,mean,auc_lower,auc_higher\n";
    {
      const cm::SignalParams & sp = settings.signals;
      const std::size_t w = settings.window_frames;
      const auto values = [](const std::vector<cm::Signals> & ws, int signal) {
          std::vector<double> out;
          for (const cm::Signals & s : ws) {
            const std::optional<double> x = signal == 1 ? s.mean_kept_confidence :
              signal == 2 ? std::optional<double>(s.kept_per_frame) : s.low_confidence_share;
            if (x) {
              out.push_back(*x);
            }
          }
          return out;
        };
      const std::vector<cm::Signals> clean_windows = cm::resample_windows(
        held_out.front().second, w, sp, cfg.separation_windows, cm::derive_seed(seed, 5));
      const char * names[] = {"", "mean_kept_confidence", "kept_detections_per_frame",
        "low_confidence_share"};
      for (const auto & [condition, frames] : held_out) {
        // Same seed: the k-th window holds the same images in every condition.
        const std::vector<cm::Signals> ws = cm::resample_windows(
          frames, w, sp, cfg.separation_windows, cm::derive_seed(seed, 5));
        for (int s = 1; s <= 3; ++s) {
          const std::vector<double> a = values(clean_windows, s);
          const std::vector<double> b = values(ws, s);
          double mean = 0.0;
          for (const double x : b) {
            mean += x;
          }
          mean /= static_cast<double>(b.size());
          const double lower = cm::alarm_auc(a, b, false);
          sep += condition + "," + std::to_string(cm::condition_severity(condition)) + "," +
            names[s] + "," + fmt(mean) + "," + fmt(lower) + "," + fmt(cm::alarm_auc(a, b, true)) +
            "\n";
        }
      }
    }

    write_file(results + "/operating_curve.csv", curve);
    write_file(results + "/signal_separation.csv", sep);
    write_file(args["--baseline-out"], *baseline_yaml);
    std::filesystem::create_directories(results + "/thresholds");
    for (const auto & [name, text] : variant_yaml) {
      write_file(results + "/thresholds/" + name + ".yaml", text);
    }
    std::cerr << "calibrate_baseline: wrote " << args["--baseline-out"] << " and " << results <<
      "/{split,operating_curve,signal_separation}.csv and thresholds/\n";
  } catch (const std::exception & e) {
    std::cerr << "calibrate_baseline: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
