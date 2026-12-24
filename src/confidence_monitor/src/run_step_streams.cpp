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

// run_step_streams: plays the held-out step streams of milestone 8 through
// the monitor and writes the state after every frame, for each calibration
// variant listed in config/evaluation.yaml. A stream is a random order of
// the held-out clean images (the split of config/calibration.yaml): the
// first clean_frames clean, the rest under one condition, so the input
// turns bad at a known frame while the scenes keep changing. The output
// holds the monitor's view only; tools/evaluate_monitor.py joins the
// replay's ground truth by frame_index. Same inputs give byte-identical
// output.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <fstream>
#include <iostream>
#include <locale>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "confidence_monitor/calibration.hpp"
#include "confidence_monitor/config.hpp"
#include "confidence_monitor/replay_reader.hpp"

namespace cm = confidence_monitor;

namespace
{

constexpr const char * kUsage =
  "usage: run_step_streams --params FILE --calibration FILE --evaluation FILE\n"
  "                        --thresholds-dir DIR --replay-dir DIR --output FILE\n"
  "\n"
  "  --params          ROS 2 parameter file with monitor_node's parameters\n"
  "                    (config/monitor.yaml)\n"
  "  --calibration     split, variants and baseline variant\n"
  "                    (config/calibration.yaml)\n"
  "  --evaluation      step streams to play (config/evaluation.yaml)\n"
  "  --thresholds-dir  one <variant>.yaml per variant, written by\n"
  "                    calibrate_baseline (results/calibration/thresholds)\n"
  "  --replay-dir      folder with the exported replay CSVs (data/replay)\n"
  "  --output          CSV file to write\n";

bool parse_args(int argc, char ** argv, std::map<std::string, std::string> & args)
{
  const std::vector<std::string> names = {
    "--params", "--calibration", "--evaluation", "--thresholds-dir", "--replay-dir",
    "--output"};
  for (int i = 1; i < argc; i += 2) {
    const std::string name = argv[i];
    if (name == "-h" || name == "--help") {
      return false;
    }
    if (std::find(names.begin(), names.end(), name) == names.end()) {
      std::cerr << "run_step_streams: unknown option " << name << "\n";
      return false;
    }
    if (i + 1 >= argc) {
      std::cerr << "run_step_streams: " << name << " needs a value\n";
      return false;
    }
    if (!args.emplace(name, argv[i + 1]).second) {
      std::cerr << "run_step_streams: " << name << " given twice\n";
      return false;
    }
  }
  for (const std::string & n : names) {
    if (args.count(n) == 0) {
      std::cerr << "run_step_streams: missing " << n << "\n";
      return false;
    }
  }
  return true;
}

const cm::CalibrationVariant & find_variant(
  const cm::CalibrationConfig & cfg, const std::string & name)
{
  for (const cm::CalibrationVariant & v : cfg.variants) {
    if (v.name == name) {
      return v;
    }
  }
  throw std::runtime_error("variant " + name + " is not in the calibration config");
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
    const cm::CalibrationConfig cal = cm::load_calibration_config(args["--calibration"]);
    const cm::EvaluationConfig ev = cm::load_evaluation_config(args["--evaluation"]);
    const std::string & replay_dir = args["--replay-dir"];

    if (std::find(ev.variants.begin(), ev.variants.end(), cal.baseline_variant) ==
      ev.variants.end())
    {
      throw std::runtime_error(
              "evaluation variants must include the baseline variant " + cal.baseline_variant);
    }
    std::vector<cm::MonitorParams> params;
    for (const std::string & name : ev.variants) {
      cm::MonitorParams p = settings;
      p.window_frames = find_variant(cal, name).window_frames;
      p.thresholds = cm::load_thresholds(args["--thresholds-dir"] + "/" + name + ".yaml");
      if (name == cal.baseline_variant && p.window_frames != settings.window_frames) {
        throw std::runtime_error("baseline variant window differs from " + args["--params"]);
      }
      cm::validate(p);
      params.push_back(p);
    }

    // Same split as calibrate_baseline: the held-out half was never used
    // to set a threshold.
    const std::vector<cm::ReplayFrame> clean =
      cm::read_replay_condition(replay_dir, cal.clean_condition);
    const cm::ImageSplit split = cm::split_images(
      clean.size(), cal.calibration_images, cm::derive_seed(cal.settings.seed, 1));
    const std::size_t length = ev.clean_frames + ev.corrupted_frames;
    if (length > split.held_out.size()) {
      throw std::runtime_error(
              "clean_frames + corrupted_frames (" + std::to_string(length) +
              ") is more than the " + std::to_string(split.held_out.size()) +
              " held-out images");
    }
    const cm::FramePool clean_pool = cm::make_pool(clean, split.held_out);

    std::ostringstream csv;
    csv.imbue(std::locale::classic());  // integers without digit grouping
    csv << "condition,stream,position,frame_index";
    for (const std::string & name : ev.variants) {
      csv << ",state_" << name;
    }
    csv << "\n";

    for (const std::string & condition : ev.conditions) {
      const std::vector<cm::ReplayFrame> frames =
        cm::read_replay_condition(replay_dir, condition);
      if (frames.size() != clean.size()) {
        throw std::runtime_error(condition + " does not have the clean condition's frames");
      }
      for (std::size_t i = 0; i < frames.size(); ++i) {
        if (frames[i].frame.image_id != clean[i].frame.image_id) {
          throw std::runtime_error(condition + " frame " + std::to_string(i) + " is another image");
        }
      }
      const cm::FramePool after = cm::make_pool(frames, split.held_out);
      for (std::size_t s = 0; s < ev.streams; ++s) {
        std::vector<std::size_t> order = cm::stream_order(split.held_out.size(), ev.seed, s);
        order.resize(length);
        std::vector<std::vector<cm::State>> states;
        for (const cm::MonitorParams & p : params) {
          states.push_back(
            cm::play_step_stream(p, clean_pool, after, order, ev.clean_frames, ev.period_ns));
        }
        for (std::size_t k = 0; k < length; ++k) {
          csv << condition << "," << s << "," << k << "," << split.held_out[order[k]];
          for (const std::vector<cm::State> & st : states) {
            csv << "," << cm::to_string(st[k]);
          }
          csv << "\n";
        }
      }
      std::cerr << "run_step_streams: " << condition << ", " << ev.streams << " streams\n";
    }

    std::ofstream file(args["--output"], std::ios::binary | std::ios::trunc);
    file << csv.str();
    file.close();
    if (!file) {
      std::cerr << "run_step_streams: could not write " << args["--output"] << "\n";
      return 1;
    }
  } catch (const std::exception & e) {
    std::cerr << "run_step_streams: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
