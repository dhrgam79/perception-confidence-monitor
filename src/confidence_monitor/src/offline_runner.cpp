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


// offline_runner: runs the monitor core over a replay scenario without ROS
// and writes one CSV row per frame (brief section 7, milestone 5). Same
// inputs give byte-identical output.

#include <exception>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "confidence_monitor/config.hpp"
#include "confidence_monitor/offline_run.hpp"
#include "confidence_monitor/replay_reader.hpp"
#include "confidence_monitor/scenario.hpp"

namespace
{

constexpr const char * kUsage =
  "usage: offline_runner --params FILE --thresholds FILE --scenario FILE\n"
  "                      --replay-dir DIR --output FILE\n"
  "\n"
  "  --params      ROS 2 parameter file with monitor_node's parameters\n"
  "                (config/monitor.yaml)\n"
  "  --thresholds  signal bands (config/baseline_provisional.yaml until\n"
  "                milestone 7 writes config/baseline.yaml)\n"
  "  --scenario    scenario file (config/scenarios/*.yaml)\n"
  "  --replay-dir  folder with the exported replay CSVs (data/replay)\n"
  "  --output      CSV file to write, or - for standard output\n";

// Every option is required and takes one value; nothing has a default, so
// no path or parameter is hidden in the code (brief section 5).
bool parse_args(int argc, char ** argv, std::map<std::string, std::string> & args)
{
  const std::vector<std::string> names = {
    "--params", "--thresholds", "--scenario", "--replay-dir", "--output"};
  for (int i = 1; i < argc; i += 2) {
    const std::string name = argv[i];
    if (name == "-h" || name == "--help") {
      return false;
    }
    bool known = false;
    for (const std::string & n : names) {
      known = known || n == name;
    }
    if (!known) {
      std::cerr << "offline_runner: unknown option " << name << "\n";
      return false;
    }
    if (i + 1 >= argc) {
      std::cerr << "offline_runner: " << name << " needs a value\n";
      return false;
    }
    if (!args.emplace(name, argv[i + 1]).second) {
      std::cerr << "offline_runner: " << name << " given twice\n";
      return false;
    }
  }
  for (const std::string & n : names) {
    if (args.count(n) == 0) {
      std::cerr << "offline_runner: missing " << n << "\n";
      return false;
    }
  }
  return true;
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
    namespace cm = confidence_monitor;
    const cm::MonitorParams params =
      cm::load_monitor_params(args["--params"], args["--thresholds"]);
    const cm::Scenario scenario = cm::load_scenario(args["--scenario"]);
    const std::vector<cm::ScenarioFrame> frames =
      cm::load_scenario_frames(scenario, args["--replay-dir"]);

    // Build the whole CSV first, so a failure never leaves half a file.
    std::ostringstream csv;
    cm::write_offline_csv(params, frames, cm::frame_period_ns(scenario.rate_hz), csv);

    const std::string & output = args["--output"];
    if (output == "-") {
      std::cout << csv.str() << std::flush;
      if (!std::cout) {
        std::cerr << "offline_runner: could not write to standard output\n";
        return 1;
      }
    } else {
      std::ofstream file(output, std::ios::binary | std::ios::trunc);
      file << csv.str();
      file.close();
      if (!file) {
        std::cerr << "offline_runner: could not write " << output << "\n";
        return 1;
      }
      std::cerr << "offline_runner: " << scenario.name << ", " << frames.size() <<
        " frames -> " << output << "\n";
    }
  } catch (const std::exception & e) {
    std::cerr << "offline_runner: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
