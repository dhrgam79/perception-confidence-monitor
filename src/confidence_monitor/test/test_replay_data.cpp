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
#include <string>
#include <vector>

#include "confidence_monitor/replay_reader.hpp"

// Reads every committed replay file in data/replay/ (milestone 2) and checks
// the reader against numbers recorded independently of this code:
//   rows             = "rows" per file in data/replay/manifest.json
//   rows - ignored   = n_det_t0.05 for the driving classes in
//                      detector-reliability v1.0 results/summary.csv
//   ground truth     = 3,791 driving objects in the evaluation split
// PCM_REPLAY_DATA_DIR is set by CMakeLists.txt to the repository's data/replay.

namespace
{

struct Expected
{
  const char * condition;
  std::size_t frames;
  std::size_t rows;          // manifest.json
  std::size_t not_ignored;   // summary.csv n_det_t0.05 (evaluation split only)
};

// The calibration split has no summary.csv row, so its not_ignored is 0 here
// and is not checked.
const std::vector<Expected> kExpected = {
  {"calibration/clean", 250, 3503, 0},
  {"evaluation/clean", 750, 12474, 10605},
  {"evaluation/gaussian_noise_1", 750, 12823, 10862},
  {"evaluation/gaussian_noise_2", 750, 13847, 11888},
  {"evaluation/gaussian_noise_3", 750, 15140, 13157},
  {"evaluation/gaussian_noise_4", 750, 15291, 13664},
  {"evaluation/gaussian_noise_5", 750, 12878, 11820},
  {"evaluation/fog_1", 750, 11763, 9818},
  {"evaluation/fog_2", 750, 11629, 9648},
  {"evaluation/fog_3", 750, 11474, 9452},
  {"evaluation/fog_4", 750, 11468, 9440},
  {"evaluation/fog_5", 750, 11263, 9198},
};

struct Totals
{
  std::size_t rows{0};
  std::size_t tp{0};
  std::size_t ignored{0};
  std::size_t empty_frames{0};
  std::int64_t n_gt{0};
};

Totals count(const std::vector<confidence_monitor::ReplayFrame> & frames)
{
  Totals totals;
  for (const auto & f : frames) {
    totals.rows += f.frame.detections.size();
    totals.n_gt += f.n_gt_driving;
    if (f.frame.detections.empty()) {
      ++totals.empty_frames;
    }
    for (const auto & label : f.labels) {
      totals.tp += label.tp ? 1 : 0;
      totals.ignored += label.ignored ? 1 : 0;
    }
  }
  return totals;
}

}  // namespace

TEST(ReplayData, EveryCommittedConditionReadsWithExpectedCounts)
{
  for (const Expected & e : kExpected) {
    SCOPED_TRACE(e.condition);
    const auto frames = confidence_monitor::read_replay_condition(
      PCM_REPLAY_DATA_DIR, e.condition);
    ASSERT_EQ(frames.size(), e.frames);
    const Totals t = count(frames);
    EXPECT_EQ(t.rows, e.rows);
    if (e.not_ignored > 0) {
      EXPECT_EQ(t.rows - t.ignored, e.not_ignored);
      EXPECT_EQ(t.n_gt, 3791);
    }
  }
}

TEST(ReplayData, CleanEvaluationMatchesMilestoneTwoCrossCheck)
{
  // Counts from the milestone 2 export cross-check (PR 1): 12,474 rows,
  // 3,452 TP, 1,869 crowd-ignored, and one image with no driving detections.
  const auto frames = confidence_monitor::read_replay_condition(
    PCM_REPLAY_DATA_DIR, "evaluation/clean");
  const Totals t = count(frames);
  EXPECT_EQ(t.rows, 12474u);
  EXPECT_EQ(t.tp, 3452u);
  EXPECT_EQ(t.ignored, 1869u);
  EXPECT_EQ(t.empty_frames, 1u);
  EXPECT_EQ(t.n_gt, 3791);

  // First row of the file, as written by the export.
  ASSERT_FALSE(frames.front().frame.detections.empty());
  EXPECT_EQ(frames.front().frame.image_id, 1296);
  EXPECT_EQ(frames.front().frame.detections.front().class_id, 1);
  EXPECT_DOUBLE_EQ(frames.front().frame.detections.front().score, 0.999440849);
}

TEST(ReplayData, ScoresRespectTheDetectorThreshold)
{
  // detector-reliability kept raw scores >= 0.05; nothing below may appear.
  for (const Expected & e : kExpected) {
    SCOPED_TRACE(e.condition);
    for (const auto & f :
      confidence_monitor::read_replay_condition(PCM_REPLAY_DATA_DIR, e.condition))
    {
      for (const auto & d : f.frame.detections) {
        ASSERT_GE(d.score, 0.05);
      }
    }
  }
}
