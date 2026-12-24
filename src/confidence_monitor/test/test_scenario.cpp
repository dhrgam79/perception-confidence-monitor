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

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "confidence_monitor/scenario.hpp"

using confidence_monitor::condition_severity;
using confidence_monitor::Detection;
using confidence_monitor::expand_scenario;
using confidence_monitor::Frame;
using confidence_monitor::frame_period_ns;
using confidence_monitor::Scenario;
using confidence_monitor::ScenarioFrame;
using confidence_monitor::Segment;
using confidence_monitor::validate;

namespace
{

// `n` frames whose index is their position and whose image id is base + position.
std::vector<Frame> make_condition(std::size_t n, std::int64_t base)
{
  std::vector<Frame> frames;
  for (std::size_t i = 0; i < n; ++i) {
    Frame f;
    f.index = i;
    f.image_id = base + static_cast<std::int64_t>(i);
    frames.push_back(f);
  }
  return frames;
}

Scenario make_scenario(const std::vector<Segment> & segments)
{
  Scenario s;
  s.name = "test";
  s.rate_hz = 10.0;
  s.segments = segments;
  return s;
}

}  // namespace

TEST(Scenario, SeverityIsTheNumberAfterTheLastUnderscore)
{
  EXPECT_EQ(condition_severity("evaluation/fog_3"), 3);
  EXPECT_EQ(condition_severity("evaluation/gaussian_noise_5"), 5);
  EXPECT_EQ(condition_severity("evaluation/clean"), 0);
  EXPECT_EQ(condition_severity("calibration/clean"), 0);
  EXPECT_EQ(condition_severity("fog_12"), 12);
  // No number after the last underscore: severity 0.
  EXPECT_EQ(condition_severity("evaluation/gaussian_noise"), 0);
  EXPECT_EQ(condition_severity("evaluation/fog_"), 0);
  EXPECT_EQ(condition_severity("evaluation/fog_3x"), 0);
  // An underscore in the folder name does not count.
  EXPECT_EQ(condition_severity("split_2/clean"), 0);
}

TEST(Scenario, FramePeriodIsRoundedToTheNanosecond)
{
  EXPECT_EQ(frame_period_ns(10.0), 100000000);
  EXPECT_EQ(frame_period_ns(3.0), 333333333);
  EXPECT_EQ(frame_period_ns(1.5), 666666667);
  EXPECT_EQ(frame_period_ns(1e9), 1);
  EXPECT_THROW(frame_period_ns(0.0), std::invalid_argument);
  EXPECT_THROW(frame_period_ns(-10.0), std::invalid_argument);
  EXPECT_THROW(frame_period_ns(std::nan("")), std::invalid_argument);
  EXPECT_THROW(
    frame_period_ns(std::numeric_limits<double>::infinity()), std::invalid_argument);
  EXPECT_THROW(frame_period_ns(1e10), std::invalid_argument);   // 0.1 ns rounds to 0
  EXPECT_THROW(frame_period_ns(1e-12), std::invalid_argument);  // far too long
}

TEST(Scenario, ValidateRejectsScenariosThatCannotBePlayed)
{
  EXPECT_NO_THROW(validate(make_scenario({{"a", 1}})));
  Scenario s = make_scenario({{"a", 1}});
  s.name.clear();
  EXPECT_THROW(validate(s), std::invalid_argument);
  s = make_scenario({{"a", 1}});
  s.rate_hz = 0.0;
  EXPECT_THROW(validate(s), std::invalid_argument);
  s.rate_hz = std::numeric_limits<double>::infinity();
  EXPECT_THROW(validate(s), std::invalid_argument);
  EXPECT_THROW(validate(make_scenario({})), std::invalid_argument);
  EXPECT_THROW(validate(make_scenario({{"", 1}})), std::invalid_argument);
  EXPECT_THROW(validate(make_scenario({{"a", 1}, {"b", 0}})), std::invalid_argument);
}

TEST(Scenario, SegmentsContinueFromTheScenarioPosition)
{
  const std::map<std::string, std::vector<Frame>> conditions = {
    {"split/a", make_condition(10, 100)},
    {"split/b_2", make_condition(10, 200)},
  };
  const auto out = expand_scenario(
    make_scenario({{"split/a", 3}, {"split/b_2", 4}, {"split/a", 2}}), conditions);
  ASSERT_EQ(out.size(), 9u);
  const std::vector<std::size_t> segment = {0, 0, 0, 1, 1, 1, 1, 2, 2};
  const std::vector<std::int64_t> image = {100, 101, 102, 203, 204, 205, 206, 107, 108};
  for (std::size_t i = 0; i < out.size(); ++i) {
    SCOPED_TRACE(i);
    EXPECT_EQ(out[i].step, i);
    EXPECT_EQ(out[i].segment, segment[i]);
    EXPECT_EQ(out[i].frame.index, i);
    EXPECT_EQ(out[i].frame.image_id, image[i]);
    EXPECT_EQ(out[i].condition, segment[i] == 1 ? "split/b_2" : "split/a");
    EXPECT_EQ(out[i].severity, segment[i] == 1 ? 2 : 0);
  }
}

TEST(Scenario, PositionWrapsAroundAtTheEndOfACondition)
{
  const std::map<std::string, std::vector<Frame>> conditions = {
    {"short", make_condition(4, 0)},
  };
  const auto out = expand_scenario(make_scenario({{"short", 10}}), conditions);
  ASSERT_EQ(out.size(), 10u);
  for (std::size_t i = 0; i < out.size(); ++i) {
    EXPECT_EQ(out[i].step, i);
    EXPECT_EQ(out[i].frame.index, i % 4) << "step " << i;
  }
}

TEST(Scenario, DetectionsAreCopiedUnchanged)
{
  std::vector<Frame> frames = make_condition(2, 0);
  Detection d;
  d.class_id = 3;
  d.score = 0.75;
  d.box = {1.0, 2.0, 3.0, 4.0};
  frames[1].detections = {d, d};
  const auto out = expand_scenario(make_scenario({{"c", 2}}), {{"c", frames}});
  ASSERT_EQ(out.size(), 2u);
  EXPECT_TRUE(out[0].frame.detections.empty());
  ASSERT_EQ(out[1].frame.detections.size(), 2u);
  EXPECT_EQ(out[1].frame.detections[1].class_id, 3);
  EXPECT_EQ(out[1].frame.detections[1].score, 0.75);
  EXPECT_EQ(out[1].frame.detections[1].box.y_max, 4.0);
}

TEST(Scenario, MissingOrEmptyConditionsAreErrors)
{
  const std::map<std::string, std::vector<Frame>> conditions = {
    {"full", make_condition(3, 0)},
    {"empty", {}},
  };
  EXPECT_THROW(
    expand_scenario(make_scenario({{"full", 1}, {"absent", 1}}), conditions),
    std::invalid_argument);
  EXPECT_THROW(expand_scenario(make_scenario({{"empty", 1}}), conditions), std::invalid_argument);
  EXPECT_THROW(expand_scenario(make_scenario({}), conditions), std::invalid_argument);
}
