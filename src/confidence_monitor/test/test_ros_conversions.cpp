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

// Message conversions (brief section 7, milestone 6): xyxy <-> center/size,
// replay Frame <-> Detection2DArray, and core output -> MonitorState.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <set>
#include <string>
#include <vector>

#include "confidence_monitor/replay_reader.hpp"
#include "confidence_monitor/ros_conversions.hpp"

namespace cm = confidence_monitor;
using confidence_monitor_msgs::msg::MonitorState;
using vision_msgs::msg::Detection2D;
using vision_msgs::msg::Detection2DArray;
using vision_msgs::msg::ObjectHypothesisWithPose;

namespace
{

const std::set<std::string> kDriving = {"1", "2", "3", "4", "6", "8", "10", "13"};

ObjectHypothesisWithPose hypothesis(const std::string & class_id, double score)
{
  ObjectHypothesisWithPose h;
  h.hypothesis.class_id = class_id;
  h.hypothesis.score = score;
  return h;
}

Detection2D detection(std::vector<ObjectHypothesisWithPose> results)
{
  Detection2D d;
  d.results = std::move(results);
  return d;
}

std_msgs::msg::Header header_at(std::int32_t sec, std::uint32_t nanosec)
{
  std_msgs::msg::Header h;
  h.stamp.sec = sec;
  h.stamp.nanosec = nanosec;
  h.frame_id = "camera";
  return h;
}

}  // namespace

TEST(BoxConversion, XyxyToCenterSizeByHand)
{
  const auto b = cm::to_bounding_box_2d(cm::BoundingBox{10.0, 20.0, 50.0, 80.0});
  EXPECT_DOUBLE_EQ(b.center.position.x, 30.0);
  EXPECT_DOUBLE_EQ(b.center.position.y, 50.0);
  EXPECT_DOUBLE_EQ(b.center.theta, 0.0);
  EXPECT_DOUBLE_EQ(b.size_x, 40.0);
  EXPECT_DOUBLE_EQ(b.size_y, 60.0);
}

TEST(BoxConversion, CenterSizeToXyxyByHand)
{
  vision_msgs::msg::BoundingBox2D b;
  b.center.position.x = 30.0;
  b.center.position.y = 50.0;
  b.size_x = 40.0;
  b.size_y = 60.0;
  const cm::BoundingBox box = cm::to_xyxy(b);
  EXPECT_DOUBLE_EQ(box.x_min, 10.0);
  EXPECT_DOUBLE_EQ(box.y_min, 20.0);
  EXPECT_DOUBLE_EQ(box.x_max, 50.0);
  EXPECT_DOUBLE_EQ(box.y_max, 80.0);
}

TEST(BoxConversion, ZeroSizeBoxRoundTrips)
{
  const cm::BoundingBox box = cm::to_xyxy(cm::to_bounding_box_2d({5.0, 7.0, 5.0, 7.0}));
  EXPECT_DOUBLE_EQ(box.x_min, 5.0);
  EXPECT_DOUBLE_EQ(box.x_max, 5.0);
  EXPECT_DOUBLE_EQ(box.y_min, 7.0);
  EXPECT_DOUBLE_EQ(box.y_max, 7.0);
}

// Every committed clean evaluation frame survives Frame -> message -> Frame.
// Scores and class ids come back exactly; box corners within rounding of the
// center/size arithmetic (the monitor never reads boxes).
TEST(FrameConversion, CommittedCleanFramesRoundTrip)
{
  const auto frames = cm::read_replay_condition(PCM_REPLAY_DATA_DIR, "evaluation/clean");
  ASSERT_EQ(frames.size(), 750u);
  std::size_t n_detections = 0;
  for (const cm::ReplayFrame & rf : frames) {
    const cm::Frame & in = rf.frame;
    const Detection2DArray msg = cm::to_detection_array(in, header_at(3, 4));
    ASSERT_EQ(msg.detections.size(), in.detections.size());
    EXPECT_EQ(msg.header.frame_id, "camera");
    const cm::InputConversion out = cm::from_detection_array(msg, kDriving, in.index);
    ASSERT_TRUE(out.error.empty()) << out.error;
    EXPECT_EQ(out.n_filtered, 0u);
    EXPECT_EQ(out.frame.index, in.index);
    ASSERT_EQ(out.frame.detections.size(), in.detections.size());
    for (std::size_t i = 0; i < in.detections.size(); ++i) {
      const cm::Detection & a = in.detections[i];
      const cm::Detection & b = out.frame.detections[i];
      EXPECT_EQ(b.class_id, a.class_id);
      EXPECT_EQ(b.score, a.score);  // exact: double in, float64 out
      // Coordinates are below 1e4 pixels; 1e-9 is far below a pixel.
      EXPECT_NEAR(b.box.x_min, a.box.x_min, 1e-9);
      EXPECT_NEAR(b.box.y_min, a.box.y_min, 1e-9);
      EXPECT_NEAR(b.box.x_max, a.box.x_max, 1e-9);
      EXPECT_NEAR(b.box.y_max, a.box.y_max, 1e-9);
    }
    n_detections += in.detections.size();
  }
  EXPECT_EQ(n_detections, 12474u);  // DECISIONS 6
}

TEST(FrameConversion, EmptyMessageIsAnEmptyFrame)
{
  const cm::InputConversion out = cm::from_detection_array(Detection2DArray{}, kDriving, 7);
  EXPECT_TRUE(out.error.empty());
  EXPECT_EQ(out.frame.index, 7u);
  EXPECT_TRUE(out.frame.detections.empty());
}

TEST(FrameConversion, ClassFilterDropsOtherClasses)
{
  Detection2DArray msg;
  msg.detections.push_back(detection({hypothesis("3", 0.9)}));    // car: kept
  msg.detections.push_back(detection({hypothesis("44", 0.8)}));   // bottle: dropped
  msg.detections.push_back(detection({hypothesis("car", 0.7)}));  // a name, not in filter
  msg.detections.push_back(detection({hypothesis("13", 0.6)}));   // stop sign: kept
  const cm::InputConversion out = cm::from_detection_array(msg, kDriving, 0);
  ASSERT_TRUE(out.error.empty());
  EXPECT_EQ(out.n_filtered, 2u);
  ASSERT_EQ(out.frame.detections.size(), 2u);
  EXPECT_EQ(out.frame.detections[0].class_id, 3);
  EXPECT_DOUBLE_EQ(out.frame.detections[0].score, 0.9);
  EXPECT_EQ(out.frame.detections[1].class_id, 13);
}

TEST(FrameConversion, NonNumericClassIdInFilterIsKeptWithIdMinusOne)
{
  Detection2DArray msg;
  msg.detections.push_back(detection({hypothesis("car", 0.7)}));
  msg.detections.push_back(detection({hypothesis("3x", 0.6)}));
  const cm::InputConversion out = cm::from_detection_array(msg, {"car", "3x"}, 0);
  ASSERT_TRUE(out.error.empty());
  ASSERT_EQ(out.frame.detections.size(), 2u);
  EXPECT_EQ(out.frame.detections[0].class_id, -1);
  EXPECT_EQ(out.frame.detections[1].class_id, -1);
}

TEST(FrameConversion, HighestScoringHypothesisWinsFirstOnTie)
{
  Detection2DArray msg;
  // Best is a bottle, so the detection is filtered even though "3" is listed.
  msg.detections.push_back(detection({hypothesis("3", 0.4), hypothesis("44", 0.6)}));
  // Best is a car.
  msg.detections.push_back(detection({hypothesis("44", 0.2), hypothesis("3", 0.5)}));
  // Tie: the first hypothesis wins.
  msg.detections.push_back(detection({hypothesis("1", 0.5), hypothesis("3", 0.5)}));
  const cm::InputConversion out = cm::from_detection_array(msg, kDriving, 0);
  ASSERT_TRUE(out.error.empty());
  EXPECT_EQ(out.n_filtered, 1u);
  ASSERT_EQ(out.frame.detections.size(), 2u);
  EXPECT_EQ(out.frame.detections[0].class_id, 3);
  EXPECT_DOUBLE_EQ(out.frame.detections[0].score, 0.5);
  EXPECT_EQ(out.frame.detections[1].class_id, 1);
}

TEST(FrameConversion, ScoreBoundsAreValid)
{
  Detection2DArray msg;
  msg.detections.push_back(detection({hypothesis("1", 0.0)}));
  msg.detections.push_back(detection({hypothesis("1", 1.0)}));
  const cm::InputConversion out = cm::from_detection_array(msg, kDriving, 0);
  EXPECT_TRUE(out.error.empty());
  EXPECT_EQ(out.frame.detections.size(), 2u);
}

TEST(FrameConversion, MalformedMessagesAreRejectedWhole)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  struct Case
  {
    std::vector<ObjectHypothesisWithPose> results;
    std::string error;
  };
  const std::vector<Case> cases = {
    {{}, "has no hypothesis"},
    {{hypothesis("1", 1.5)}, "outside [0, 1]"},
    {{hypothesis("1", -0.1)}, "outside [0, 1]"},
    {{hypothesis("1", nan)}, "outside [0, 1]"},
    {{hypothesis("1", inf)}, "outside [0, 1]"},
    // A bad score is an error even on a class the filter would drop.
    {{hypothesis("44", 2.0)}, "outside [0, 1]"},
    // ... and even when it is not the best hypothesis.
    {{hypothesis("1", 0.9), hypothesis("2", nan)}, "outside [0, 1]"},
  };
  for (const Case & c : cases) {
    Detection2DArray msg;
    msg.detections.push_back(detection({hypothesis("1", 0.9)}));  // a good one first
    msg.detections.push_back(detection(c.results));
    const cm::InputConversion out = cm::from_detection_array(msg, kDriving, 0);
    EXPECT_NE(out.error.find("detection 1 "), std::string::npos) << out.error;
    EXPECT_NE(out.error.find(c.error), std::string::npos) << out.error;
    EXPECT_TRUE(out.frame.detections.empty());
  }
}

TEST(StateConversion, FullOutputMapsFieldByField)
{
  cm::MonitorOutput o;
  o.state = cm::State::kDegraded;
  o.cause = cm::Cause::kKeptPerFrame;
  o.signals = cm::Signals{30, 0.75, 4.2, 0.45};
  o.window_size = 30;
  o.frames_in_state = 12;
  o.reason = "S2 4.200 outside degraded band";
  const MonitorState msg = cm::to_monitor_state(o, header_at(12, 345));
  EXPECT_EQ(msg.header.stamp.sec, 12);
  EXPECT_EQ(msg.header.stamp.nanosec, 345u);
  EXPECT_EQ(msg.header.frame_id, "camera");
  EXPECT_EQ(msg.state, MonitorState::DEGRADED);
  EXPECT_EQ(msg.cause, MonitorState::CAUSE_KEPT_DETECTIONS_PER_FRAME);
  EXPECT_DOUBLE_EQ(msg.mean_kept_confidence, 0.75);
  EXPECT_DOUBLE_EQ(msg.kept_detections_per_frame, 4.2);
  EXPECT_DOUBLE_EQ(msg.low_confidence_share, 0.45);
  EXPECT_EQ(msg.window_size, 30u);
  EXPECT_EQ(msg.frames_in_state, 12u);
  EXPECT_EQ(msg.reason, o.reason);
}

TEST(StateConversion, EveryStateAndCauseMaps)
{
  const std::vector<std::pair<cm::State, std::uint8_t>> states = {
    {cm::State::kNoInput, MonitorState::NO_INPUT},
    {cm::State::kNominal, MonitorState::NOMINAL},
    {cm::State::kDegraded, MonitorState::DEGRADED},
    {cm::State::kUnsafe, MonitorState::UNSAFE}};
  for (const auto & [state, value] : states) {
    cm::MonitorOutput o;
    o.state = state;
    EXPECT_EQ(cm::to_monitor_state(o, std_msgs::msg::Header()).state, value);
  }
  const std::vector<std::pair<cm::Cause, std::uint8_t>> causes = {
    {cm::Cause::kNone, MonitorState::CAUSE_NONE},
    {cm::Cause::kMeanKeptConfidence, MonitorState::CAUSE_MEAN_KEPT_CONFIDENCE},
    {cm::Cause::kKeptPerFrame, MonitorState::CAUSE_KEPT_DETECTIONS_PER_FRAME},
    {cm::Cause::kLowConfidenceShare, MonitorState::CAUSE_LOW_CONFIDENCE_SHARE}};
  for (const auto & [cause, value] : causes) {
    cm::MonitorOutput o;
    o.cause = cause;
    EXPECT_EQ(cm::to_monitor_state(o, std_msgs::msg::Header()).cause, value);
  }
}

TEST(StateConversion, EmptySignalsArePublishedAsNan)
{
  cm::MonitorOutput none;  // no frame yet: no signals at all
  const MonitorState a = cm::to_monitor_state(none, std_msgs::msg::Header());
  EXPECT_TRUE(std::isnan(a.mean_kept_confidence));
  EXPECT_TRUE(std::isnan(a.kept_detections_per_frame));
  EXPECT_TRUE(std::isnan(a.low_confidence_share));

  cm::MonitorOutput empty;  // frames, but nothing scored or kept
  empty.signals = cm::Signals{5, std::nullopt, 0.0, std::nullopt};
  const MonitorState b = cm::to_monitor_state(empty, std_msgs::msg::Header());
  EXPECT_TRUE(std::isnan(b.mean_kept_confidence));
  EXPECT_EQ(b.kept_detections_per_frame, 0.0);
  EXPECT_TRUE(std::isnan(b.low_confidence_share));
}

TEST(StateConversion, FramesInStateSaturates)
{
  cm::MonitorOutput o;
  o.frames_in_state = static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max()) + 5;
  EXPECT_EQ(
    cm::to_monitor_state(o, std_msgs::msg::Header()).frames_in_state,
    std::numeric_limits<std::uint32_t>::max());
}
