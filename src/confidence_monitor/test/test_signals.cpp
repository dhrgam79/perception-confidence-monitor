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
#include <limits>
#include <stdexcept>
#include <vector>

#include "confidence_monitor/signals.hpp"

using confidence_monitor::calibrate_score;
using confidence_monitor::compute_signals;
using confidence_monitor::Detection;
using confidence_monitor::Frame;
using confidence_monitor::FrameSummary;
using confidence_monitor::RollingWindow;
using confidence_monitor::SignalParams;
using confidence_monitor::Signals;
using confidence_monitor::SignalWindow;
using confidence_monitor::summarize_frame;
using confidence_monitor::validate;

namespace
{

Frame make_frame(const std::vector<double> & scores)
{
  Frame frame;
  for (const double score : scores) {
    Detection detection;
    detection.score = score;
    frame.detections.push_back(detection);
  }
  return frame;
}

// T = 1 keeps scores unchanged, so every expected value below is plain arithmetic.
constexpr SignalParams kIdentity{1.0, 0.3, 0.05};

}  // namespace

// ---- Temperature scaling -------------------------------------------------

TEST(CalibrateScore, TemperatureOneIsExactIdentity)
{
  for (const double p : {0.0, 0.05, 0.3, 0.5, 0.999, 1.0}) {
    EXPECT_EQ(calibrate_score(p, 1.0), p);
  }
}

TEST(CalibrateScore, HandComputedValues)
{
  // logit(0.8) = ln 4; ln 4 / 2 = ln 2; sigmoid(ln 2) = 2 / 3.
  EXPECT_NEAR(calibrate_score(0.8, 2.0), 2.0 / 3.0, 1e-12);
  // logit(0.2) = -ln 4 -> sigmoid(-ln 2) = 1 / 3.
  EXPECT_NEAR(calibrate_score(0.2, 2.0), 1.0 / 3.0, 1e-12);
  // logit(0.9) = ln 9; ln 9 / 0.5 = ln 81; sigmoid(ln 81) = 81 / 82.
  EXPECT_NEAR(calibrate_score(0.9, 0.5), 81.0 / 82.0, 1e-12);
  // p = 0.5 is the fixed point for any T.
  EXPECT_NEAR(calibrate_score(0.5, 1.043), 0.5, 1e-15);
}

TEST(CalibrateScore, EndpointsMapToThemselves)
{
  EXPECT_EQ(calibrate_score(0.0, 1.043), 0.0);
  EXPECT_EQ(calibrate_score(1.0, 1.043), 1.0);
}

TEST(CalibrateScore, IsMonotonicAndSymmetricAtDetectorReliabilityTemperature)
{
  const double t = 1.043;
  double previous = 0.0;
  for (int i = 1; i < 100; ++i) {
    const double p = i / 100.0;
    const double c = calibrate_score(p, t);
    EXPECT_GT(c, previous) << "p = " << p;
    EXPECT_NEAR(calibrate_score(1.0 - p, t), 1.0 - c, 1e-12) << "p = " << p;
    previous = c;
  }
}

TEST(CalibrateScore, RejectsInvalidInput)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(calibrate_score(-0.1, 1.0), std::invalid_argument);
  EXPECT_THROW(calibrate_score(1.1, 1.0), std::invalid_argument);
  EXPECT_THROW(calibrate_score(nan, 1.0), std::invalid_argument);
  EXPECT_THROW(calibrate_score(0.5, 0.0), std::invalid_argument);
  EXPECT_THROW(calibrate_score(0.5, -1.0), std::invalid_argument);
  EXPECT_THROW(calibrate_score(0.5, nan), std::invalid_argument);
}

// ---- Parameters ------------------------------------------------------------

TEST(SignalParams, ValidateRejectsBadValues)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_NO_THROW(validate(kIdentity));
  EXPECT_NO_THROW(validate(SignalParams{1.043, 0.3, 0.3}));  // min == keep is allowed
  EXPECT_THROW(validate(SignalParams{0.0, 0.3, 0.05}), std::invalid_argument);
  EXPECT_THROW(validate(SignalParams{inf, 0.3, 0.05}), std::invalid_argument);
  EXPECT_THROW(validate(SignalParams{nan, 0.3, 0.05}), std::invalid_argument);
  EXPECT_THROW(validate(SignalParams{1.0, 0.3, -0.01}), std::invalid_argument);
  EXPECT_THROW(validate(SignalParams{1.0, 1.5, 0.05}), std::invalid_argument);
  EXPECT_THROW(validate(SignalParams{1.0, 0.3, 0.4}), std::invalid_argument);
  EXPECT_THROW(validate(SignalParams{1.0, nan, 0.05}), std::invalid_argument);
  EXPECT_THROW(SignalWindow(30, SignalParams{1.0, 0.3, 0.4}), std::invalid_argument);
}

// ---- Per-frame summary -----------------------------------------------------

TEST(SummarizeFrame, CountsKeptLowAndDropsBelowMinScore)
{
  // 0.9 and 0.5 kept; 0.2 low; 0.04 below min_score, not counted at all.
  const FrameSummary s = summarize_frame(make_frame({0.9, 0.5, 0.2, 0.04}), kIdentity);
  EXPECT_EQ(s.n_scored, 3u);
  EXPECT_EQ(s.n_kept, 2u);
  EXPECT_EQ(s.n_low, 1u);
  EXPECT_DOUBLE_EQ(s.kept_score_sum, 1.4);
}

TEST(SummarizeFrame, ThresholdsAreInclusive)
{
  // Exactly tau is kept; exactly min_score is low.
  const FrameSummary s = summarize_frame(make_frame({0.3, 0.05}), kIdentity);
  EXPECT_EQ(s.n_kept, 1u);
  EXPECT_EQ(s.n_low, 1u);
  EXPECT_EQ(s.n_scored, 2u);
}

TEST(SummarizeFrame, EmptyFrameGivesZeros)
{
  const FrameSummary s = summarize_frame(Frame{}, kIdentity);
  EXPECT_EQ(s.n_scored, 0u);
  EXPECT_EQ(s.n_kept, 0u);
  EXPECT_EQ(s.n_low, 0u);
  EXPECT_EQ(s.kept_score_sum, 0.0);
}

TEST(SummarizeFrame, ThresholdsApplyToCalibratedScores)
{
  // Raw 0.2 is below tau = 0.3, but with T = 2 it calibrates to 1/3 and is kept.
  const Frame frame = make_frame({0.2});
  EXPECT_EQ(summarize_frame(frame, kIdentity).n_kept, 0u);
  const FrameSummary s = summarize_frame(frame, SignalParams{2.0, 0.3, 0.05});
  EXPECT_EQ(s.n_kept, 1u);
  EXPECT_NEAR(s.kept_score_sum, 1.0 / 3.0, 1e-12);
}

// ---- Windowed signals ------------------------------------------------------

TEST(ComputeSignals, EmptyWindowThrows)
{
  const RollingWindow<FrameSummary> window(3);
  EXPECT_THROW(compute_signals(window), std::invalid_argument);
}

TEST(SignalWindow, HandComputedSignalsOverAFullWindowAndAfterEviction)
{
  SignalWindow window(3, kIdentity);
  window.push(make_frame({0.9, 0.5, 0.2, 0.04}));  // A: kept 0.9, 0.5; low 0.2
  window.push(make_frame({}));                     // B: no detections
  window.push(make_frame({0.3, 0.05, 0.7}));       // C: kept 0.3, 0.7; low 0.05
  ASSERT_TRUE(window.full());

  // Window A, B, C: 4 kept with sum 2.4, 2 low, 6 scored, 3 frames.
  Signals s = window.signals();
  EXPECT_EQ(s.n_frames, 3u);
  ASSERT_TRUE(s.mean_kept_confidence.has_value());
  EXPECT_DOUBLE_EQ(*s.mean_kept_confidence, 0.6);   // 2.4 / 4
  EXPECT_DOUBLE_EQ(s.kept_per_frame, 4.0 / 3.0);    // 4 / 3
  ASSERT_TRUE(s.low_confidence_share.has_value());
  EXPECT_DOUBLE_EQ(*s.low_confidence_share, 2.0 / 6.0);

  window.push(make_frame({0.1}));  // D: low 0.1; A is evicted
  // Window B, C, D: 2 kept with sum 1.0, 2 low, 4 scored.
  s = window.signals();
  EXPECT_EQ(s.n_frames, 3u);
  EXPECT_DOUBLE_EQ(*s.mean_kept_confidence, 0.5);
  EXPECT_DOUBLE_EQ(s.kept_per_frame, 2.0 / 3.0);
  EXPECT_DOUBLE_EQ(*s.low_confidence_share, 0.5);
}

TEST(SignalWindow, PartialWindowUsesTheFramesItHas)
{
  SignalWindow window(30, kIdentity);
  window.push(make_frame({0.8, 0.4}));
  window.push(make_frame({0.6}));
  EXPECT_FALSE(window.full());
  const Signals s = window.signals();
  EXPECT_EQ(s.n_frames, 2u);
  EXPECT_DOUBLE_EQ(*s.mean_kept_confidence, 0.6);  // (0.8 + 0.4 + 0.6) / 3
  EXPECT_DOUBLE_EQ(s.kept_per_frame, 1.5);         // 3 kept / 2 frames
  EXPECT_DOUBLE_EQ(*s.low_confidence_share, 0.0);
}

TEST(SignalWindow, RatiosAreEmptyWhenTheirDenominatorIsZero)
{
  SignalWindow window(2, kIdentity);
  window.push(make_frame({}));
  window.push(make_frame({0.01}));  // below min_score
  Signals s = window.signals();
  EXPECT_FALSE(s.mean_kept_confidence.has_value());
  EXPECT_FALSE(s.low_confidence_share.has_value());
  EXPECT_EQ(s.kept_per_frame, 0.0);

  // Only low-confidence detections: S3 defined (= 1), S1 still empty.
  window.push(make_frame({0.1, 0.2}));
  s = window.signals();
  EXPECT_FALSE(s.mean_kept_confidence.has_value());
  ASSERT_TRUE(s.low_confidence_share.has_value());
  EXPECT_DOUBLE_EQ(*s.low_confidence_share, 1.0);
}

TEST(SignalWindow, ClearStartsOver)
{
  SignalWindow window(2, kIdentity);
  window.push(make_frame({0.9}));
  window.push(make_frame({0.9}));
  window.clear();
  EXPECT_EQ(window.size(), 0u);
  EXPECT_THROW(window.signals(), std::invalid_argument);
}
