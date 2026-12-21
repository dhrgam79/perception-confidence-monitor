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
#include <stdexcept>
#include <string>
#include <vector>

#include "confidence_monitor/monitor.hpp"

using confidence_monitor::Band;
using confidence_monitor::Cause;
using confidence_monitor::Detection;
using confidence_monitor::Frame;
using confidence_monitor::Hysteresis;
using confidence_monitor::Monitor;
using confidence_monitor::MonitorOutput;
using confidence_monitor::MonitorParams;
using confidence_monitor::SignalParams;
using confidence_monitor::State;
using confidence_monitor::validate;

namespace
{

constexpr std::int64_t kMs = 1000000;  // nanoseconds per millisecond
constexpr std::int64_t kPeriod = 100 * kMs;  // 10 Hz input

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

// Hand-built frames, T = 1, tau = 0.3, min_score = 0.05:
//   clean: 4 kept (0.8 each) + 4 low (0.1 each) -> S1 0.8, S2 4, S3 0.5
//   noise: 3 kept (0.6) + 9 low (0.1): more detections, lower confidence
//          -> S1 0.6, S2 3, S3 0.75
//   fog:   1 kept (0.8) + 1 low (0.1): fewer detections, same confidence
//          -> S1 0.8, S2 1, S3 0.5
const Frame kClean = make_frame({0.8, 0.8, 0.8, 0.8, 0.1, 0.1, 0.1, 0.1});
const Frame kNoise = make_frame({0.6, 0.6, 0.6, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1});
const Frame kFog = make_frame({0.8, 0.1});
const Frame kEmpty = make_frame({});

// W = 3, k_up = 2, k_down = 3, 500 ms stale timeout.
// S1 degraded below 0.7, unsafe below 0.5. S2 degraded outside [2, 6],
// unsafe outside [0.5, 8]. S3 degraded above 0.65, unsafe above 0.9.
MonitorParams small_params()
{
  MonitorParams p{};
  p.window_frames = 3;
  p.signals = SignalParams{1.0, 0.3, 0.05};
  p.thresholds.mean_kept_confidence.degraded = Band{0.7, std::nullopt};
  p.thresholds.mean_kept_confidence.unsafe = Band{0.5, std::nullopt};
  p.thresholds.kept_per_frame.degraded = Band{2.0, 6.0};
  p.thresholds.kept_per_frame.unsafe = Band{0.5, 8.0};
  p.thresholds.low_confidence_share.degraded = Band{std::nullopt, 0.65};
  p.thresholds.low_confidence_share.unsafe = Band{std::nullopt, 0.9};
  p.hysteresis = Hysteresis{2, 3};
  p.stale_timeout_ns = 500 * kMs;
  return p;
}

// Feeds frames at 10 Hz starting at t; returns the last output and advances t.
MonitorOutput feed(Monitor & monitor, const Frame & frame, std::size_t n, std::int64_t & t)
{
  MonitorOutput out;
  for (std::size_t i = 0; i < n; ++i) {
    out = monitor.on_frame(frame, t);
    t += kPeriod;
  }
  return out;
}

}  // namespace

TEST(MonitorParams, ValidatesEveryPart)
{
  EXPECT_NO_THROW(validate(small_params()));

  MonitorParams p = small_params();
  p.window_frames = 0;
  EXPECT_THROW(validate(p), std::invalid_argument);
  EXPECT_THROW(Monitor{p}, std::invalid_argument);

  p = small_params();
  p.stale_timeout_ns = 0;
  EXPECT_THROW(validate(p), std::invalid_argument);

  p = small_params();
  p.signals.temperature = 0.0;
  EXPECT_THROW(validate(p), std::invalid_argument);

  p = small_params();
  p.thresholds.kept_per_frame.unsafe.low = 3.0;  // above degraded low 2.0
  EXPECT_THROW(validate(p), std::invalid_argument);

  p = small_params();
  p.hysteresis.k_down = 0;
  EXPECT_THROW(validate(p), std::invalid_argument);
}

TEST(Monitor, ReportsNoInputBeforeAnyFrame)
{
  Monitor monitor(small_params());
  EXPECT_EQ(monitor.output().state, State::kNoInput);
  EXPECT_EQ(monitor.output().reason, "no input yet");
  EXPECT_EQ(monitor.output().window_size, 3u);
  const MonitorOutput out = monitor.on_tick(10 * 1000 * kMs);
  EXPECT_EQ(out.state, State::kNoInput);
  EXPECT_EQ(out.reason, "no input yet");
  EXPECT_FALSE(out.signals.has_value());
}

TEST(Monitor, WarmsUpForWMinusOneFramesThenAssesses)
{
  Monitor monitor(small_params());
  std::int64_t t = 0;
  MonitorOutput out = feed(monitor, kClean, 1, t);
  EXPECT_EQ(out.state, State::kNoInput);
  EXPECT_EQ(out.reason, "warming up (1/3 frames)");
  EXPECT_EQ(out.frames_in_state, 1u);
  ASSERT_TRUE(out.signals.has_value());
  EXPECT_EQ(out.signals->n_frames, 1u);

  out = feed(monitor, kClean, 1, t);
  EXPECT_EQ(out.state, State::kNoInput);
  EXPECT_EQ(out.reason, "warming up (2/3 frames)");
  EXPECT_EQ(out.frames_in_state, 2u);

  out = feed(monitor, kClean, 1, t);
  EXPECT_EQ(out.state, State::kNominal);
  EXPECT_EQ(out.cause, Cause::kNone);
  EXPECT_EQ(out.reason, "signals within bounds");
  EXPECT_EQ(out.frames_in_state, 1u);
  ASSERT_TRUE(out.signals.has_value());
  EXPECT_EQ(out.signals->n_frames, 3u);
  EXPECT_DOUBLE_EQ(*out.signals->mean_kept_confidence, 0.8);
  EXPECT_DOUBLE_EQ(out.signals->kept_per_frame, 4.0);
  EXPECT_DOUBLE_EQ(*out.signals->low_confidence_share, 0.5);
}

TEST(Monitor, NoiseLikeInputIsCaughtByConfidenceSignalsNotByCount)
{
  // More detections per frame, but lower confidence: S2 stays in bounds,
  // S1 and S3 breach. A count-only monitor would call this NOMINAL.
  Monitor monitor(small_params());
  std::int64_t t = 0;
  feed(monitor, kClean, 3, t);

  // One noisy frame: window S1 (0.8*8 + 0.6*3) / 11 = 0.745 (clear),
  // S3 (4 + 4 + 9) / 28 = 0.607 (clear).
  MonitorOutput out = feed(monitor, kNoise, 1, t);
  EXPECT_EQ(out.state, State::kNominal);
  EXPECT_EQ(out.reason, "signals within bounds");

  // Two noisy frames: S1 (0.8*4 + 0.6*6) / 10 = 0.68 (degraded),
  // S3 (4 + 18) / 32 = 0.6875 (degraded). Pending: 1 of k_up = 2 frames.
  out = feed(monitor, kNoise, 1, t);
  EXPECT_EQ(out.state, State::kNominal);
  EXPECT_EQ(out.reason, "pending: S1 mean_kept_confidence 0.680 outside degraded bounds");

  // Three noisy frames: S1 0.6, S3 0.75; S2 3 is inside [2, 6].
  out = feed(monitor, kNoise, 1, t);
  EXPECT_EQ(out.state, State::kDegraded);
  EXPECT_EQ(out.cause, Cause::kMeanKeptConfidence);
  EXPECT_DOUBLE_EQ(out.signals->kept_per_frame, 3.0);
  EXPECT_EQ(out.reason, "S1 mean_kept_confidence 0.600 outside degraded bounds");
}

TEST(Monitor, FogLikeInputIsCaughtByCountNotByConfidence)
{
  // Fewer detections at unchanged confidence: S1 and S3 stay in bounds, S2
  // drops below its band. A confidence-only monitor would call this NOMINAL.
  Monitor monitor(small_params());
  std::int64_t t = 0;
  feed(monitor, kClean, 3, t);
  feed(monitor, kFog, 2, t);  // S2 (4 + 1 + 1) / 3 = 2: on the bound, clear
  MonitorOutput out = feed(monitor, kFog, 1, t);  // S2 1: degraded, pending
  EXPECT_EQ(out.state, State::kNominal);
  out = feed(monitor, kFog, 1, t);
  EXPECT_EQ(out.state, State::kDegraded);
  EXPECT_EQ(out.cause, Cause::kKeptPerFrame);
  EXPECT_DOUBLE_EQ(*out.signals->mean_kept_confidence, 0.8);
  EXPECT_DOUBLE_EQ(*out.signals->low_confidence_share, 0.5);
  EXPECT_EQ(out.reason, "S2 kept_per_frame 1.000 outside degraded bounds");
}

TEST(Monitor, EmptyFramesDriveS2ToUnsafe)
{
  // No detections at all: S1 and S3 have nothing to measure (empty), S2 is 0.
  Monitor monitor(small_params());
  std::int64_t t = 0;
  feed(monitor, kClean, 3, t);
  MonitorOutput out = feed(monitor, kEmpty, 4, t);
  EXPECT_EQ(out.state, State::kUnsafe);
  EXPECT_EQ(out.cause, Cause::kKeptPerFrame);
  EXPECT_FALSE(out.signals->mean_kept_confidence.has_value());
  EXPECT_FALSE(out.signals->low_confidence_share.has_value());
  EXPECT_EQ(out.reason, "S2 kept_per_frame 0.000 outside unsafe bounds");
}

TEST(Monitor, RecoveryHoldsUntilKDownClearFrames)
{
  Monitor monitor(small_params());
  std::int64_t t = 0;
  feed(monitor, kClean, 3, t);
  ASSERT_EQ(feed(monitor, kFog, 4, t).state, State::kDegraded);

  // Clean frames refill the window: the first two still leave S2 low.
  MonitorOutput out = feed(monitor, kClean, 1, t);  // S2 (1+1+4)/3 = 2: clear
  EXPECT_EQ(out.state, State::kDegraded);
  EXPECT_EQ(out.reason, "S2 kept_per_frame 2.000 back inside degraded bounds, holding");
  out = feed(monitor, kClean, 1, t);
  EXPECT_EQ(out.state, State::kDegraded);
  out = feed(monitor, kClean, 1, t);  // third clear frame = k_down
  EXPECT_EQ(out.state, State::kNominal);
  EXPECT_EQ(out.cause, Cause::kNone);
  EXPECT_EQ(out.frames_in_state, 1u);
}

TEST(Monitor, TickWithinTimeoutKeepsTheState)
{
  Monitor monitor(small_params());
  std::int64_t t = 0;
  const MonitorOutput before = feed(monitor, kClean, 3, t);
  const std::int64_t last_frame = t - kPeriod;
  // Exactly the timeout is not stale.
  const MonitorOutput out = monitor.on_tick(last_frame + 500 * kMs);
  EXPECT_EQ(out.state, State::kNominal);
  EXPECT_EQ(out.reason, before.reason);
  EXPECT_EQ(out.frames_in_state, before.frames_in_state);
}

TEST(Monitor, TickPastTimeoutReportsStaleAndWarmsUpAgain)
{
  Monitor monitor(small_params());
  std::int64_t t = 0;
  feed(monitor, kClean, 3, t);
  const std::int64_t last_frame = t - kPeriod;

  MonitorOutput out = monitor.on_tick(last_frame + 501 * kMs);
  EXPECT_EQ(out.state, State::kNoInput);
  EXPECT_EQ(out.cause, Cause::kNone);
  EXPECT_EQ(out.reason, "input stale (no frame for 501 ms)");
  EXPECT_FALSE(out.signals.has_value());
  EXPECT_EQ(out.frames_in_state, 0u);
  EXPECT_EQ(monitor.output().state, State::kNoInput);

  // Later ticks stay stale and report the growing gap.
  out = monitor.on_tick(last_frame + 2000 * kMs);
  EXPECT_EQ(out.reason, "input stale (no frame for 2000 ms)");

  // New input warms up from an empty window: old frames are not reused.
  t = last_frame + 2100 * kMs;
  out = feed(monitor, kFog, 1, t);
  EXPECT_EQ(out.state, State::kNoInput);
  EXPECT_EQ(out.reason, "warming up (1/3 frames)");
  EXPECT_EQ(out.signals->n_frames, 1u);
  out = feed(monitor, kFog, 2, t);
  // First full window after the restart sets the state directly (rule 1):
  // S2 1 is outside the degraded band.
  EXPECT_EQ(out.state, State::kDegraded);
  EXPECT_EQ(out.cause, Cause::kKeptPerFrame);
}

TEST(Monitor, GapBetweenFramesWithoutATickAlsoRestarts)
{
  Monitor monitor(small_params());
  std::int64_t t = 0;
  feed(monitor, kClean, 3, t);
  t += 600 * kMs;  // a 700 ms gap, never seen by a tick
  const MonitorOutput out = feed(monitor, kClean, 1, t);
  EXPECT_EQ(out.state, State::kNoInput);
  EXPECT_EQ(out.reason, "warming up (1/3 frames)");
}

TEST(Monitor, FrameTimeGoingBackwardsRestarts)
{
  Monitor monitor(small_params());
  std::int64_t t = 10 * 1000 * kMs;
  feed(monitor, kClean, 3, t);
  std::int64_t earlier = 0;
  const MonitorOutput out = feed(monitor, kClean, 1, earlier);
  EXPECT_EQ(out.state, State::kNoInput);
  EXPECT_EQ(out.reason, "warming up (1/3 frames)");
}

TEST(Monitor, TickEarlierThanTheLastFrameIsNotStale)
{
  Monitor monitor(small_params());
  std::int64_t t = 0;
  feed(monitor, kClean, 3, t);
  const MonitorOutput out = monitor.on_tick(t - 2 * kPeriod - 1);
  EXPECT_EQ(out.state, State::kNominal);
}

TEST(Monitor, WindowOfOneHasNoWarmUp)
{
  MonitorParams p = small_params();
  p.window_frames = 1;
  Monitor monitor(p);
  std::int64_t t = 0;
  EXPECT_EQ(feed(monitor, kClean, 1, t).state, State::kNominal);
}

TEST(Monitor, SameInputGivesIdenticalOutput)
{
  // Determinism (brief section 5): two monitors fed the same frames and
  // times produce the same states, causes, counts and reason text.
  const std::vector<const Frame *> sequence = {
    &kClean, &kClean, &kClean, &kNoise, &kNoise, &kNoise, &kFog, &kFog, &kEmpty,
    &kEmpty, &kClean, &kClean, &kClean, &kClean, &kClean, &kClean};
  Monitor a(small_params());
  Monitor b(small_params());
  std::int64_t t = 0;
  for (const Frame * frame : sequence) {
    const MonitorOutput x = a.on_frame(*frame, t);
    const MonitorOutput y = b.on_frame(*frame, t);
    EXPECT_EQ(x.state, y.state);
    EXPECT_EQ(x.cause, y.cause);
    EXPECT_EQ(x.frames_in_state, y.frames_in_state);
    EXPECT_EQ(x.reason, y.reason);
    t += kPeriod;
  }
}
