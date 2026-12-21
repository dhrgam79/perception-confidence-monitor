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

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "confidence_monitor/monitor.hpp"
#include "confidence_monitor/replay_reader.hpp"

using confidence_monitor::assess;
using confidence_monitor::Band;
using confidence_monitor::Cause;
using confidence_monitor::Hysteresis;
using confidence_monitor::Level;
using confidence_monitor::Monitor;
using confidence_monitor::MonitorOutput;
using confidence_monitor::MonitorParams;
using confidence_monitor::read_replay_condition;
using confidence_monitor::ReplayFrame;
using confidence_monitor::SignalBounds;
using confidence_monitor::SignalParams;
using confidence_monitor::SignalWindow;
using confidence_monitor::State;

namespace
{

constexpr std::int64_t kPeriodNs = 100 * 1000 * 1000;  // 10 Hz

std::vector<ReplayFrame> load(const std::string & condition)
{
  return read_replay_condition(PCM_REPLAY_DATA_DIR, condition);
}

struct Range
{
  double min{1e300};
  double max{-1e300};
  void add(double v)
  {
    min = std::min(min, v);
    max = std::max(max, v);
  }
};

SignalBounds bounds_from(const Range & r)
{
  const double half = 0.5 * (r.max - r.min);
  SignalBounds b;
  b.degraded = Band{r.min, r.max};
  b.unsafe = Band{r.min - half, r.max + half};
  return b;
}

const SignalParams kSignals{1.043, 0.3, 0.05};  // brief section 6.3 defaults

// TEST FIXTURE, NOT THE BASELINE. The real thresholds come in milestone 7.
// Here each signal's degraded band is the full range it takes over every
// 30-frame window of the calibration split (clean, 250 images), and the
// unsafe band is that range widened by half its width on each side. Only
// the calibration split is used, as the brief requires for thresholds.
MonitorParams params_from_calibration()
{
  const std::vector<ReplayFrame> calibration = load("calibration/clean");
  SignalWindow window(30, kSignals);
  Range s1;
  Range s2;
  Range s3;
  for (const ReplayFrame & f : calibration) {
    window.push(f.frame);
    if (!window.full()) {
      continue;
    }
    const auto s = window.signals();
    if (s.mean_kept_confidence) {
      s1.add(*s.mean_kept_confidence);
    }
    s2.add(s.kept_per_frame);
    if (s.low_confidence_share) {
      s3.add(*s.low_confidence_share);
    }
  }
  MonitorParams p{};
  p.window_frames = 30;
  p.signals = kSignals;
  p.thresholds.mean_kept_confidence = bounds_from(s1);
  p.thresholds.kept_per_frame = bounds_from(s2);
  p.thresholds.low_confidence_share = bounds_from(s3);
  p.hysteresis = Hysteresis{5, 30};
  p.stale_timeout_ns = 500 * 1000 * 1000;
  return p;
}

std::vector<MonitorOutput> run(
  const MonitorParams & params, const std::vector<ReplayFrame> & frames)
{
  Monitor monitor(params);
  std::vector<MonitorOutput> outputs;
  std::int64_t t = 0;
  for (const ReplayFrame & f : frames) {
    outputs.push_back(monitor.on_frame(f.frame, t));
    t += kPeriodNs;
  }
  return outputs;
}

struct Summary
{
  std::size_t frames{0};
  std::size_t no_input{0};
  std::size_t nominal{0};
  std::size_t degraded{0};
  std::size_t unsafe{0};
  std::size_t changes{0};
  std::size_t by_s1{0};
  std::size_t by_s2{0};
  std::size_t by_s3{0};
};

Summary summarize(const std::vector<MonitorOutput> & outputs)
{
  Summary s;
  for (std::size_t i = 0; i < outputs.size(); ++i) {
    const MonitorOutput & o = outputs[i];
    ++s.frames;
    switch (o.state) {
      case State::kNoInput: ++s.no_input; break;
      case State::kNominal: ++s.nominal; break;
      case State::kDegraded: ++s.degraded; break;
      case State::kUnsafe: ++s.unsafe; break;
    }
    if (i > 0 && o.state != outputs[i - 1].state) {
      ++s.changes;
    }
    if (o.state == State::kDegraded || o.state == State::kUnsafe) {
      s.by_s1 += o.cause == Cause::kMeanKeptConfidence ? 1 : 0;
      s.by_s2 += o.cause == Cause::kKeptPerFrame ? 1 : 0;
      s.by_s3 += o.cause == Cause::kLowConfidenceShare ? 1 : 0;
    }
  }
  return s;
}

}  // namespace

namespace
{

const char * const kConditions[] = {
  "calibration/clean",
  "evaluation/clean",
  "evaluation/gaussian_noise_1",
  "evaluation/gaussian_noise_2",
  "evaluation/gaussian_noise_3",
  "evaluation/gaussian_noise_4",
  "evaluation/gaussian_noise_5",
  "evaluation/fog_1",
  "evaluation/fog_2",
  "evaluation/fog_3",
  "evaluation/fog_4",
  "evaluation/fog_5",
};

Level level_needed(State state)
{
  return state == State::kUnsafe ? Level::kUnsafe :
         state == State::kDegraded ? Level::kDegraded : Level::kClear;
}

}  // namespace

TEST(MonitorReplayData, CalibrationSplitStaysNominalInsideItsOwnRange)
{
  // The fixture's degraded bands are the calibration split's own range, and
  // a value on a bound does not breach, so after the 29 warm-up frames every
  // one of the 221 full windows must be NOMINAL.
  const auto out = run(params_from_calibration(), load("calibration/clean"));
  const Summary s = summarize(out);
  EXPECT_EQ(s.frames, 250u);
  EXPECT_EQ(s.no_input, 29u);
  EXPECT_EQ(s.nominal, 221u);
  for (std::size_t i = 0; i < 29; ++i) {
    EXPECT_EQ(out[i].reason, "warming up (" + std::to_string(i + 1) + "/30 frames)");
  }
}

TEST(MonitorReplayData, StrongestNoiseIsUnsafeFromTheFirstFullWindow)
{
  // gaussian_noise_5 is detector-reliability's strongest effect (VRU mAP@0.5
  // 0.758 -> 0.181). With the fixture bounds the first full window is already
  // past the unsafe band, so the monitor goes NO_INPUT -> UNSAFE and stays.
  const auto out = run(params_from_calibration(), load("evaluation/gaussian_noise_5"));
  const Summary s = summarize(out);
  EXPECT_EQ(s.no_input, 29u);
  EXPECT_EQ(s.unsafe, 721u);
  EXPECT_EQ(s.changes, 1u);
}

TEST(MonitorReplayData, EveryTransitionOnRealDataFollowsTheRules)
{
  // On all 12 committed conditions, re-assess each frame's signals and check
  // every state change against the hysteresis rules: an escalation needs the
  // last k_up frames at or above the new state's level, a step down needs the
  // last k_down frames below the old state's level and at or below the new.
  const MonitorParams p = params_from_calibration();
  const std::size_t k_up = p.hysteresis.k_up;
  const std::size_t k_down = p.hysteresis.k_down;
  std::size_t transitions = 0;
  for (const char * condition : kConditions) {
    SCOPED_TRACE(condition);
    const auto out = run(p, load(condition));
    std::vector<Level> levels;
    for (const MonitorOutput & o : out) {
      levels.push_back(
        o.state == State::kNoInput ? Level::kClear : assess(*o.signals, p.thresholds).level);
    }
    for (std::size_t i = 1; i < out.size(); ++i) {
      const State before = out[i - 1].state;
      const State after = out[i].state;
      if (after == before) {
        continue;
      }
      ++transitions;
      if (before == State::kNoInput) {
        EXPECT_EQ(level_needed(after), levels[i]) << "frame " << i;
        continue;
      }
      if (after > before) {
        ASSERT_GE(i + 1, k_up);
        for (std::size_t j = i + 1 - k_up; j <= i; ++j) {
          EXPECT_GE(levels[j], level_needed(after)) << "escalation at frame " << i;
        }
      } else {
        ASSERT_GE(i + 1, k_down);
        for (std::size_t j = i + 1 - k_down; j <= i; ++j) {
          EXPECT_LT(levels[j], level_needed(before)) << "step down at frame " << i;
          EXPECT_LE(levels[j], level_needed(after)) << "step down at frame " << i;
        }
      }
      EXPECT_EQ(out[i].frames_in_state, 1u);
    }
  }
  // The data must actually exercise the rules, not pass on zero transitions.
  EXPECT_GT(transitions, 50u);
}

TEST(MonitorReplayData, InputGapRestartsWarmUpOnRealData)
{
  // A 1 s gap after frame 300 of gaussian_noise_5: the next frame restarts the
  // window, 29 frames of NO_INPUT follow, then UNSAFE again.
  const MonitorParams p = params_from_calibration();
  const auto frames = load("evaluation/gaussian_noise_5");
  Monitor monitor(p);
  std::int64_t t = 0;
  std::vector<MonitorOutput> out;
  for (std::size_t i = 0; i < frames.size(); ++i) {
    if (i == 301) {
      t += 1000 * 1000 * 1000;
      EXPECT_EQ(monitor.on_tick(t).state, State::kNoInput);
    }
    out.push_back(monitor.on_frame(frames[i].frame, t));
    t += kPeriodNs;
  }
  EXPECT_EQ(out[300].state, State::kUnsafe);
  for (std::size_t i = 301; i < 330; ++i) {
    EXPECT_EQ(out[i].state, State::kNoInput) << "frame " << i;
  }
  EXPECT_EQ(out[330].state, State::kUnsafe);
}

TEST(MonitorReplayData, TwoRunsGiveIdenticalOutput)
{
  const MonitorParams p = params_from_calibration();
  for (const char * condition : {"evaluation/clean", "evaluation/fog_5"}) {
    SCOPED_TRACE(condition);
    const auto frames = load(condition);
    const auto a = run(p, frames);
    const auto b = run(p, frames);
    ASSERT_EQ(a.size(), b.size());
    for (std::size_t i = 0; i < a.size(); ++i) {
      EXPECT_EQ(a[i].state, b[i].state);
      EXPECT_EQ(a[i].cause, b[i].cause);
      EXPECT_EQ(a[i].frames_in_state, b[i].frames_in_state);
      EXPECT_EQ(a[i].reason, b[i].reason);
    }
  }
}
