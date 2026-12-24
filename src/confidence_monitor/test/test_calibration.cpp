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
#include <numeric>
#include <optional>
#include <set>
#include <stdexcept>
#include <vector>

#include "confidence_monitor/calibration.hpp"

using confidence_monitor::alarm_auc;
using confidence_monitor::CalibrationSettings;
using confidence_monitor::choose_operating_point;
using confidence_monitor::cross_validate;
using confidence_monitor::CvPoint;
using confidence_monitor::derive_seed;
using confidence_monitor::Detection;
using confidence_monitor::Frame;
using confidence_monitor::FramePool;
using confidence_monitor::make_pool;
using confidence_monitor::Monitor;
using confidence_monitor::play_step_stream;
using confidence_monitor::MonitorParams;
using confidence_monitor::ReplayFrame;
using confidence_monitor::resample_windows;
using confidence_monitor::run_streams;
using confidence_monitor::shuffle_in_place;
using confidence_monitor::Side;
using confidence_monitor::SignalParams;
using confidence_monitor::Signals;
using confidence_monitor::SignalSides;
using confidence_monitor::split_images;
using confidence_monitor::State;
using confidence_monitor::stream_order;
using confidence_monitor::SplitMix64;
using confidence_monitor::StreamRates;
using confidence_monitor::tail_grid;
using confidence_monitor::TailCounts;
using confidence_monitor::Thresholds;
using confidence_monitor::thresholds_from_windows;

namespace
{

constexpr SignalParams kIdentity{1.0, 0.3, 0.05};
constexpr std::int64_t kMs = 1000000;

Frame frame_with(std::size_t kept, std::size_t low)
{
  Frame f;
  for (std::size_t i = 0; i < kept; ++i) {
    Detection d;
    d.score = 0.9;
    f.detections.push_back(d);
  }
  for (std::size_t i = 0; i < low; ++i) {
    Detection d;
    d.score = 0.1;
    f.detections.push_back(d);
  }
  return f;
}

MonitorParams params(std::size_t window)
{
  MonitorParams p{};
  p.window_frames = window;
  p.signals = kIdentity;
  p.hysteresis = {2, 3};
  p.stale_timeout_ns = 500 * kMs;
  return p;
}

FramePool pool_of(const std::vector<Frame> & frames)
{
  FramePool pool;
  for (const Frame & f : frames) {
    pool.push_back(&f);
  }
  return pool;
}

Signals s(std::optional<double> s1, double s2, std::optional<double> s3)
{
  Signals out;
  out.n_frames = 1;
  out.mean_kept_confidence = s1;
  out.kept_per_frame = s2;
  out.low_confidence_share = s3;
  return out;
}

}  // namespace

// ---- Random numbers ------------------------------------------------------

TEST(SplitMix64, MatchesTheReferenceSequence)
{
  // First outputs for seed 0 from the reference implementation
  // (Vigna, splitmix64.c).
  SplitMix64 g(0);
  EXPECT_EQ(g.next(), 0xe220a8397b1dcdafULL);
  EXPECT_EQ(g.next(), 0x6e789e6aa1b965f4ULL);
  EXPECT_EQ(g.next(), 0x06c45d188009454fULL);
}

TEST(SplitMix64, BelowStaysInRangeAndRejectsZero)
{
  SplitMix64 g(42);
  EXPECT_THROW(g.below(0), std::invalid_argument);
  EXPECT_EQ(g.below(1), 0u);
  std::vector<int> seen(7, 0);
  for (int i = 0; i < 7000; ++i) {
    const std::uint64_t v = g.below(7);
    ASSERT_LT(v, 7u);
    ++seen[v];
  }
  for (const int count : seen) {
    EXPECT_GT(count, 850);  // about 1000 each
    EXPECT_LT(count, 1150);
  }
}

TEST(SplitMix64, DerivedSeedsAreDeterministicAndDistinct)
{
  EXPECT_EQ(derive_seed(7, 1), derive_seed(7, 1));
  std::set<std::uint64_t> seeds;
  for (std::uint64_t stream = 0; stream < 100; ++stream) {
    seeds.insert(derive_seed(7, stream));
  }
  EXPECT_EQ(seeds.size(), 100u);
  EXPECT_NE(derive_seed(7, 1), derive_seed(8, 1));
}

TEST(Shuffle, IsADeterministicPermutation)
{
  std::vector<int> a(50);
  std::iota(a.begin(), a.end(), 0);
  std::vector<int> b = a;
  SplitMix64 ga(3);
  SplitMix64 gb(3);
  shuffle_in_place(a, ga);
  shuffle_in_place(b, gb);
  EXPECT_EQ(a, b);
  std::vector<int> sorted = a;
  std::sort(sorted.begin(), sorted.end());
  std::vector<int> expected(50);
  std::iota(expected.begin(), expected.end(), 0);
  EXPECT_EQ(sorted, expected);
  EXPECT_NE(a, expected);
}

// ---- Image split ---------------------------------------------------------

TEST(SplitImages, HalvesAreDisjointSortedAndCoverAll)
{
  const auto split = split_images(750, 375, 99);
  ASSERT_EQ(split.calibration.size(), 375u);
  ASSERT_EQ(split.held_out.size(), 375u);
  EXPECT_TRUE(std::is_sorted(split.calibration.begin(), split.calibration.end()));
  EXPECT_TRUE(std::is_sorted(split.held_out.begin(), split.held_out.end()));
  std::set<std::size_t> all(split.calibration.begin(), split.calibration.end());
  all.insert(split.held_out.begin(), split.held_out.end());
  EXPECT_EQ(all.size(), 750u);
  EXPECT_EQ(*all.rbegin(), 749u);
  // Not the first or second half of the image order.
  EXPECT_LT(split.calibration.front(), 10u);
  EXPECT_GT(split.calibration.back(), 740u);
  EXPECT_EQ(split_images(750, 375, 99).calibration, split.calibration);
  EXPECT_NE(split_images(750, 375, 100).calibration, split.calibration);
}

TEST(SplitImages, RejectsAnEmptyHalf)
{
  EXPECT_THROW(split_images(10, 0, 1), std::invalid_argument);
  EXPECT_THROW(split_images(10, 10, 1), std::invalid_argument);
  EXPECT_NO_THROW(split_images(10, 9, 1));
}

// ---- Thresholds from windows ---------------------------------------------

TEST(ThresholdsFromWindows, ReadsTheKthValueFromEachActiveTail)
{
  // S1 0.0 .. 0.9 (one window empty), S2 0 .. 10, S3 0.10 .. 0.20.
  std::vector<Signals> w;
  for (int i = 0; i <= 10; ++i) {
    w.push_back(
      s(
        i == 10 ? std::nullopt : std::optional<double>(i / 10.0), static_cast<double>(i),
        0.1 + i / 100.0));
  }
  SignalSides sides{Side::kLow, Side::kBoth, Side::kHigh};
  const Thresholds t = thresholds_from_windows(w, sides, TailCounts{2, 1});
  EXPECT_EQ(t.mean_kept_confidence.degraded.low, 0.2);
  EXPECT_EQ(t.mean_kept_confidence.unsafe.low, 0.1);
  EXPECT_FALSE(t.mean_kept_confidence.degraded.high);
  EXPECT_EQ(t.kept_per_frame.degraded.low, 2.0);
  EXPECT_EQ(t.kept_per_frame.degraded.high, 8.0);
  EXPECT_EQ(t.kept_per_frame.unsafe.low, 1.0);
  EXPECT_EQ(t.kept_per_frame.unsafe.high, 9.0);
  EXPECT_FALSE(t.low_confidence_share.degraded.low);
  EXPECT_EQ(t.low_confidence_share.degraded.high, 0.1 + 8 / 100.0);
  EXPECT_EQ(t.low_confidence_share.unsafe.high, 0.1 + 9 / 100.0);

  // At most k windows fall strictly outside each degraded bound.
  int below = 0;
  for (const Signals & x : w) {
    below += x.kept_per_frame < *t.kept_per_frame.degraded.low ? 1 : 0;
  }
  EXPECT_EQ(below, 2);
}

TEST(ThresholdsFromWindows, OffSignalsGetNoBounds)
{
  std::vector<Signals> w = {s(0.5, 1.0, 0.5), s(0.6, 2.0, 0.6)};
  const Thresholds t = thresholds_from_windows(w, SignalSides{}, TailCounts{0, 0});
  EXPECT_FALSE(t.mean_kept_confidence.degraded.low || t.mean_kept_confidence.degraded.high);
  EXPECT_FALSE(t.kept_per_frame.unsafe.low || t.kept_per_frame.unsafe.high);
}

TEST(ThresholdsFromWindows, RejectsBadTailCounts)
{
  std::vector<Signals> w = {s(std::nullopt, 1.0, 0.5), s(0.6, 2.0, 0.6)};
  SignalSides sides{Side::kLow, Side::kOff, Side::kOff};
  EXPECT_NO_THROW(thresholds_from_windows(w, sides, TailCounts{0, 0}));
  // S1 has one value only.
  EXPECT_THROW(thresholds_from_windows(w, sides, TailCounts{1, 0}), std::invalid_argument);
  EXPECT_THROW(thresholds_from_windows(w, sides, TailCounts{0, 1}), std::invalid_argument);
}

// ---- Resampled windows ---------------------------------------------------

TEST(ResampleWindows, DrawsFullDistinctWindowsDeterministically)
{
  // Frame i keeps i detections, so a window's S2 is the mean of its frames'
  // indices; distinct frames can never give the extremes of a window that
  // repeats a frame.
  std::vector<Frame> frames;
  for (std::size_t i = 0; i < 10; ++i) {
    frames.push_back(frame_with(i, 1));
  }
  const FramePool pool = pool_of(frames);
  const auto a = resample_windows(pool, 4, kIdentity, 200, 5);
  const auto b = resample_windows(pool, 4, kIdentity, 200, 5);
  ASSERT_EQ(a.size(), 200u);
  double lo = 1e9;
  double hi = -1e9;
  for (std::size_t i = 0; i < a.size(); ++i) {
    EXPECT_EQ(a[i].n_frames, 4u);
    EXPECT_EQ(a[i].kept_per_frame, b[i].kept_per_frame);
    lo = std::min(lo, a[i].kept_per_frame);
    hi = std::max(hi, a[i].kept_per_frame);
  }
  EXPECT_GE(lo, (0 + 1 + 2 + 3) / 4.0);
  EXPECT_LE(hi, (6 + 7 + 8 + 9) / 4.0);
  EXPECT_LT(lo, hi);
  EXPECT_THROW(resample_windows(pool, 11, kIdentity, 1, 5), std::invalid_argument);
}

TEST(MakePool, PointsAtTheFramesOnly)
{
  std::vector<ReplayFrame> replay(3);
  for (std::size_t i = 0; i < 3; ++i) {
    replay[i].frame.index = i;
  }
  const FramePool pool = make_pool(replay, {2, 0});
  ASSERT_EQ(pool.size(), 2u);
  EXPECT_EQ(pool[0], &replay[2].frame);
  EXPECT_EQ(pool[1], &replay[0].frame);
  EXPECT_THROW(make_pool(replay, {3}), std::out_of_range);
}

// ---- Streams ---------------------------------------------------------------

TEST(RunStreams, CountsStatesAfterWarmUp)
{
  // Nothing detected: S2 = 0 in every window.
  std::vector<Frame> frames(8);
  const FramePool pool = pool_of(frames);
  MonitorParams p = params(3);

  const StreamRates clear = run_streams(p, pool, 4, 1, 100 * kMs);
  EXPECT_EQ(clear.frames, 4u * (8 - 3 + 1));
  EXPECT_EQ(clear.not_nominal, 0u);
  EXPECT_EQ(clear.not_nominal_rate(), 0.0);

  p.thresholds.kept_per_frame.degraded.low = 1.0;
  const StreamRates degraded = run_streams(p, pool, 4, 1, 100 * kMs);
  EXPECT_EQ(degraded.not_nominal, degraded.frames);  // first full window sets the state
  EXPECT_EQ(degraded.unsafe, 0u);

  p.thresholds.kept_per_frame.unsafe.low = 0.5;
  const StreamRates unsafe = run_streams(p, pool, 4, 1, 100 * kMs);
  EXPECT_EQ(unsafe.unsafe, unsafe.frames);
  EXPECT_EQ(unsafe.unsafe_rate(), 1.0);

  EXPECT_THROW(run_streams(p, pool, 1, 1, 0), std::invalid_argument);
  EXPECT_THROW(run_streams(p, pool, 1, 1, 501 * kMs), std::invalid_argument);
}

TEST(RunStreams, SameSeedAndPoolSizeGiveTheSameOrders)
{
  // Two pools of the same size: one where frame i keeps i detections, one
  // where it keeps 2i. Played in the same orders, every window of the
  // second has exactly twice the first's S2, so the degraded bound at
  // twice the value gives the same state sequence.
  std::vector<Frame> a;
  std::vector<Frame> b;
  for (std::size_t i = 0; i < 12; ++i) {
    a.push_back(frame_with(i, 0));
    b.push_back(frame_with(2 * i, 0));
  }
  MonitorParams pa = params(3);
  MonitorParams pb = params(3);
  pa.thresholds.kept_per_frame.degraded.low = 4.0;
  pb.thresholds.kept_per_frame.degraded.low = 8.0;
  const StreamRates ra = run_streams(pa, pool_of(a), 20, 9, 100 * kMs);
  const StreamRates rb = run_streams(pb, pool_of(b), 20, 9, 100 * kMs);
  EXPECT_GT(ra.not_nominal, 0u);
  EXPECT_LT(ra.not_nominal, ra.frames);
  EXPECT_EQ(ra.not_nominal, rb.not_nominal);
}

// ---- Operating point -----------------------------------------------------

TEST(TailGrid, IsDenseNearZeroAndGrowsByAQuarter)
{
  EXPECT_EQ(tail_grid(0), (std::vector<std::size_t>{0}));
  EXPECT_EQ(tail_grid(10), (std::vector<std::size_t>{0, 1, 2, 3, 4, 5, 6, 7, 8, 10}));
  const auto g = tail_grid(4000);
  EXPECT_TRUE(std::is_sorted(g.begin(), g.end()));
  EXPECT_LE(g.back(), 4000u);
  EXPECT_LT(g.size(), 45u);
}

TEST(ChooseOperatingPoint, StopsAtTheFirstCandidateAboveTarget)
{
  std::vector<CvPoint> points(4);
  const double rates[] = {0.01, 0.03, 0.06, 0.04};
  for (std::size_t i = 0; i < 4; ++i) {
    points[i].tails = {i, 0};
    points[i].not_nominal = rates[i];
  }
  EXPECT_EQ(choose_operating_point(points, 0.05).tails.degraded, 1u);
  EXPECT_EQ(choose_operating_point(points, 0.06).tails.degraded, 3u);
  EXPECT_THROW(choose_operating_point(points, 0.005), std::runtime_error);
}

TEST(CrossValidate, OneCandidatePerGridPointWithTheUnsafeDivisor)
{
  std::vector<Frame> frames;
  for (std::size_t i = 0; i < 40; ++i) {
    frames.push_back(frame_with(i % 7, (i * 3) % 5));
  }
  const FramePool pool = pool_of(frames);
  CalibrationSettings st;
  st.seed = 11;
  st.resampled_windows = 300;
  st.max_tail_count = 60;
  st.unsafe_tail_divisor = 4;
  st.cv_repeats = 3;
  st.cv_streams = 5;
  st.period_ns = 100 * kMs;
  const SignalSides sides{Side::kLow, Side::kLow, Side::kHigh};
  const auto a = cross_validate(params(5), sides, pool, st);
  const auto b = cross_validate(params(5), sides, pool, st);
  const auto grid = tail_grid(60);
  ASSERT_EQ(a.size(), grid.size());
  for (std::size_t i = 0; i < a.size(); ++i) {
    EXPECT_EQ(a[i].tails.degraded, grid[i]);
    EXPECT_EQ(a[i].tails.unsafe, grid[i] / 4);
    EXPECT_GE(a[i].not_nominal, a[i].unsafe);
    EXPECT_LE(a[i].not_nominal, 1.0);
    EXPECT_EQ(a[i].not_nominal, b[i].not_nominal);
  }
  // Deeper bounds alarm more often.
  EXPECT_LT(a.front().not_nominal, a.back().not_nominal);

  st.max_tail_count = 300;
  EXPECT_THROW(cross_validate(params(5), sides, pool, st), std::invalid_argument);
}

// ---- Separation ----------------------------------------------------------

TEST(AlarmAuc, CountsTiesAsOneHalf)
{
  EXPECT_EQ(alarm_auc({1, 2, 3}, {0}, false), 1.0);
  EXPECT_EQ(alarm_auc({1, 2, 3}, {0}, true), 0.0);
  EXPECT_EQ(alarm_auc({1, 2, 3}, {2}, true), 0.5);
  EXPECT_EQ(alarm_auc({1}, {1}, false), 0.5);
  EXPECT_EQ(alarm_auc({1, 2}, {3, 0}, true) + alarm_auc({1, 2}, {3, 0}, false), 1.0);
  EXPECT_THROW(alarm_auc({}, {1}, true), std::invalid_argument);
}

// ---- Step streams (milestone 8) -----------------------------------------

TEST(StreamOrder, IsAPermutationFixedBySeedAndStream)
{
  const std::vector<std::size_t> a = stream_order(50, 7, 3);
  std::vector<std::size_t> sorted = a;
  std::sort(sorted.begin(), sorted.end());
  std::vector<std::size_t> iota(50);
  std::iota(iota.begin(), iota.end(), std::size_t{0});
  EXPECT_EQ(sorted, iota);
  EXPECT_EQ(a, stream_order(50, 7, 3));
  EXPECT_NE(a, stream_order(50, 7, 4));
  EXPECT_NE(a, stream_order(50, 8, 3));
  // Stream s is the shuffle with the stream's own derived seed.
  std::vector<std::size_t> b = iota;
  SplitMix64 rng(derive_seed(7, 3));
  shuffle_in_place(b, rng);
  EXPECT_EQ(a, b);
}

TEST(PlayStepStream, SwitchesPoolsAtTheStep)
{
  // Before: 5 kept detections per frame; after: none. S2 alone, lower bound
  // 2, so the monitor is NOMINAL on clean frames and alarms after the step
  // once enough empty frames are in the window and k_up = 2 have passed.
  std::vector<Frame> clean_frames;
  std::vector<Frame> bad_frames;
  for (std::size_t i = 0; i < 12; ++i) {
    clean_frames.push_back(frame_with(5, 0));
    bad_frames.push_back(frame_with(0, 0));
  }
  MonitorParams p = params(4);
  p.thresholds.kept_per_frame.degraded.low = 2.0;
  p.thresholds.kept_per_frame.unsafe.low = 0.5;
  const FramePool before = pool_of(clean_frames);
  const FramePool after = pool_of(bad_frames);
  std::vector<std::size_t> order(12);
  std::iota(order.begin(), order.end(), std::size_t{0});
  const std::vector<State> st = play_step_stream(p, before, after, order, 6, 100 * kMs);
  ASSERT_EQ(st.size(), 12u);
  // Warm-up for the first 3 frames, NOMINAL until the step.
  for (std::size_t k = 0; k < 3; ++k) {
    EXPECT_EQ(st[k], State::kNoInput) << k;
  }
  for (std::size_t k = 3; k < 6; ++k) {
    EXPECT_EQ(st[k], State::kNominal) << k;
  }
  // Same as a Monitor fed the same frames by hand.
  Monitor m(p);
  for (std::size_t k = 0; k < 12; ++k) {
    const Frame & f = k < 6 ? clean_frames[k] : bad_frames[k];
    EXPECT_EQ(st[k], m.on_frame(f, static_cast<std::int64_t>(k) * 100 * kMs).state) << k;
  }
  EXPECT_NE(st.back(), State::kNominal);

  // A step at 0 plays `after` only; a step at the end plays `before` only.
  EXPECT_EQ(play_step_stream(p, before, after, order, 12, 100 * kMs)[11], State::kNominal);
  EXPECT_EQ(play_step_stream(p, before, after, order, 0, 100 * kMs)[3], State::kUnsafe);
}

TEST(PlayStepStream, RejectsBadInput)
{
  std::vector<Frame> frames(4, frame_with(1, 0));
  std::vector<Frame> three(3, frame_with(1, 0));
  const FramePool pool = pool_of(frames);
  const MonitorParams p = params(2);
  const std::vector<std::size_t> order = {0, 1, 2, 3};
  EXPECT_THROW(
    play_step_stream(p, pool, pool_of(three), {0, 1, 2}, 1, 100 * kMs), std::invalid_argument);
  EXPECT_THROW(play_step_stream(p, pool, pool, order, 5, 100 * kMs), std::invalid_argument);
  EXPECT_THROW(play_step_stream(p, pool, pool, {0, 0}, 1, 100 * kMs), std::invalid_argument);
  EXPECT_THROW(play_step_stream(p, pool, pool, {4}, 1, 100 * kMs), std::invalid_argument);
  EXPECT_THROW(play_step_stream(p, pool, pool, order, 1, 0), std::invalid_argument);
  EXPECT_THROW(play_step_stream(p, pool, pool, order, 1, 600 * kMs), std::invalid_argument);
  // A prefix of a permutation is fine.
  EXPECT_EQ(play_step_stream(p, pool, pool, {3, 1}, 1, 100 * kMs).size(), 2u);
}
