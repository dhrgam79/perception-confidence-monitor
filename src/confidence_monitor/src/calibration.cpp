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

#include "confidence_monitor/calibration.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace confidence_monitor
{

std::uint64_t SplitMix64::next() noexcept
{
  std::uint64_t z = (state_ += 0x9e3779b97f4a7c15ULL);
  z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
  z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
  return z ^ (z >> 31);
}

std::uint64_t SplitMix64::below(std::uint64_t n)
{
  if (n == 0) {
    throw std::invalid_argument("SplitMix64::below: n must be > 0");
  }
  // Values under `limit` would make some residues more likely; redraw them.
  // limit = 2^64 mod n, computed without overflow.
  const std::uint64_t limit = (0 - n) % n;
  for (;; ) {
    const std::uint64_t r = next();
    if (r >= limit) {
      return r % n;
    }
  }
}

std::uint64_t derive_seed(std::uint64_t seed, std::uint64_t stream) noexcept
{
  SplitMix64 g(seed ^ (stream * 0xd1b54a32d192ed03ULL));
  g.next();
  return g.next();
}

ImageSplit split_images(std::size_t n_images, std::size_t n_calibration, std::uint64_t seed)
{
  if (n_calibration == 0 || n_calibration >= n_images) {
    throw std::invalid_argument(
            "split_images: need 0 < calibration images < images (got " +
            std::to_string(n_calibration) + " of " + std::to_string(n_images) + ")");
  }
  std::vector<std::size_t> order(n_images);
  std::iota(order.begin(), order.end(), std::size_t{0});
  SplitMix64 rng(seed);
  shuffle_in_place(order, rng);
  const auto mid = order.begin() + static_cast<std::ptrdiff_t>(n_calibration);
  ImageSplit split;
  split.calibration.assign(order.begin(), mid);
  split.held_out.assign(mid, order.end());
  std::sort(split.calibration.begin(), split.calibration.end());
  std::sort(split.held_out.begin(), split.held_out.end());
  return split;
}

const char * to_string(Side side) noexcept
{
  switch (side) {
    case Side::kOff: return "off";
    case Side::kLow: return "low";
    case Side::kHigh: return "high";
    case Side::kBoth: return "both";
  }
  return "?";
}

std::vector<Signals> resample_windows(
  const FramePool & pool, std::size_t window_frames, const SignalParams & params,
  std::size_t count, std::uint64_t seed)
{
  if (window_frames == 0 || pool.size() < window_frames) {
    throw std::invalid_argument(
            "resample_windows: pool of " + std::to_string(pool.size()) +
            " frames cannot fill a window of " + std::to_string(window_frames));
  }
  std::vector<std::size_t> idx(pool.size());
  std::iota(idx.begin(), idx.end(), std::size_t{0});
  SplitMix64 rng(seed);
  SignalWindow window(window_frames, params);
  std::vector<Signals> out;
  out.reserve(count);
  for (std::size_t w = 0; w < count; ++w) {
    // Partial Fisher-Yates: the first window_frames positions become a
    // uniform random sample without replacement, whatever order idx is in.
    window.clear();
    for (std::size_t i = 0; i < window_frames; ++i) {
      const std::size_t j = i + static_cast<std::size_t>(rng.below(idx.size() - i));
      std::swap(idx[i], idx[j]);
      window.push(*pool[idx[i]]);
    }
    out.push_back(window.signals());
  }
  return out;
}

namespace
{

// The k-th smallest (low) or k-th largest (high) value, 0-based.
double tail_value(const std::vector<double> & sorted, std::size_t k, bool high)
{
  return high ? sorted[sorted.size() - 1 - k] : sorted[k];
}

SignalBounds bounds_for(
  std::vector<double> values, Side side, const TailCounts & tails, const char * name)
{
  SignalBounds b;
  if (side == Side::kOff) {
    return b;
  }
  if (values.size() <= tails.degraded) {
    throw std::invalid_argument(
            std::string("thresholds_from_windows: ") + name + " has " +
            std::to_string(values.size()) + " values, too few for a tail count of " +
            std::to_string(tails.degraded));
  }
  std::sort(values.begin(), values.end());
  if (side == Side::kLow || side == Side::kBoth) {
    b.degraded.low = tail_value(values, tails.degraded, false);
    b.unsafe.low = tail_value(values, tails.unsafe, false);
  }
  if (side == Side::kHigh || side == Side::kBoth) {
    b.degraded.high = tail_value(values, tails.degraded, true);
    b.unsafe.high = tail_value(values, tails.unsafe, true);
  }
  return b;
}

}  // namespace

Thresholds thresholds_from_windows(
  const std::vector<Signals> & windows, const SignalSides & sides, const TailCounts & tails)
{
  if (tails.unsafe > tails.degraded) {
    throw std::invalid_argument("thresholds_from_windows: unsafe tail count > degraded");
  }
  std::vector<double> s1;
  std::vector<double> s2;
  std::vector<double> s3;
  for (const Signals & s : windows) {
    if (s.mean_kept_confidence) {
      s1.push_back(*s.mean_kept_confidence);
    }
    s2.push_back(s.kept_per_frame);
    if (s.low_confidence_share) {
      s3.push_back(*s.low_confidence_share);
    }
  }
  Thresholds t;
  t.mean_kept_confidence = bounds_for(s1, sides.mean_kept_confidence, tails, "S1");
  t.kept_per_frame = bounds_for(s2, sides.kept_per_frame, tails, "S2");
  t.low_confidence_share = bounds_for(s3, sides.low_confidence_share, tails, "S3");
  validate(t);
  return t;
}

double StreamRates::not_nominal_rate() const
{
  return frames == 0 ? 0.0 : static_cast<double>(not_nominal) / static_cast<double>(frames);
}

double StreamRates::unsafe_rate() const
{
  return frames == 0 ? 0.0 : static_cast<double>(unsafe) / static_cast<double>(frames);
}

StreamRates & StreamRates::operator+=(const StreamRates & other) noexcept
{
  frames += other.frames;
  not_nominal += other.not_nominal;
  unsafe += other.unsafe;
  return *this;
}

StreamRates run_streams(
  const MonitorParams & params, const FramePool & pool, std::size_t n_streams,
  std::uint64_t seed, std::int64_t period_ns)
{
  if (period_ns <= 0 || period_ns > params.stale_timeout_ns) {
    throw std::invalid_argument("run_streams: period must be in (0, stale_timeout]");
  }
  SplitMix64 rng(seed);
  std::vector<std::size_t> order(pool.size());
  StreamRates rates;
  for (std::size_t s = 0; s < n_streams; ++s) {
    std::iota(order.begin(), order.end(), std::size_t{0});
    shuffle_in_place(order, rng);
    Monitor monitor(params);
    for (std::size_t i = 0; i < order.size(); ++i) {
      const MonitorOutput & out =
        monitor.on_frame(*pool[order[i]], static_cast<std::int64_t>(i) * period_ns);
      if (out.state == State::kNoInput) {
        continue;
      }
      ++rates.frames;
      rates.not_nominal += out.state != State::kNominal ? 1 : 0;
      rates.unsafe += out.state == State::kUnsafe ? 1 : 0;
    }
  }
  return rates;
}

std::vector<std::size_t> tail_grid(std::size_t max_count)
{
  std::vector<std::size_t> grid;
  for (std::size_t k = 0; k <= max_count; k += std::max<std::size_t>(1, k / 4)) {
    grid.push_back(k);
  }
  return grid;
}

void validate(const CalibrationSettings & s)
{
  if (s.resampled_windows == 0 || s.unsafe_tail_divisor == 0 || s.cv_repeats == 0 ||
    s.cv_streams == 0 || s.period_ns <= 0)
  {
    throw std::invalid_argument(
            "calibration settings: resampled_windows, unsafe_tail_divisor, cv_repeats, "
            "cv_streams and the stream period must all be > 0");
  }
  if (s.max_tail_count >= s.resampled_windows) {
    throw std::invalid_argument(
            "calibration settings: max_tail_count must be below resampled_windows");
  }
}

std::vector<CvPoint> cross_validate(
  const MonitorParams & base, const SignalSides & sides, const FramePool & pool,
  const CalibrationSettings & settings)
{
  validate(settings);
  const std::vector<std::size_t> grid = tail_grid(settings.max_tail_count);
  std::vector<CvPoint> points(grid.size());
  for (std::size_t i = 0; i < grid.size(); ++i) {
    points[i].tails = {grid[i], grid[i] / settings.unsafe_tail_divisor};
  }
  for (std::size_t r = 0; r < settings.cv_repeats; ++r) {
    FramePool shuffled = pool;
    SplitMix64 rng(derive_seed(settings.seed, 1000 + r));
    shuffle_in_place(shuffled, rng);
    const auto mid = shuffled.begin() + static_cast<std::ptrdiff_t>(shuffled.size() / 2);
    const FramePool fit(shuffled.begin(), mid);
    const FramePool test(mid, shuffled.end());
    const std::vector<Signals> windows = resample_windows(
      fit, base.window_frames, base.signals, settings.resampled_windows,
      derive_seed(settings.seed, 2000 + r));
    for (CvPoint & p : points) {
      MonitorParams params = base;
      params.thresholds = thresholds_from_windows(windows, sides, p.tails);
      // Same stream seed for every candidate, so candidates are compared
      // on the same orders of the same images.
      const StreamRates rates = run_streams(
        params, test, settings.cv_streams, derive_seed(settings.seed, 3000 + r),
        settings.period_ns);
      p.not_nominal += rates.not_nominal_rate();
      p.unsafe += rates.unsafe_rate();
    }
  }
  const double n = static_cast<double>(settings.cv_repeats);
  for (CvPoint & p : points) {
    p.not_nominal /= n;
    p.unsafe /= n;
  }
  return points;
}

const CvPoint & choose_operating_point(const std::vector<CvPoint> & points, double target)
{
  const CvPoint * chosen = nullptr;
  for (const CvPoint & p : points) {
    if (p.not_nominal > target) {
      break;
    }
    chosen = &p;
  }
  if (chosen == nullptr) {
    throw std::runtime_error("choose_operating_point: no candidate meets the target");
  }
  return *chosen;
}

FramePool make_pool(
  const std::vector<ReplayFrame> & frames, const std::vector<std::size_t> & indices)
{
  FramePool pool;
  pool.reserve(indices.size());
  for (const std::size_t i : indices) {
    pool.push_back(&frames.at(i).frame);
  }
  return pool;
}

VariantCalibration calibrate_variant(
  const MonitorParams & base, const SignalSides & sides, const FramePool & pool,
  const CalibrationSettings & settings)
{
  VariantCalibration c;
  c.cv = cross_validate(base, sides, pool, settings);
  c.windows = resample_windows(
    pool, base.window_frames, base.signals, settings.resampled_windows,
    derive_seed(settings.seed, 2));
  return c;
}

OperatingPoint operating_point(
  const VariantCalibration & calibration, const SignalSides & sides, double target)
{
  OperatingPoint op;
  op.cv = choose_operating_point(calibration.cv, target);
  op.thresholds = thresholds_from_windows(calibration.windows, sides, op.cv.tails);
  return op;
}

std::vector<std::size_t> stream_order(
  std::size_t n_images, std::uint64_t seed, std::uint64_t stream)
{
  std::vector<std::size_t> order(n_images);
  std::iota(order.begin(), order.end(), std::size_t{0});
  SplitMix64 rng(derive_seed(seed, stream));
  shuffle_in_place(order, rng);
  return order;
}

std::vector<State> play_step_stream(
  const MonitorParams & params, const FramePool & before, const FramePool & after,
  const std::vector<std::size_t> & order, std::size_t step, std::int64_t period_ns)
{
  if (before.size() != after.size()) {
    throw std::invalid_argument("play_step_stream: the two pools differ in size");
  }
  if (step > order.size()) {
    throw std::invalid_argument("play_step_stream: step is past the end of the stream");
  }
  if (period_ns <= 0 || period_ns > params.stale_timeout_ns) {
    throw std::invalid_argument("play_step_stream: period must be in (0, stale_timeout]");
  }
  std::vector<bool> seen(before.size(), false);
  for (const std::size_t i : order) {
    if (i >= before.size() || seen[i]) {
      throw std::invalid_argument(
              "play_step_stream: order has an index out of range or repeated");
    }
    seen[i] = true;
  }
  Monitor monitor(params);
  std::vector<State> states;
  states.reserve(order.size());
  for (std::size_t k = 0; k < order.size(); ++k) {
    const FramePool & pool = k < step ? before : after;
    states.push_back(
      monitor.on_frame(*pool[order[k]], static_cast<std::int64_t>(k) * period_ns).state);
  }
  return states;
}

double alarm_auc(std::vector<double> clean, std::vector<double> corrupted, bool high)
{
  if (clean.empty() || corrupted.empty()) {
    throw std::invalid_argument("alarm_auc: empty list");
  }
  std::sort(clean.begin(), clean.end());
  double total = 0.0;
  for (const double x : corrupted) {
    const auto lo = std::lower_bound(clean.begin(), clean.end(), x);
    const auto hi = std::upper_bound(clean.begin(), clean.end(), x);
    const double below = static_cast<double>(lo - clean.begin());
    const double above = static_cast<double>(clean.end() - hi);
    const double ties = static_cast<double>(hi - lo);
    total += (high ? below : above) + 0.5 * ties;
  }
  return total / (static_cast<double>(clean.size()) * static_cast<double>(corrupted.size()));
}

}  // namespace confidence_monitor
