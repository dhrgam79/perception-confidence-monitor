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

#ifndef CONFIDENCE_MONITOR__CALIBRATION_HPP_
#define CONFIDENCE_MONITOR__CALIBRATION_HPP_

// Threshold calibration and held-out evaluation (milestone 7, brief section
// 6.5). Plain C++ with no ROS and no YAML: calibrate_baseline reads the
// config files and writes the results; tests call these functions directly.

#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "confidence_monitor/detection.hpp"
#include "confidence_monitor/monitor.hpp"
#include "confidence_monitor/signals.hpp"
#include "confidence_monitor/state_machine.hpp"

namespace confidence_monitor
{

/// SplitMix64 (Steele, Lea and Flood 2014): a 64-bit generator fully defined
/// by its few lines, so a seed gives the same numbers with any compiler and
/// standard library. std::mt19937_64 would too, but std::shuffle and the
/// std distributions are implementation-defined, so nothing here uses them.
class SplitMix64
{
public:
  explicit SplitMix64(std::uint64_t seed) noexcept
  : state_(seed) {}

  std::uint64_t next() noexcept;

  /// Uniform integer in [0, n), without modulo bias (rejection sampling).
  /// Throws std::invalid_argument for n == 0.
  std::uint64_t below(std::uint64_t n);

private:
  std::uint64_t state_;
};

/// An independent seed for one use of a master seed (the split, the
/// resampled windows, repeat r of the cross-validation, ...), so changing
/// one part of the procedure does not shift the random numbers of another.
std::uint64_t derive_seed(std::uint64_t seed, std::uint64_t stream) noexcept;

/// Fisher-Yates shuffle with SplitMix64::below.
template<typename T>
void shuffle_in_place(std::vector<T> & items, SplitMix64 & rng)
{
  for (std::size_t i = items.size(); i > 1; --i) {
    const std::size_t j = static_cast<std::size_t>(rng.below(i));
    std::swap(items[i - 1], items[j]);
  }
}

/// Frame indices 0..n_images-1 split at random into two disjoint sets.
/// Both lists are sorted.
struct ImageSplit
{
  std::vector<std::size_t> calibration;
  std::vector<std::size_t> held_out;
};

/// Shuffles 0..n_images-1 with `seed` and takes the first n_calibration as
/// the calibration half. Throws std::invalid_argument unless
/// 0 < n_calibration < n_images.
ImageSplit split_images(std::size_t n_images, std::size_t n_calibration, std::uint64_t seed);

/// Which side of a signal's distribution raises an alarm.
enum class Side : std::uint8_t
{
  kOff = 0,   ///< The signal is not used (no bounds).
  kLow = 1,   ///< Only a lower bound.
  kHigh = 2,  ///< Only an upper bound.
  kBoth = 3,  ///< Lower and upper bound.
};

/// "off", "low", "high" or "both".
const char * to_string(Side side) noexcept;

struct SignalSides
{
  Side mean_kept_confidence{Side::kOff};  ///< S1
  Side kept_per_frame{Side::kOff};        ///< S2
  Side low_confidence_share{Side::kOff};  ///< S3
};

/// Frames to draw from. The pool points into replay data that must outlive it.
using FramePool = std::vector<const Frame *>;

/// `count` windows, each of `window_frames` distinct frames drawn at random
/// from `pool` (brief section 6.5: "resampling windows, seeded"). COCO
/// images are independent, so a random set of W images is a window as a
/// camera with no scene continuity would produce it. Throws
/// std::invalid_argument if the pool has fewer than window_frames frames.
std::vector<Signals> resample_windows(
  const FramePool & pool, std::size_t window_frames, const SignalParams & params,
  std::size_t count, std::uint64_t seed);

/// How deep into each tail the bounds sit, as a count of resampled windows.
/// With N windows, a degraded count of k puts a lower bound at the k-th
/// smallest value (0-based), so at most k of the N windows fall strictly
/// below it; an upper bound likewise at the k-th largest.
struct TailCounts
{
  std::size_t degraded{0};
  std::size_t unsafe{0};  ///< <= degraded, so the unsafe band is the wider one.
};

/// Bounds for every active side from the resampled windows. Windows where
/// S1 or S3 is empty (nothing kept or nothing scored) are left out of that
/// signal's values. Throws std::invalid_argument if an active signal has
/// fewer than degraded + 1 values or if unsafe > degraded.
Thresholds thresholds_from_windows(
  const std::vector<Signals> & windows, const SignalSides & sides, const TailCounts & tails);

/// What a set of streams spent in each state, counting only frames after
/// warm-up (state is not NO_INPUT).
struct StreamRates
{
  std::size_t frames{0};
  std::size_t not_nominal{0};  ///< DEGRADED or UNSAFE.
  std::size_t unsafe{0};

  double not_nominal_rate() const;  ///< 0 when frames is 0.
  double unsafe_rate() const;
  StreamRates & operator+=(const StreamRates & other) noexcept;
};

/// Plays `n_streams` random orders of the whole pool through a fresh
/// Monitor each, one frame every period_ns, and counts states after
/// warm-up. The orders depend only on the seed and the pool size, so two
/// pools of the same size (the same images under two conditions) are
/// played in the same orders.
StreamRates run_streams(
  const MonitorParams & params, const FramePool & pool, std::size_t n_streams,
  std::uint64_t seed, std::int64_t period_ns);

/// Candidate degraded tail counts 0, 1, 2, ... up to max_count, each step
/// max(1, k / 4) larger than the last: dense near 0, where low false-alarm
/// operating points are, and about 5% apart further out.
std::vector<std::size_t> tail_grid(std::size_t max_count);

/// Settings of the threshold rule (config/calibration.yaml).
struct CalibrationSettings
{
  std::uint64_t seed{0};
  std::size_t resampled_windows{0};    ///< N windows per threshold estimate.
  std::size_t max_tail_count{0};       ///< Largest degraded count tried.
  std::size_t unsafe_tail_divisor{1};  ///< unsafe count = degraded count / divisor.
  std::size_t cv_repeats{0};           ///< Random halvings of the calibration pool.
  std::size_t cv_streams{0};           ///< Streams played on each held-back half.
  std::int64_t period_ns{0};           ///< Time between frames in a stream.
};

/// Throws std::invalid_argument for a zero count, divisor or period, or a
/// max_tail_count that is not below resampled_windows.
void validate(const CalibrationSettings & settings);

/// Cross-validated rates at one candidate tail count.
struct CvPoint
{
  TailCounts tails;
  double not_nominal{0.0};  ///< Mean over repeats of the held-back half's rate.
  double unsafe{0.0};
};

/// Estimates, from the calibration pool alone, the clean false-alarm rate
/// each candidate tail count would give on images the thresholds were not
/// fitted on. Each repeat halves the pool at random; thresholds come from
/// windows resampled on one half and are played as streams on the other.
/// `base` supplies the window size, signal parameters, hysteresis and
/// staleness; its thresholds are ignored.
std::vector<CvPoint> cross_validate(
  const MonitorParams & base, const SignalSides & sides, const FramePool & pool,
  const CalibrationSettings & settings);

/// Walks the candidates in increasing tail count and returns the last one
/// before the first whose cross-validated not-NOMINAL rate is above
/// `target`. Stopping at the first failure, rather than taking the largest
/// count that meets the target anywhere, keeps the choice conservative if
/// the estimated rate is not monotone. Throws std::runtime_error if even
/// the first candidate is above the target.
const CvPoint & choose_operating_point(const std::vector<CvPoint> & points, double target);

/// Pointers to frames[i].frame for each index, in the order given. The
/// pool holds detector output only, never the replay's labels.
FramePool make_pool(
  const std::vector<ReplayFrame> & frames, const std::vector<std::size_t> & indices);

/// Everything the threshold rule computes for one signal configuration:
/// the cross-validated rates of every candidate, and the windows resampled
/// on the whole calibration pool (seed derive_seed(seed, 2)) that the final
/// thresholds are read from.
struct VariantCalibration
{
  std::vector<CvPoint> cv;
  std::vector<Signals> windows;
};

VariantCalibration calibrate_variant(
  const MonitorParams & base, const SignalSides & sides, const FramePool & pool,
  const CalibrationSettings & settings);

/// The operating point for `target` (choose_operating_point) and the
/// thresholds it gives on the whole pool's windows.
struct OperatingPoint
{
  CvPoint cv;
  Thresholds thresholds;
};

OperatingPoint operating_point(
  const VariantCalibration & calibration, const SignalSides & sides, double target);

/// Image order of step stream `stream` (milestone 8): 0..n_images-1
/// shuffled with SplitMix64(derive_seed(seed, stream)). Each stream has its
/// own seed, so stream s is the same order however many streams are played.
std::vector<std::size_t> stream_order(
  std::size_t n_images, std::uint64_t seed, std::uint64_t stream);

/// Plays one step stream through a fresh Monitor (milestone 8): frames
/// order[0..step) from `before`, then order[step..] from `after`, one frame
/// every period_ns, and returns the state after each frame. `before` and
/// `after` hold the same images under two conditions, in the same order, so
/// the stream looks like a camera whose input turns bad at frame `step`
/// while the scenes keep changing. Throws std::invalid_argument if the two
/// pools differ in size, `order` is not a permutation of some of their
/// indices (an index out of range or repeated), step > order.size(), or the
/// period is not in (0, stale_timeout].
std::vector<State> play_step_stream(
  const MonitorParams & params, const FramePool & before, const FramePool & after,
  const std::vector<std::size_t> & order, std::size_t step, std::int64_t period_ns);

/// Probability that a corrupted window is further in the alarm direction
/// than a clean one (area under the ROC curve; ties count one half).
/// `high` true means larger values alarm. Throws std::invalid_argument if
/// either list is empty.
double alarm_auc(std::vector<double> clean, std::vector<double> corrupted, bool high);

}  // namespace confidence_monitor

#endif  // CONFIDENCE_MONITOR__CALIBRATION_HPP_
