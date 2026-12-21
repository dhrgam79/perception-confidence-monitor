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

#ifndef CONFIDENCE_MONITOR__SIGNALS_HPP_
#define CONFIDENCE_MONITOR__SIGNALS_HPP_

#include <cstddef>
#include <optional>

#include "confidence_monitor/detection.hpp"
#include "confidence_monitor/window.hpp"

namespace confidence_monitor
{

/// Parameters for the windowed signals (brief section 6.3). There are no
/// defaults in code: values come from config files (milestone 6) or tests.
struct SignalParams
{
  double temperature;     ///< T in sigmoid(logit(p) / T); must be > 0.
  double keep_threshold;  ///< tau: calibrated score >= tau is "kept".
  double min_score;       ///< Calibrated scores below this are not counted at all.
};

/// Throws std::invalid_argument unless T > 0 and
/// 0 <= min_score <= keep_threshold <= 1.
void validate(const SignalParams & params);

/// Temperature scaling of one probability: sigmoid(logit(p) / T).
/// p = 0 and p = 1 map to themselves; T = 1 returns p unchanged.
/// Throws std::invalid_argument for p outside [0, 1] or T <= 0.
double calibrate_score(double p, double temperature);

/// Per-frame counts that the window stores (all on calibrated scores).
struct FrameSummary
{
  std::size_t n_scored{0};      ///< Detections with score >= min_score.
  std::size_t n_kept{0};        ///< Detections with score >= keep_threshold.
  std::size_t n_low{0};         ///< Detections with min_score <= score < keep_threshold.
  double kept_score_sum{0.0};   ///< Sum of kept detections' calibrated scores.
};

/// Calibrates each detection's score and counts it. Detections below
/// min_score are left out of every count.
FrameSummary summarize_frame(const Frame & frame, const SignalParams & params);

/// The three windowed signals. A ratio with an empty denominator is empty
/// (std::nullopt), never 0 or NaN, so the state machine has to decide what
/// "no kept detections" means instead of reading a made-up value.
struct Signals
{
  std::size_t n_frames{0};                    ///< Frames in the window.
  std::optional<double> mean_kept_confidence;  ///< S1: mean over all kept detections.
  double kept_per_frame{0.0};                 ///< S2: kept detections / n_frames.
  std::optional<double> low_confidence_share;  ///< S3: n_low / n_scored.
};

/// Computes S1-S3 over every frame in the window. A window that is not yet
/// full uses the frames it has; warm-up is the state machine's job.
/// Throws std::invalid_argument for an empty window.
Signals compute_signals(const RollingWindow<FrameSummary> & window);

/// Rolling window of frame summaries plus the parameters that produce them:
/// push a frame, read the signals.
class SignalWindow
{
public:
  SignalWindow(std::size_t window_frames, const SignalParams & params);

  void push(const Frame & frame);
  Signals signals() const;

  bool full() const noexcept {return window_.full();}
  std::size_t size() const noexcept {return window_.size();}
  void clear() noexcept {window_.clear();}
  const SignalParams & params() const noexcept {return params_;}

private:
  SignalParams params_;
  RollingWindow<FrameSummary> window_;
};

}  // namespace confidence_monitor

#endif  // CONFIDENCE_MONITOR__SIGNALS_HPP_
