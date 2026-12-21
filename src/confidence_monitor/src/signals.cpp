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

#include "confidence_monitor/signals.hpp"

#include <cmath>
#include <stdexcept>

namespace confidence_monitor
{

void validate(const SignalParams & params)
{
  // Written as !(a > b) so that NaN fails every check.
  if (!(params.temperature > 0.0) || !std::isfinite(params.temperature)) {
    throw std::invalid_argument("temperature must be a finite value > 0");
  }
  if (!(params.min_score >= 0.0) || !(params.keep_threshold <= 1.0)) {
    throw std::invalid_argument("min_score and keep_threshold must be in [0, 1]");
  }
  if (!(params.min_score <= params.keep_threshold)) {
    throw std::invalid_argument("min_score must not be above keep_threshold");
  }
}

double calibrate_score(double p, double temperature)
{
  if (!(p >= 0.0 && p <= 1.0)) {
    throw std::invalid_argument("score must be in [0, 1]");
  }
  if (!(temperature > 0.0) || !std::isfinite(temperature)) {
    throw std::invalid_argument("temperature must be a finite value > 0");
  }
  if (p == 0.0 || p == 1.0 || temperature == 1.0) {
    return p;
  }
  // logit(p) = log(p) - log(1 - p); log1p keeps precision for small p.
  const double z = (std::log(p) - std::log1p(-p)) / temperature;
  return 1.0 / (1.0 + std::exp(-z));
}

FrameSummary summarize_frame(const Frame & frame, const SignalParams & params)
{
  FrameSummary summary;
  for (const Detection & detection : frame.detections) {
    const double score = calibrate_score(detection.score, params.temperature);
    if (score < params.min_score) {
      continue;
    }
    ++summary.n_scored;
    if (score >= params.keep_threshold) {
      ++summary.n_kept;
      summary.kept_score_sum += score;
    } else {
      ++summary.n_low;
    }
  }
  return summary;
}

Signals compute_signals(const RollingWindow<FrameSummary> & window)
{
  if (window.empty()) {
    throw std::invalid_argument("cannot compute signals over an empty window");
  }
  // Sums are recomputed over the whole window on every call instead of kept
  // as running totals: W is small, and adding and subtracting doubles for
  // hours would drift. Order is oldest to newest, so results are reproducible.
  std::size_t n_scored = 0;
  std::size_t n_kept = 0;
  std::size_t n_low = 0;
  double kept_score_sum = 0.0;
  for (std::size_t i = 0; i < window.size(); ++i) {
    const FrameSummary & frame = window.at(i);
    n_scored += frame.n_scored;
    n_kept += frame.n_kept;
    n_low += frame.n_low;
    kept_score_sum += frame.kept_score_sum;
  }

  Signals signals;
  signals.n_frames = window.size();
  signals.kept_per_frame =
    static_cast<double>(n_kept) / static_cast<double>(signals.n_frames);
  if (n_kept > 0) {
    signals.mean_kept_confidence = kept_score_sum / static_cast<double>(n_kept);
  }
  if (n_scored > 0) {
    signals.low_confidence_share =
      static_cast<double>(n_low) / static_cast<double>(n_scored);
  }
  return signals;
}

SignalWindow::SignalWindow(std::size_t window_frames, const SignalParams & params)
: params_(params), window_(window_frames)
{
  validate(params_);
}

void SignalWindow::push(const Frame & frame)
{
  window_.push(summarize_frame(frame, params_));
}

Signals SignalWindow::signals() const
{
  return compute_signals(window_);
}

}  // namespace confidence_monitor
