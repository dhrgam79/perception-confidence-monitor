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

#include "confidence_monitor/state_machine.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace confidence_monitor
{

namespace
{

void check_finite(const std::optional<double> & bound, const std::string & what)
{
  if (bound && !std::isfinite(*bound)) {
    throw std::invalid_argument(what + " must be finite");
  }
}

void validate_band(const Band & band, const std::string & what)
{
  check_finite(band.low, what + " low");
  check_finite(band.high, what + " high");
  if (band.low && band.high && !(*band.low <= *band.high)) {
    throw std::invalid_argument(what + " has low above high");
  }
}

void validate_bounds(const SignalBounds & bounds, const std::string & signal)
{
  validate_band(bounds.degraded, signal + " degraded band");
  validate_band(bounds.unsafe, signal + " unsafe band");
  if (bounds.degraded.low && bounds.unsafe.low && !(*bounds.unsafe.low <= *bounds.degraded.low)) {
    throw std::invalid_argument(signal + " unsafe low must not be above degraded low");
  }
  if (bounds.degraded.high && bounds.unsafe.high &&
    !(*bounds.unsafe.high >= *bounds.degraded.high))
  {
    throw std::invalid_argument(signal + " unsafe high must not be below degraded high");
  }
}

}  // namespace

bool outside(const Band & band, double value)
{
  return (band.low && value < *band.low) || (band.high && value > *band.high);
}

void validate(const Thresholds & thresholds)
{
  validate_bounds(thresholds.mean_kept_confidence, "S1 mean_kept_confidence");
  validate_bounds(thresholds.kept_per_frame, "S2 kept_per_frame");
  validate_bounds(thresholds.low_confidence_share, "S3 low_confidence_share");
}

Level level_of(const SignalBounds & bounds, const std::optional<double> & value)
{
  if (!value) {
    return Level::kClear;
  }
  if (outside(bounds.unsafe, *value)) {
    return Level::kUnsafe;
  }
  if (outside(bounds.degraded, *value)) {
    return Level::kDegraded;
  }
  return Level::kClear;
}

Assessment assess(const Signals & signals, const Thresholds & thresholds)
{
  const Level levels[] = {
    level_of(thresholds.mean_kept_confidence, signals.mean_kept_confidence),
    level_of(thresholds.kept_per_frame, signals.kept_per_frame),
    level_of(thresholds.low_confidence_share, signals.low_confidence_share),
  };
  const Cause causes[] = {
    Cause::kMeanKeptConfidence, Cause::kKeptPerFrame, Cause::kLowConfidenceShare,
  };
  Assessment result;
  for (std::size_t i = 0; i < 3; ++i) {
    // Strictly greater, so the lower signal number wins a tie.
    if (levels[i] > result.level) {
      result.level = levels[i];
      result.cause = causes[i];
    }
  }
  return result;
}

void validate(const Hysteresis & hysteresis)
{
  if (hysteresis.k_up < 1 || hysteresis.k_down < 1) {
    throw std::invalid_argument("k_up and k_down must be at least 1");
  }
}

StateMachine::StateMachine(const Hysteresis & hysteresis)
: hysteresis_(hysteresis)
{
  validate(hysteresis_);
}

State StateMachine::update(const Assessment & assessment)
{
  const Level level = assessment.level;
  run_at_least_degraded_ = level >= Level::kDegraded ? run_at_least_degraded_ + 1 : 0;
  run_unsafe_ = level == Level::kUnsafe ? run_unsafe_ + 1 : 0;
  run_below_unsafe_ = level < Level::kUnsafe ? run_below_unsafe_ + 1 : 0;
  run_clear_ = level == Level::kClear ? run_clear_ + 1 : 0;
  if (level == Level::kDegraded) {
    last_degraded_cause_ = assessment.cause;
  }

  const std::size_t k_up = hysteresis_.k_up;
  const std::size_t k_down = hysteresis_.k_down;
  State next = state_;
  Cause next_cause = cause_;

  if (state_ == State::kNoInput) {
    // Rule 1. The window already averages W frames and there is no earlier
    // state to chatter against, so the first full window sets the state.
    next = level == Level::kUnsafe ? State::kUnsafe :
      level == Level::kDegraded ? State::kDegraded : State::kNominal;
    next_cause = assessment.cause;
  } else if (state_ != State::kUnsafe && run_unsafe_ >= k_up) {
    next = State::kUnsafe;  // Rule 2.
    next_cause = assessment.cause;
  } else if (state_ == State::kNominal && run_at_least_degraded_ >= k_up) {
    next = State::kDegraded;  // Rule 3.
    next_cause = assessment.cause;
  } else if (state_ == State::kUnsafe && run_clear_ >= k_down) {
    next = State::kNominal;  // Rule 4.
    next_cause = Cause::kNone;
  } else if (state_ == State::kUnsafe && run_below_unsafe_ >= k_down) {
    // Rule 5. Some frame in the run was at kDegraded level (otherwise rule 4
    // would have fired), so last_degraded_cause_ names that frame's signal.
    next = State::kDegraded;
    next_cause = last_degraded_cause_;
  } else if (state_ == State::kDegraded && run_clear_ >= k_down) {
    next = State::kNominal;  // Rule 6.
    next_cause = Cause::kNone;
  }

  if (next != state_) {
    state_ = next;
    cause_ = next_cause;
    frames_in_state_ = 1;
  } else {
    ++frames_in_state_;
  }
  return state_;
}

void StateMachine::reset() noexcept
{
  state_ = State::kNoInput;
  cause_ = Cause::kNone;
  frames_in_state_ = 0;
  run_at_least_degraded_ = 0;
  run_unsafe_ = 0;
  run_below_unsafe_ = 0;
  run_clear_ = 0;
  last_degraded_cause_ = Cause::kNone;
}

const char * to_string(State state) noexcept
{
  switch (state) {
    case State::kNoInput: return "NO_INPUT";
    case State::kNominal: return "NOMINAL";
    case State::kDegraded: return "DEGRADED";
    case State::kUnsafe: return "UNSAFE";
  }
  return "UNKNOWN";
}

const char * to_string(Cause cause) noexcept
{
  switch (cause) {
    case Cause::kNone: return "none";
    case Cause::kMeanKeptConfidence: return "S1 mean_kept_confidence";
    case Cause::kKeptPerFrame: return "S2 kept_per_frame";
    case Cause::kLowConfidenceShare: return "S3 low_confidence_share";
  }
  return "unknown";
}

}  // namespace confidence_monitor
