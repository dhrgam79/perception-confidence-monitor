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

#include "confidence_monitor/monitor.hpp"

#include <array>
#include <charconv>
#include <stdexcept>
#include <string>
#include <system_error>

namespace confidence_monitor
{

namespace
{

const MonitorParams & checked(const MonitorParams & params)
{
  validate(params);
  return params;
}

// Fixed three decimals with std::to_chars, which ignores the locale, so the
// reason text is the same on every machine (offline_runner must be
// byte-reproducible, milestone 5).
std::string format_value(const std::optional<double> & value)
{
  if (!value) {
    return "none";
  }
  std::array<char, 64> buffer{};
  const auto result = std::to_chars(
    buffer.data(), buffer.data() + buffer.size(), *value, std::chars_format::fixed, 3);
  if (result.ec != std::errc{}) {
    return "?";
  }
  return std::string(buffer.data(), result.ptr);
}

std::optional<double> value_of(const Signals & signals, Cause cause)
{
  switch (cause) {
    case Cause::kMeanKeptConfidence: return signals.mean_kept_confidence;
    case Cause::kKeptPerFrame: return signals.kept_per_frame;
    case Cause::kLowConfidenceShare: return signals.low_confidence_share;
    case Cause::kNone: break;
  }
  return std::nullopt;
}

const SignalBounds * bounds_of(const Thresholds & thresholds, Cause cause)
{
  switch (cause) {
    case Cause::kMeanKeptConfidence: return &thresholds.mean_kept_confidence;
    case Cause::kKeptPerFrame: return &thresholds.kept_per_frame;
    case Cause::kLowConfidenceShare: return &thresholds.low_confidence_share;
    case Cause::kNone: break;
  }
  return nullptr;
}

const char * band_name(Level level)
{
  return level == Level::kUnsafe ? "unsafe" : "degraded";
}

}  // namespace

void validate(const MonitorParams & params)
{
  if (params.window_frames < 1) {
    throw std::invalid_argument("window_frames must be at least 1");
  }
  validate(params.signals);
  validate(params.thresholds);
  validate(params.hysteresis);
  if (params.stale_timeout_ns <= 0) {
    throw std::invalid_argument("stale_timeout_ns must be > 0");
  }
}

Monitor::Monitor(const MonitorParams & params)
: params_(checked(params)),
  window_(params_.window_frames, params_.signals),
  machine_(params_.hysteresis)
{
  output_.window_size = params_.window_frames;
  output_.reason = "no input yet";
}

void Monitor::restart() noexcept
{
  window_.clear();
  machine_.reset();
  warm_up_frames_ = 0;
}

MonitorOutput Monitor::on_frame(const Frame & frame, std::int64_t now_ns)
{
  if (last_frame_ns_ &&
    (now_ns < *last_frame_ns_ || now_ns - *last_frame_ns_ > params_.stale_timeout_ns))
  {
    restart();
  }
  last_frame_ns_ = now_ns;
  window_.push(frame);

  if (!window_.full()) {
    ++warm_up_frames_;
    MonitorOutput out;
    out.window_size = params_.window_frames;
    out.signals = window_.signals();
    out.frames_in_state = warm_up_frames_;
    out.reason = "warming up (" + std::to_string(window_.size()) + "/" +
      std::to_string(params_.window_frames) + " frames)";
    output_ = out;
    return output_;
  }

  const Signals signals = window_.signals();
  const Assessment assessment = assess(signals, params_.thresholds);
  machine_.update(assessment);

  MonitorOutput out;
  out.state = machine_.state();
  out.cause = machine_.cause();
  out.signals = signals;
  out.window_size = params_.window_frames;
  out.frames_in_state = machine_.frames_in_state();

  if (out.state == State::kNominal) {
    if (assessment.level == Level::kClear) {
      out.reason = "signals within bounds";
    } else {
      // In breach, but not yet for k_up frames.
      out.reason = std::string("pending: ") + to_string(assessment.cause) + " " +
        format_value(value_of(signals, assessment.cause)) + " outside " +
        band_name(assessment.level) + " bounds";
    }
  } else {
    // DEGRADED or UNSAFE: describe the signal that caused the state, and
    // whether it is still outside that state's band or the machine is
    // holding the state while k_down clear frames accumulate.
    const std::optional<double> value = value_of(signals, out.cause);
    const SignalBounds * bounds = bounds_of(params_.thresholds, out.cause);
    const Level needed = out.state == State::kUnsafe ? Level::kUnsafe : Level::kDegraded;
    const bool still_outside = bounds != nullptr && level_of(*bounds, value) >= needed;
    out.reason = std::string(to_string(out.cause)) + " " + format_value(value) +
      (still_outside ? " outside " : " back inside ") + band_name(needed) + " bounds" +
      (still_outside ? "" : ", holding");
  }
  output_ = out;
  return output_;
}

MonitorOutput Monitor::on_tick(std::int64_t now_ns)
{
  // A tick earlier than the last frame is not treated as stale: with a
  // multi-threaded executor a timer can read the clock just before a frame
  // is processed. Only a gap longer than the timeout counts.
  if (last_frame_ns_ && now_ns - *last_frame_ns_ > params_.stale_timeout_ns) {
    restart();
    MonitorOutput out;
    out.window_size = params_.window_frames;
    out.reason = "input stale (no frame for " +
      std::to_string((now_ns - *last_frame_ns_) / 1000000) + " ms)";
    output_ = out;
  }
  return output_;
}

}  // namespace confidence_monitor
