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

#ifndef CONFIDENCE_MONITOR__MONITOR_HPP_
#define CONFIDENCE_MONITOR__MONITOR_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

#include "confidence_monitor/detection.hpp"
#include "confidence_monitor/signals.hpp"
#include "confidence_monitor/state_machine.hpp"

namespace confidence_monitor
{

/// Everything the monitor needs. No defaults in code: values come from
/// config files (milestone 6) or tests.
struct MonitorParams
{
  std::size_t window_frames;      ///< W, frames in the rolling window (>= 1).
  SignalParams signals;
  Thresholds thresholds;
  Hysteresis hysteresis;
  std::int64_t stale_timeout_ns;  ///< Gap after which input is stale (> 0).
};

/// Throws std::invalid_argument if any part of the parameters is invalid.
void validate(const MonitorParams & params);

/// What the monitor reports after a frame or a clock tick. The ROS node
/// (milestone 6) copies it into MonitorState.msg.
struct MonitorOutput
{
  State state{State::kNoInput};
  Cause cause{Cause::kNone};
  /// Signals over the frames in the window; empty when the window is empty.
  std::optional<Signals> signals;
  std::size_t window_size{0};      ///< W as configured.
  std::size_t frames_in_state{0};  ///< Frames received in the current state.
  std::string reason;              ///< Short explanation, e.g. "warming up (12/30 frames)".
};

/// The full core: rolling window, signals, assessment, state machine,
/// warm-up and input staleness. No clock and no ROS: the caller passes the
/// time of every call in nanoseconds, from one clock that does not go
/// backwards in normal running (the node's clock in milestone 6).
///
/// - Warm-up: kNoInput with reason "warming up" until the window holds W frames.
/// - Staleness: if more than stale_timeout_ns passes between two frames, or
///   between a frame and a tick, the window is cleared and the state machine
///   is reset, so the monitor reports kNoInput and warms up again on new
///   input. A frame whose time is earlier than the previous frame's is
///   treated the same way (a clock jump means the old window is not current).
class Monitor
{
public:
  explicit Monitor(const MonitorParams & params);

  /// Processes one detector output received at now_ns.
  MonitorOutput on_frame(const Frame & frame, std::int64_t now_ns);

  /// Checks staleness at now_ns without new input. Call it on a timer.
  /// Returns the current output, which is kNoInput if input is stale.
  MonitorOutput on_tick(std::int64_t now_ns);

  /// Output of the most recent call (kNoInput "no input yet" before any).
  const MonitorOutput & output() const noexcept {return output_;}
  const MonitorParams & params() const noexcept {return params_;}

private:
  void restart() noexcept;
  MonitorOutput assessed_output(const Signals & signals) const;

  MonitorParams params_;
  SignalWindow window_;
  StateMachine machine_;
  std::optional<std::int64_t> last_frame_ns_;
  std::size_t warm_up_frames_{0};
  MonitorOutput output_;
};

}  // namespace confidence_monitor

#endif  // CONFIDENCE_MONITOR__MONITOR_HPP_
