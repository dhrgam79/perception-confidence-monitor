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

#ifndef CONFIDENCE_MONITOR__STATE_MACHINE_HPP_
#define CONFIDENCE_MONITOR__STATE_MACHINE_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>

#include "confidence_monitor/signals.hpp"

namespace confidence_monitor
{

/// Monitor state (brief section 6.4). The values equal the constants in
/// confidence_monitor_msgs/msg/MonitorState.msg; a test checks that they match.
enum class State : std::uint8_t
{
  kNoInput = 0,   ///< Warming up or input stale. Consumers treat it as unsafe.
  kNominal = 1,
  kDegraded = 2,
  kUnsafe = 3,
};

/// Which signal put the monitor in its current state. Values equal the
/// CAUSE_* constants in MonitorState.msg.
enum class Cause : std::uint8_t
{
  kNone = 0,
  kMeanKeptConfidence = 1,  ///< S1
  kKeptPerFrame = 2,        ///< S2
  kLowConfidenceShare = 3,  ///< S3
};

/// How far one window's signals are from the clean baseline.
enum class Level : std::uint8_t
{
  kClear = 0,     ///< Every signal inside its degraded band.
  kDegraded = 1,  ///< Some signal outside its degraded band (L1).
  kUnsafe = 2,    ///< Some signal outside its unsafe band (L2).
};

/// Allowed range of one signal. A value below `low` or above `high` breaches;
/// a value equal to a bound does not. An unset bound means that side never
/// breaches, so a signal can be checked on one side or on both.
struct Band
{
  std::optional<double> low;
  std::optional<double> high;
};

/// True if `value` lies outside the band.
bool outside(const Band & band, double value);

/// Degraded (L1) and unsafe (L2) bands for one signal. The unsafe band must
/// be at least as wide as the degraded band on every side where both are set.
struct SignalBounds
{
  Band degraded;
  Band unsafe;
};

/// Bounds for S1-S3. Values come from the clean baseline (milestone 7) or
/// from tests; there are no defaults in code.
struct Thresholds
{
  SignalBounds mean_kept_confidence;  ///< S1
  SignalBounds kept_per_frame;        ///< S2
  SignalBounds low_confidence_share;  ///< S3
};

/// Throws std::invalid_argument if a bound is not finite, a band has
/// low > high, or an unsafe band is narrower than its degraded band.
void validate(const Thresholds & thresholds);

/// Breach level of one window and the signal that set it.
struct Assessment
{
  Level level{Level::kClear};
  Cause cause{Cause::kNone};
};

/// Level of one signal value against its bounds. An empty value (S1 with no
/// kept detection, S3 with no scored detection) is kClear: the signal has no
/// evidence, and the case "nothing detected" belongs to S2.
Level level_of(const SignalBounds & bounds, const std::optional<double> & value);

/// Assesses one window. The highest level among S1-S3 wins; on a tie the
/// lower signal number is the cause. Cause is kNone when the level is kClear.
Assessment assess(const Signals & signals, const Thresholds & thresholds);

/// Hysteresis counts (brief section 6.4). No defaults in code.
struct Hysteresis
{
  std::size_t k_up;    ///< Consecutive frames in breach before escalating.
  std::size_t k_down;  ///< Consecutive frames clear before de-escalating.
};

/// Throws std::invalid_argument unless k_up >= 1 and k_down >= 1.
void validate(const Hysteresis & hysteresis);

/// NOMINAL / DEGRADED / UNSAFE with hysteresis. Pure logic: it sees one
/// Assessment per frame and no clock. Warm-up and staleness belong to
/// Monitor, which calls reset() to return the machine to kNoInput.
///
/// Rules, checked in this order on every frame:
///   1. From kNoInput, go straight to the state matching this frame's level.
///   2. Not kUnsafe and the last k_up frames were all kUnsafe level: kUnsafe.
///   3. kNominal and the last k_up frames were all at least kDegraded level:
///      kDegraded.
///   4. kUnsafe and the last k_down frames were all kClear: kNominal.
///   5. kUnsafe and the last k_down frames were all below kUnsafe level:
///      kDegraded.
///   6. kDegraded and the last k_down frames were all kClear: kNominal.
/// The run counts do not restart on a transition, so frames that led up to
/// one state also count toward the next.
class StateMachine
{
public:
  explicit StateMachine(const Hysteresis & hysteresis);

  /// Feeds one frame's assessment and returns the state after it.
  State update(const Assessment & assessment);

  /// Back to kNoInput with every count at zero.
  void reset() noexcept;

  State state() const noexcept {return state_;}
  /// Signal that caused the current state; kept until the state changes.
  Cause cause() const noexcept {return cause_;}
  /// Frames seen in the current state, counting the frame that entered it
  /// (1 on that frame). 0 after reset().
  std::size_t frames_in_state() const noexcept {return frames_in_state_;}
  const Hysteresis & hysteresis() const noexcept {return hysteresis_;}

private:
  Hysteresis hysteresis_;
  State state_{State::kNoInput};
  Cause cause_{Cause::kNone};
  std::size_t frames_in_state_{0};
  // Lengths of the current runs of consecutive frames, by level.
  std::size_t run_at_least_degraded_{0};
  std::size_t run_unsafe_{0};
  std::size_t run_below_unsafe_{0};
  std::size_t run_clear_{0};
  // Cause of the most recent frame at exactly kDegraded level, used when
  // stepping down from kUnsafe to kDegraded.
  Cause last_degraded_cause_{Cause::kNone};
};

/// Short stable name of a state or a signal, e.g. "UNSAFE", "S2 kept_per_frame".
const char * to_string(State state) noexcept;
const char * to_string(Cause cause) noexcept;

}  // namespace confidence_monitor

#endif  // CONFIDENCE_MONITOR__STATE_MACHINE_HPP_
