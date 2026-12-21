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

#include <cstddef>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "confidence_monitor/state_machine.hpp"

using confidence_monitor::assess;
using confidence_monitor::Assessment;
using confidence_monitor::Band;
using confidence_monitor::Cause;
using confidence_monitor::Hysteresis;
using confidence_monitor::Level;
using confidence_monitor::level_of;
using confidence_monitor::outside;
using confidence_monitor::SignalBounds;
using confidence_monitor::Signals;
using confidence_monitor::State;
using confidence_monitor::StateMachine;
using confidence_monitor::Thresholds;
using confidence_monitor::to_string;
using confidence_monitor::validate;

namespace
{

constexpr Assessment kClear{Level::kClear, Cause::kNone};
constexpr Assessment kDeg{Level::kDegraded, Cause::kKeptPerFrame};
constexpr Assessment kUns{Level::kUnsafe, Cause::kLowConfidenceShare};

// Feeds a sequence and returns the state after each frame.
std::vector<State> run(StateMachine & machine, const std::vector<Assessment> & seq)
{
  std::vector<State> states;
  for (const Assessment & a : seq) {
    states.push_back(machine.update(a));
  }
  return states;
}

std::vector<Assessment> repeat(const Assessment & a, std::size_t n)
{
  return std::vector<Assessment>(n, a);
}

// A started machine (past NO_INPUT) in NOMINAL.
StateMachine nominal_machine(std::size_t k_up, std::size_t k_down)
{
  StateMachine machine(Hysteresis{k_up, k_down});
  machine.update(kClear);
  return machine;
}

Thresholds two_sided_s2()
{
  Thresholds t;
  t.kept_per_frame.degraded = Band{4.0, 12.0};
  t.kept_per_frame.unsafe = Band{2.0, 16.0};
  return t;
}

}  // namespace

// ---- Bands, validation, assessment ------------------------------------------

TEST(Band, BoundsAreInsideAndUnsetSidesNeverBreach)
{
  const Band both{1.0, 2.0};
  EXPECT_FALSE(outside(both, 1.0));
  EXPECT_FALSE(outside(both, 2.0));
  EXPECT_FALSE(outside(both, 1.5));
  EXPECT_TRUE(outside(both, 0.999));
  EXPECT_TRUE(outside(both, 2.001));

  const Band low_only{1.0, std::nullopt};
  EXPECT_TRUE(outside(low_only, 0.5));
  EXPECT_FALSE(outside(low_only, 1e9));

  const Band none{};
  EXPECT_FALSE(outside(none, -1e9));
  EXPECT_FALSE(outside(none, 1e9));
}

TEST(ValidateThresholds, AcceptsEmptyAndOneSidedBounds)
{
  EXPECT_NO_THROW(validate(Thresholds{}));
  Thresholds t;
  t.mean_kept_confidence.degraded.low = 0.7;
  t.low_confidence_share.unsafe.high = 0.7;
  EXPECT_NO_THROW(validate(t));
  EXPECT_NO_THROW(validate(two_sided_s2()));
}

TEST(ValidateThresholds, RejectsNonFiniteInvertedAndNarrowerUnsafeBands)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();

  Thresholds t = two_sided_s2();
  t.kept_per_frame.degraded.low = nan;
  EXPECT_THROW(validate(t), std::invalid_argument);

  t = two_sided_s2();
  t.kept_per_frame.unsafe.high = inf;
  EXPECT_THROW(validate(t), std::invalid_argument);

  t = two_sided_s2();
  t.kept_per_frame.degraded = Band{5.0, 3.0};
  EXPECT_THROW(validate(t), std::invalid_argument);

  t = two_sided_s2();
  t.kept_per_frame.unsafe.low = 4.5;  // above degraded low 4.0
  EXPECT_THROW(validate(t), std::invalid_argument);

  t = two_sided_s2();
  t.kept_per_frame.unsafe.high = 11.0;  // below degraded high 12.0
  EXPECT_THROW(validate(t), std::invalid_argument);
}

TEST(LevelOf, UnsafeBeatsDegradedAndEmptyValueIsClear)
{
  const SignalBounds b = two_sided_s2().kept_per_frame;
  EXPECT_EQ(level_of(b, 8.0), Level::kClear);
  EXPECT_EQ(level_of(b, 4.0), Level::kClear);
  EXPECT_EQ(level_of(b, 3.0), Level::kDegraded);
  EXPECT_EQ(level_of(b, 13.0), Level::kDegraded);
  EXPECT_EQ(level_of(b, 1.0), Level::kUnsafe);
  EXPECT_EQ(level_of(b, 17.0), Level::kUnsafe);
  EXPECT_EQ(level_of(b, std::nullopt), Level::kClear);
}

TEST(Assess, HighestLevelWinsAndTiesGoToLowerSignalNumber)
{
  Thresholds t;
  t.mean_kept_confidence.degraded = Band{0.7, std::nullopt};
  t.mean_kept_confidence.unsafe = Band{0.6, std::nullopt};
  t.kept_per_frame = two_sided_s2().kept_per_frame;
  t.low_confidence_share.degraded = Band{std::nullopt, 0.55};
  t.low_confidence_share.unsafe = Band{std::nullopt, 0.65};

  Signals s;
  s.n_frames = 30;
  s.mean_kept_confidence = 0.75;
  s.kept_per_frame = 8.0;
  s.low_confidence_share = 0.5;
  Assessment a = assess(s, t);
  EXPECT_EQ(a.level, Level::kClear);
  EXPECT_EQ(a.cause, Cause::kNone);

  s.low_confidence_share = 0.7;  // S3 unsafe, S1 still clear
  a = assess(s, t);
  EXPECT_EQ(a.level, Level::kUnsafe);
  EXPECT_EQ(a.cause, Cause::kLowConfidenceShare);

  s.mean_kept_confidence = 0.65;  // S1 degraded: S3's unsafe still wins
  a = assess(s, t);
  EXPECT_EQ(a.level, Level::kUnsafe);
  EXPECT_EQ(a.cause, Cause::kLowConfidenceShare);

  s.low_confidence_share = 0.6;  // S1 and S3 both degraded: S1 named
  a = assess(s, t);
  EXPECT_EQ(a.level, Level::kDegraded);
  EXPECT_EQ(a.cause, Cause::kMeanKeptConfidence);
}

TEST(Assess, NothingKeptIsCaughtByS2NotByAnEmptyS1)
{
  Thresholds t = two_sided_s2();
  t.mean_kept_confidence.degraded = Band{0.7, std::nullopt};
  Signals s;
  s.n_frames = 30;
  s.mean_kept_confidence = std::nullopt;  // no kept detection in the window
  s.kept_per_frame = 0.0;
  s.low_confidence_share = std::nullopt;
  const Assessment a = assess(s, t);
  EXPECT_EQ(a.level, Level::kUnsafe);
  EXPECT_EQ(a.cause, Cause::kKeptPerFrame);
}

TEST(ValidateHysteresis, CountsMustBeAtLeastOne)
{
  EXPECT_NO_THROW(validate(Hysteresis{1, 1}));
  EXPECT_THROW(validate(Hysteresis{0, 30}), std::invalid_argument);
  EXPECT_THROW(validate(Hysteresis{5, 0}), std::invalid_argument);
  EXPECT_THROW(StateMachine(Hysteresis{0, 0}), std::invalid_argument);
}

// ---- State machine transitions ------------------------------------------------

TEST(StateMachine, StartsInNoInputWithNothingCounted)
{
  const StateMachine machine(Hysteresis{5, 30});
  EXPECT_EQ(machine.state(), State::kNoInput);
  EXPECT_EQ(machine.cause(), Cause::kNone);
  EXPECT_EQ(machine.frames_in_state(), 0u);
}

TEST(StateMachine, FirstFrameFromNoInputSetsStateDirectly)
{
  StateMachine a(Hysteresis{5, 30});
  EXPECT_EQ(a.update(kClear), State::kNominal);
  EXPECT_EQ(a.cause(), Cause::kNone);

  StateMachine b(Hysteresis{5, 30});
  EXPECT_EQ(b.update(kDeg), State::kDegraded);
  EXPECT_EQ(b.cause(), Cause::kKeptPerFrame);

  StateMachine c(Hysteresis{5, 30});
  EXPECT_EQ(c.update(kUns), State::kUnsafe);
  EXPECT_EQ(c.cause(), Cause::kLowConfidenceShare);
  EXPECT_EQ(c.frames_in_state(), 1u);
}

TEST(StateMachine, NominalToDegradedOnTheKUpthBreachFrame)
{
  StateMachine machine = nominal_machine(5, 30);
  const auto states = run(machine, repeat(kDeg, 5));
  for (std::size_t i = 0; i < 4; ++i) {
    EXPECT_EQ(states[i], State::kNominal) << "frame " << i;
  }
  EXPECT_EQ(states[4], State::kDegraded);
  EXPECT_EQ(machine.cause(), Cause::kKeptPerFrame);
  EXPECT_EQ(machine.frames_in_state(), 1u);
}

TEST(StateMachine, NominalToUnsafeDirectlyAfterKUpUnsafeFrames)
{
  StateMachine machine = nominal_machine(5, 30);
  const auto states = run(machine, repeat(kUns, 5));
  EXPECT_EQ(states[3], State::kNominal);
  EXPECT_EQ(states[4], State::kUnsafe);
  EXPECT_EQ(machine.cause(), Cause::kLowConfidenceShare);
}

TEST(StateMachine, MixedBreachEscalatesToDegradedThenUnsafe)
{
  StateMachine machine = nominal_machine(3, 30);
  // degraded, unsafe, degraded: 3 frames at least degraded, unsafe run 0.
  auto states = run(machine, {kDeg, kUns, kDeg});
  EXPECT_EQ(states.back(), State::kDegraded);
  states = run(machine, {kUns, kUns});
  EXPECT_EQ(states.back(), State::kDegraded);
  EXPECT_EQ(machine.update(kUns), State::kUnsafe);
  EXPECT_EQ(machine.frames_in_state(), 1u);
}

TEST(StateMachine, UnsafeRunThatStartedInNominalCountsTowardUnsafe)
{
  // Frames before the DEGRADED transition count toward UNSAFE: two
  // degraded frames, then unsafe ones. DEGRADED on frame 3 (k_up = 3 frames
  // at least degraded), UNSAFE on frame 5 (3 consecutive unsafe frames).
  StateMachine machine = nominal_machine(3, 30);
  const auto states = run(machine, {kDeg, kDeg, kUns, kUns, kUns});
  EXPECT_EQ(states[2], State::kDegraded);
  EXPECT_EQ(states[3], State::kDegraded);
  EXPECT_EQ(states[4], State::kUnsafe);
}

TEST(StateMachine, DegradedToNominalOnTheKDownthClearFrame)
{
  StateMachine machine = nominal_machine(5, 30);
  run(machine, repeat(kDeg, 5));
  ASSERT_EQ(machine.state(), State::kDegraded);
  const auto states = run(machine, repeat(kClear, 30));
  for (std::size_t i = 0; i < 29; ++i) {
    EXPECT_EQ(states[i], State::kDegraded) << "frame " << i;
  }
  EXPECT_EQ(states[29], State::kNominal);
  EXPECT_EQ(machine.cause(), Cause::kNone);
}

TEST(StateMachine, UnsafeToNominalDirectlyAfterKDownClearFrames)
{
  StateMachine machine = nominal_machine(5, 30);
  run(machine, repeat(kUns, 5));
  ASSERT_EQ(machine.state(), State::kUnsafe);
  const auto states = run(machine, repeat(kClear, 30));
  EXPECT_EQ(states[28], State::kUnsafe);
  EXPECT_EQ(states[29], State::kNominal);
}

TEST(StateMachine, UnsafeToDegradedNamesTheLatestDegradedSignal)
{
  StateMachine machine = nominal_machine(2, 4);
  run(machine, repeat(kUns, 2));
  ASSERT_EQ(machine.state(), State::kUnsafe);
  const Assessment s1_deg{Level::kDegraded, Cause::kMeanKeptConfidence};
  // Below unsafe for 4 frames, not all clear: step down to DEGRADED.
  const auto states = run(machine, {kDeg, kClear, s1_deg, kClear});
  EXPECT_EQ(states[2], State::kUnsafe);
  EXPECT_EQ(states[3], State::kDegraded);
  EXPECT_EQ(machine.cause(), Cause::kMeanKeptConfidence);
}

TEST(StateMachine, DegradedToUnsafe)
{
  StateMachine machine = nominal_machine(4, 30);
  run(machine, repeat(kDeg, 4));
  ASSERT_EQ(machine.state(), State::kDegraded);
  const auto states = run(machine, repeat(kUns, 4));
  EXPECT_EQ(states[2], State::kDegraded);
  EXPECT_EQ(states[3], State::kUnsafe);
}

TEST(StateMachine, ChatteringNearTheEscalationBoundStaysNominal)
{
  // Breach and clear alternating, and runs of k_up - 1 breaches: never
  // k_up consecutive breach frames, so never an escalation.
  StateMachine machine = nominal_machine(5, 30);
  for (int i = 0; i < 100; ++i) {
    EXPECT_EQ(machine.update(i % 2 == 0 ? kDeg : kClear), State::kNominal);
  }
  for (int i = 0; i < 20; ++i) {
    run(machine, repeat(kUns, 4));
    EXPECT_EQ(machine.update(kClear), State::kNominal);
  }
  EXPECT_EQ(machine.frames_in_state(), 201u);
}

TEST(StateMachine, ChatteringNearTheRecoveryBoundHoldsTheState)
{
  // Once DEGRADED, a single breach frame restarts the k_down clear count.
  StateMachine machine = nominal_machine(5, 30);
  run(machine, repeat(kDeg, 5));
  for (int round = 0; round < 10; ++round) {
    const auto states = run(machine, repeat(kClear, 29));
    EXPECT_EQ(states.back(), State::kDegraded);
    EXPECT_EQ(machine.update(kDeg), State::kDegraded);
  }
  EXPECT_EQ(machine.frames_in_state(), 301u);
  // Alternating unsafe and clear frames keep UNSAFE: the run below unsafe
  // never reaches k_down.
  run(machine, repeat(kUns, 5));
  ASSERT_EQ(machine.state(), State::kUnsafe);
  for (int i = 0; i < 100; ++i) {
    EXPECT_EQ(machine.update(i % 2 == 0 ? kClear : kUns), State::kUnsafe);
  }
}

TEST(StateMachine, CauseStaysFixedWhileTheStateIsHeld)
{
  StateMachine machine = nominal_machine(2, 30);
  run(machine, repeat(kDeg, 2));
  ASSERT_EQ(machine.cause(), Cause::kKeptPerFrame);
  const Assessment s3_deg{Level::kDegraded, Cause::kLowConfidenceShare};
  run(machine, repeat(s3_deg, 10));
  EXPECT_EQ(machine.state(), State::kDegraded);
  EXPECT_EQ(machine.cause(), Cause::kKeptPerFrame);
  EXPECT_EQ(machine.frames_in_state(), 11u);
}

TEST(StateMachine, ResetReturnsToNoInputAndForgetsRuns)
{
  StateMachine machine = nominal_machine(3, 30);
  run(machine, repeat(kDeg, 2));
  machine.reset();
  EXPECT_EQ(machine.state(), State::kNoInput);
  EXPECT_EQ(machine.cause(), Cause::kNone);
  EXPECT_EQ(machine.frames_in_state(), 0u);
  // The two degraded frames before the reset must not count.
  EXPECT_EQ(machine.update(kClear), State::kNominal);
  run(machine, repeat(kDeg, 2));
  EXPECT_EQ(machine.state(), State::kNominal);
}

TEST(StateMachine, CountsOfOneFollowTheLevelEveryFrame)
{
  // With k_up = k_down = 1 there is no hysteresis: after every frame the
  // state equals the frame's level. Checked over all 3^6 level sequences.
  const Assessment levels[] = {kClear, kDeg, kUns};
  const State expected[] = {State::kNominal, State::kDegraded, State::kUnsafe};
  for (int code = 0; code < 729; ++code) {
    StateMachine machine(Hysteresis{1, 1});
    int rest = code;
    for (int i = 0; i < 6; ++i) {
      const int pick = rest % 3;
      rest /= 3;
      ASSERT_EQ(machine.update(levels[pick]), expected[pick]) << "sequence " << code;
    }
  }
}

namespace
{

// Independent reference for the rules in state_machine.hpp, written from the
// history of levels instead of run counters.
bool last_n_all(
  const std::vector<Level> & history, std::size_t n, bool (* pred)(Level))
{
  if (history.size() < n) {
    return false;
  }
  for (std::size_t i = history.size() - n; i < history.size(); ++i) {
    if (!pred(history[i])) {
      return false;
    }
  }
  return true;
}

State reference_next(State current, const std::vector<Level> & history, const Hysteresis & h)
{
  auto unsafe = [](Level l) {return l == Level::kUnsafe;};
  auto at_least_degraded = [](Level l) {return l >= Level::kDegraded;};
  auto below_unsafe = [](Level l) {return l < Level::kUnsafe;};
  auto clear = [](Level l) {return l == Level::kClear;};
  if (current == State::kNoInput) {
    const Level l = history.back();
    return l == Level::kUnsafe ? State::kUnsafe :
           l == Level::kDegraded ? State::kDegraded : State::kNominal;
  }
  if (current != State::kUnsafe && last_n_all(history, h.k_up, unsafe)) {
    return State::kUnsafe;
  }
  if (current == State::kNominal && last_n_all(history, h.k_up, at_least_degraded)) {
    return State::kDegraded;
  }
  if (current == State::kUnsafe && last_n_all(history, h.k_down, clear)) {
    return State::kNominal;
  }
  if (current == State::kUnsafe && last_n_all(history, h.k_down, below_unsafe)) {
    return State::kDegraded;
  }
  if (current == State::kDegraded && last_n_all(history, h.k_down, clear)) {
    return State::kNominal;
  }
  return current;
}

}  // namespace

TEST(StateMachine, MatchesAHistoryBasedReferenceOnEverySequence)
{
  // Every sequence of 9 levels (3^9 = 19,683), with k_up = 2 and k_down = 3,
  // against a reference written from the rules without run counters.
  const Hysteresis h{2, 3};
  const Assessment levels[] = {kClear, kDeg, kUns};
  for (int code = 0; code < 19683; ++code) {
    StateMachine machine(h);
    State reference = State::kNoInput;
    std::vector<Level> history;
    int rest = code;
    for (int i = 0; i < 9; ++i) {
      const int pick = rest % 3;
      rest /= 3;
      history.push_back(levels[pick].level);
      reference = reference_next(reference, history, h);
      ASSERT_EQ(machine.update(levels[pick]), reference)
        << "sequence " << code << ", frame " << i;
    }
  }
}

TEST(StateMachine, NamesAreStable)
{
  EXPECT_EQ(std::string(to_string(State::kNoInput)), "NO_INPUT");
  EXPECT_EQ(std::string(to_string(State::kNominal)), "NOMINAL");
  EXPECT_EQ(std::string(to_string(State::kDegraded)), "DEGRADED");
  EXPECT_EQ(std::string(to_string(State::kUnsafe)), "UNSAFE");
  EXPECT_EQ(std::string(to_string(Cause::kNone)), "none");
  EXPECT_EQ(std::string(to_string(Cause::kMeanKeptConfidence)), "S1 mean_kept_confidence");
  EXPECT_EQ(std::string(to_string(Cause::kKeptPerFrame)), "S2 kept_per_frame");
  EXPECT_EQ(std::string(to_string(Cause::kLowConfidenceShare)), "S3 low_confidence_share");
}
