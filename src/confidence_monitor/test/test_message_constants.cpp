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

#include <cstdint>

#include "confidence_monitor/state_machine.hpp"
#include "confidence_monitor_msgs/msg/monitor_state.hpp"

// The core library has no ROS dependency, so it repeats the state and cause
// numbers from MonitorState.msg. These checks fail the build if the two drift
// apart, so the ROS node (milestone 6) can copy the values across unchanged.

using confidence_monitor::Cause;
using confidence_monitor::State;
using Msg = confidence_monitor_msgs::msg::MonitorState;

static_assert(static_cast<std::uint8_t>(State::kNoInput) == Msg::NO_INPUT, "NO_INPUT");
static_assert(static_cast<std::uint8_t>(State::kNominal) == Msg::NOMINAL, "NOMINAL");
static_assert(static_cast<std::uint8_t>(State::kDegraded) == Msg::DEGRADED, "DEGRADED");
static_assert(static_cast<std::uint8_t>(State::kUnsafe) == Msg::UNSAFE, "UNSAFE");
static_assert(static_cast<std::uint8_t>(Cause::kNone) == Msg::CAUSE_NONE, "CAUSE_NONE");
static_assert(
  static_cast<std::uint8_t>(Cause::kMeanKeptConfidence) == Msg::CAUSE_MEAN_KEPT_CONFIDENCE,
  "CAUSE_MEAN_KEPT_CONFIDENCE");
static_assert(
  static_cast<std::uint8_t>(Cause::kKeptPerFrame) == Msg::CAUSE_KEPT_DETECTIONS_PER_FRAME,
  "CAUSE_KEPT_DETECTIONS_PER_FRAME");
static_assert(
  static_cast<std::uint8_t>(Cause::kLowConfidenceShare) == Msg::CAUSE_LOW_CONFIDENCE_SHARE,
  "CAUSE_LOW_CONFIDENCE_SHARE");

TEST(MessageConstants, DefaultMessageAndDefaultCoreStateAgree)
{
  const Msg msg;
  EXPECT_EQ(msg.state, static_cast<std::uint8_t>(State::kNoInput));
  EXPECT_EQ(msg.cause, static_cast<std::uint8_t>(Cause::kNone));
}
