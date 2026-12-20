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

#include "confidence_monitor_msgs/msg/monitor_state.hpp"

// Milestone 1 smoke test: the interfaces package is found, its generated C++
// header compiles and links, and a default-constructed message reads NO_INPUT,
// so a consumer never mistakes an unset message for NOMINAL.
TEST(Skeleton, DefaultMonitorStateIsNoInput)
{
  const confidence_monitor_msgs::msg::MonitorState msg;
  EXPECT_EQ(msg.state, confidence_monitor_msgs::msg::MonitorState::NO_INPUT);
  EXPECT_EQ(msg.cause, confidence_monitor_msgs::msg::MonitorState::CAUSE_NONE);
}
