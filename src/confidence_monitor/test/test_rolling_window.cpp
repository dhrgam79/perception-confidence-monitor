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

#include <stdexcept>
#include <string>

#include "confidence_monitor/window.hpp"

using confidence_monitor::RollingWindow;

TEST(RollingWindow, ZeroCapacityIsRejected)
{
  EXPECT_THROW(RollingWindow<int>(0), std::invalid_argument);
}

TEST(RollingWindow, FillsInOrderBeforeEvicting)
{
  RollingWindow<int> window(3);
  EXPECT_TRUE(window.empty());
  EXPECT_FALSE(window.full());
  EXPECT_EQ(window.capacity(), 3u);

  window.push(10);
  window.push(20);
  EXPECT_EQ(window.size(), 2u);
  EXPECT_FALSE(window.full());
  EXPECT_EQ(window.oldest(), 10);
  EXPECT_EQ(window.newest(), 20);

  window.push(30);
  EXPECT_TRUE(window.full());
  EXPECT_EQ(window.at(0), 10);
  EXPECT_EQ(window.at(1), 20);
  EXPECT_EQ(window.at(2), 30);
}

TEST(RollingWindow, EvictsOldestAndKeepsOrderAcrossWrapAround)
{
  RollingWindow<int> window(3);
  for (int value = 1; value <= 7; ++value) {
    window.push(value);
  }
  // Last three pushed, oldest first: 5, 6, 7. Seven pushes wrap the ring twice.
  EXPECT_EQ(window.size(), 3u);
  EXPECT_EQ(window.at(0), 5);
  EXPECT_EQ(window.at(1), 6);
  EXPECT_EQ(window.at(2), 7);
  EXPECT_EQ(window.oldest(), 5);
  EXPECT_EQ(window.newest(), 7);
}

TEST(RollingWindow, CapacityOneHoldsOnlyTheNewest)
{
  RollingWindow<std::string> window(1);
  window.push("a");
  window.push("b");
  EXPECT_EQ(window.size(), 1u);
  EXPECT_EQ(window.oldest(), "b");
  EXPECT_EQ(window.newest(), "b");
}

TEST(RollingWindow, OutOfRangeAccessThrows)
{
  RollingWindow<int> window(2);
  EXPECT_THROW(window.oldest(), std::out_of_range);
  EXPECT_THROW(window.newest(), std::out_of_range);
  window.push(1);
  EXPECT_THROW(window.at(1), std::out_of_range);
}

TEST(RollingWindow, ClearEmptiesAndRefillsFromScratch)
{
  RollingWindow<int> window(2);
  window.push(1);
  window.push(2);
  window.push(3);
  window.clear();
  EXPECT_TRUE(window.empty());
  window.push(4);
  EXPECT_EQ(window.size(), 1u);
  EXPECT_EQ(window.oldest(), 4);
  window.push(5);
  window.push(6);
  EXPECT_EQ(window.at(0), 5);
  EXPECT_EQ(window.at(1), 6);
}
