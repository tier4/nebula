// Copyright 2026 TIER IV, Inc.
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

#include "hw_retry.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <exception>
#include <stdexcept>
#include <string>
#include <vector>

using nebula::ros::retry_on_exception;
using std::chrono_literals::operator""ms;

namespace
{

/// @brief Throws on the first `failures` calls, then returns normally.
struct FlakyOperation
{
  int failures;
  int calls{0};

  void operator()()
  {
    ++calls;
    if (calls <= failures) {
      throw std::runtime_error("PTC Error: Timeout");
    }
  }
};

}  // namespace

TEST(TestHwRetry, FirstAttemptSucceedsWithoutWaiting)
{
  FlakyOperation operation{0};
  std::vector<std::chrono::milliseconds> sleeps;
  std::vector<int> failed_attempts;

  const bool succeeded = retry_on_exception(
    5, 500ms, [&]() { operation(); },
    [&](int attempt, int, const std::exception &) { failed_attempts.push_back(attempt); },
    [&](std::chrono::milliseconds delay) { sleeps.push_back(delay); });

  EXPECT_TRUE(succeeded);
  EXPECT_EQ(operation.calls, 1);
  EXPECT_TRUE(failed_attempts.empty());
  EXPECT_TRUE(sleeps.empty());
}

TEST(TestHwRetry, RetriesAfterAFailureWithTheGivenDelay)
{
  FlakyOperation operation{1};
  std::vector<std::chrono::milliseconds> sleeps;
  std::vector<int> failed_attempts;

  const bool succeeded = retry_on_exception(
    5, 500ms, [&]() { operation(); },
    [&](int attempt, int, const std::exception &) { failed_attempts.push_back(attempt); },
    [&](std::chrono::milliseconds delay) { sleeps.push_back(delay); });

  EXPECT_TRUE(succeeded);
  EXPECT_EQ(operation.calls, 2);
  EXPECT_EQ(failed_attempts, std::vector<int>{1});
  EXPECT_EQ(sleeps, std::vector<std::chrono::milliseconds>{500ms});
}

TEST(TestHwRetry, GivesUpAfterMaxAttemptsWithOneWaitBetweenEachPair)
{
  FlakyOperation operation{10};
  std::vector<std::chrono::milliseconds> sleeps;
  std::vector<int> failed_attempts;
  std::vector<int> reported_max_attempts;
  std::vector<std::string> reported_messages;

  const bool succeeded = retry_on_exception(
    5, 500ms, [&]() { operation(); },
    [&](int attempt, int max_attempts, const std::exception & e) {
      failed_attempts.push_back(attempt);
      reported_max_attempts.push_back(max_attempts);
      reported_messages.push_back(e.what());
    },
    [&](std::chrono::milliseconds delay) { sleeps.push_back(delay); });

  EXPECT_FALSE(succeeded);
  EXPECT_EQ(operation.calls, 5);
  EXPECT_EQ(failed_attempts, (std::vector<int>{1, 2, 3, 4, 5}));
  EXPECT_EQ(reported_max_attempts, (std::vector<int>(5, 5)));
  EXPECT_EQ(reported_messages, (std::vector<std::string>(5, "PTC Error: Timeout")));
  // Four waits for five attempts. A wait after the last attempt would make it five.
  EXPECT_EQ(sleeps, (std::vector<std::chrono::milliseconds>(4, 500ms)));
}

TEST(TestHwRetry, SingleAttemptNeverWaits)
{
  FlakyOperation operation{10};
  std::vector<std::chrono::milliseconds> sleeps;
  int failures_reported = 0;

  const bool succeeded = retry_on_exception(
    1, 8000ms, [&]() { operation(); },
    [&](int, int, const std::exception &) { ++failures_reported; },
    [&](std::chrono::milliseconds delay) { sleeps.push_back(delay); });

  EXPECT_FALSE(succeeded);
  EXPECT_EQ(operation.calls, 1);
  EXPECT_EQ(failures_reported, 1);
  EXPECT_TRUE(sleeps.empty());
}
