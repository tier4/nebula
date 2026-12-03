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

#include "nebula_hesai/hw_retry.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <exception>
#include <stdexcept>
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

TEST(TestHwRetry, FirstAttemptSucceeds)
{
  FlakyOperation operation{0};
  std::vector<int> failed_attempts;

  const bool succeeded = retry_on_exception(
    5, 0ms, [&]() { operation(); },
    [&](int attempt, int, const std::exception &) { failed_attempts.push_back(attempt); });

  EXPECT_TRUE(succeeded);
  EXPECT_EQ(operation.calls, 1);
  EXPECT_TRUE(failed_attempts.empty());
}

TEST(TestHwRetry, SucceedsAfterOneFailure)
{
  FlakyOperation operation{1};
  std::vector<int> failed_attempts;

  const bool succeeded = retry_on_exception(
    5, 0ms, [&]() { operation(); },
    [&](int attempt, int, const std::exception &) { failed_attempts.push_back(attempt); });

  EXPECT_TRUE(succeeded);
  EXPECT_EQ(operation.calls, 2);
  EXPECT_EQ(failed_attempts, std::vector<int>{1});
}

TEST(TestHwRetry, GivesUpAfterMaxAttempts)
{
  FlakyOperation operation{10};
  std::vector<int> failed_attempts;
  std::vector<int> reported_max_attempts;

  const bool succeeded = retry_on_exception(
    5, 0ms, [&]() { operation(); },
    [&](int attempt, int max_attempts, const std::exception & e) {
      failed_attempts.push_back(attempt);
      reported_max_attempts.push_back(max_attempts);
      EXPECT_STREQ(e.what(), "PTC Error: Timeout");
    });

  EXPECT_FALSE(succeeded);
  EXPECT_EQ(operation.calls, 5);
  EXPECT_EQ(failed_attempts, (std::vector<int>{1, 2, 3, 4, 5}));
  EXPECT_EQ(reported_max_attempts, (std::vector<int>(5, 5)));
}

TEST(TestHwRetry, SingleAttemptDoesNotSleep)
{
  FlakyOperation operation{10};

  const auto start = std::chrono::steady_clock::now();
  const bool succeeded =
    retry_on_exception(1, 1000ms, [&]() { operation(); }, [](int, int, const std::exception &) {});
  const auto elapsed = std::chrono::steady_clock::now() - start;

  EXPECT_FALSE(succeeded);
  EXPECT_EQ(operation.calls, 1);
  EXPECT_LT(elapsed, 500ms);
}

TEST(TestHwRetry, SleepsBetweenAttempts)
{
  FlakyOperation operation{10};

  const auto start = std::chrono::steady_clock::now();
  retry_on_exception(3, 20ms, [&]() { operation(); }, [](int, int, const std::exception &) {});
  const auto elapsed = std::chrono::steady_clock::now() - start;

  EXPECT_EQ(operation.calls, 3);
  EXPECT_GE(elapsed, 40ms);
}
