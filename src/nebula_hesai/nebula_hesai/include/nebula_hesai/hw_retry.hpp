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

#pragma once

#include <chrono>
#include <exception>
#include <thread>

namespace nebula::ros
{

/// @brief Call @p operation until it returns without throwing, at most @p max_attempts times.
/// @param max_attempts Maximum number of calls to @p operation.
/// @param delay Sleep between two consecutive attempts. There is no sleep after the last attempt.
/// @param operation Callable taking no arguments. Throwing a std::exception counts as a failure.
/// @param on_failure Called as `on_failure(attempt, max_attempts, exception)` after each failure,
/// with `attempt` counting from 1.
/// @return true if an attempt returned normally, false if every attempt threw.
template <typename Operation, typename OnFailure>
bool retry_on_exception(
  int max_attempts, std::chrono::milliseconds delay, Operation && operation,
  OnFailure && on_failure)
{
  for (int attempt = 1; attempt <= max_attempts; ++attempt) {
    try {
      operation();
      return true;
    } catch (const std::exception & e) {
      on_failure(attempt, max_attempts, e);
    }
    if (attempt < max_attempts) {
      std::this_thread::sleep_for(delay);
    }
  }
  return false;
}

}  // namespace nebula::ros
