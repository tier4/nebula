// Copyright 2024 TIER IV, Inc.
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

#include <rosbag2_storage/serialized_bag_message.hpp>

#include <cstdint>
#include <type_traits>
#include <utility>

namespace nebula::ros
{

namespace detail
{

template <typename MessageT, typename = void>
struct HasRecvTimestamp : std::false_type
{
};

template <typename MessageT>
struct HasRecvTimestamp<MessageT, std::void_t<decltype(std::declval<MessageT>().recv_timestamp)>>
: std::true_type
{
};

// The receive timestamp is `recv_timestamp` from Iron on and `time_stamp` before that.
template <typename MessageT>
uint64_t get_timestamp_ns(const MessageT & bag_message)
{
  if constexpr (HasRecvTimestamp<MessageT>::value) {
    return bag_message.recv_timestamp;
  } else {
    return bag_message.time_stamp;
  }
}

}  // namespace detail

inline uint64_t get_timestamp_ns(const rosbag2_storage::SerializedBagMessage & bag_message)
{
  return detail::get_timestamp_ns(bag_message);
}

}  // namespace nebula::ros
