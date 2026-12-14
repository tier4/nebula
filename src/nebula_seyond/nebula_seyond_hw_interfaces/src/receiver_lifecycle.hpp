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
#ifndef NEBULA_SEYOND_HW_INTERFACES__RECEIVER_LIFECYCLE_HPP_
#define NEBULA_SEYOND_HW_INTERFACES__RECEIVER_LIFECYCLE_HPP_

#include <optional>

namespace nebula::drivers::detail
{
// Keep ownership on join failure: destroying a still-joinable thread is fatal.
template <typename Socket>
void stop_receiver(std::optional<Socket> & socket)
{
  if (!socket) return;
  socket->unsubscribe();
  socket.reset();
}
}  // namespace nebula::drivers::detail

#endif  // NEBULA_SEYOND_HW_INTERFACES__RECEIVER_LIFECYCLE_HPP_
