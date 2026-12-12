// Copyright 2026 TIER IV, Inc.
// SPDX-License-Identifier: Apache-2.0
#pragma once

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
