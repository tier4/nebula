// Copyright 2026 TIER IV, Inc.
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <map>
#include <string>
#include <utility>

namespace nebula::drivers
{
// Values follow diagnostic_msgs DiagnosticStatus without requiring ROS in common code.
inline std::pair<unsigned char, std::string> robosense_diagnostic_summary(
  const std::map<std::string, std::string> & info, bool stale)
{
  if (stale) return {3, "DIFOP data stale or not received"};
  const auto sync = info.find("sync_status");
  if (
    sync == info.end() ||
    (sync->second != "success" && sync->second != "gps_time_sync_successful" &&
     sync->second != "ptp_time_sync_successful")) {
    return {1, "Clock synchronization lost or unavailable"};
  }
  return {0, "OK"};
}
}  // namespace nebula::drivers
