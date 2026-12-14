// Copyright (C) 2021 - Innovusion Inc.
// All Rights Reserved.
// SPDX-License-Identifier: BSD-2-Clause
// Receiver-to-line mappings of the public Seyond lidar SDK (robinw_channel_mapping,
// robinelite_channel_mapping). Provenance and the BSD-2-Clause grant:
// ../../VENDOR_PROVENANCE.md and ../../LICENSE.vendor.
#ifndef NEBULA_SEYOND_DECODERS__ROBIN_CHANNEL_MAPPING_HPP_
#define NEBULA_SEYOND_DECODERS__ROBIN_CHANNEL_MAPPING_HPP_

#include <cstdint>

namespace nebula::drivers
{

/// Robin W: line of each (set, receiver) pair within one facet; facets add 48.
inline constexpr uint8_t robinw_channel_mapping[48] = {
  0, 4, 8,  12, 16, 20, 24, 28, 32, 36, 40, 44, 1, 5, 9,  13, 17, 21, 25, 29, 33, 37, 41, 45,
  2, 6, 10, 14, 18, 22, 26, 30, 34, 38, 42, 46, 3, 7, 11, 15, 19, 23, 27, 31, 35, 39, 43, 47,
};

/// Robin Elite (E1X): line of each (set, receiver) pair; inset lines add 96.
inline constexpr uint8_t robinelite_channel_mapping[96] = {
  1,  17, 33, 48, 64, 80, 3,  19, 35, 50, 66, 82, 5,  21, 37, 52, 68, 84, 7,  23, 39, 54, 70, 86,
  9,  25, 41, 56, 72, 88, 11, 27, 43, 58, 74, 90, 13, 29, 45, 60, 76, 92, 15, 31, 47, 62, 78, 94,
  0,  2,  4,  49, 51, 53, 6,  8,  10, 55, 57, 59, 12, 14, 16, 61, 63, 65, 18, 20, 22, 67, 69, 71,
  24, 26, 28, 73, 75, 77, 30, 32, 34, 79, 81, 83, 36, 38, 40, 85, 87, 89, 42, 44, 46, 91, 93, 95,
};

}  // namespace nebula::drivers

#endif  // NEBULA_SEYOND_DECODERS__ROBIN_CHANNEL_MAPPING_HPP_
