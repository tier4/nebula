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

#ifndef NEBULA_SEYOND_HW_INTERFACES__SENSOR_STATE_HPP_
#define NEBULA_SEYOND_HW_INTERFACES__SENSOR_STATE_HPP_

// Parsers for the sensor's own report of its settings, so setup can leave
// settings that already match alone. Each returns nothing when a reply is not
// understood; callers then fall back to writing, except for the network, which
// is never written blind.

#include <nlohmann/json.hpp>

#include <cmath>
#include <cstdlib>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace nebula::drivers::detail
{

struct SeyondNetworkState
{
  std::string netmask;
  std::string gateway;
};

inline std::string trim(const std::string & value)
{
  const auto begin = value.find_first_not_of(" \t\r\n\"");
  if (begin == std::string::npos) return {};
  const auto end = value.find_last_not_of(" \t\r\n\"");
  return value.substr(begin, end - begin + 1);
}

/// Value of `key = value` (or `key=value`) on its own line.
inline std::optional<std::string> ini_value(const std::string & text, const std::string & key)
{
  std::istringstream lines(text);
  std::string line;
  while (std::getline(lines, line)) {
    const auto equals = line.find('=');
    if (equals != std::string::npos && trim(line.substr(0, equals)) == key) {
      return trim(line.substr(equals + 1));
    }
  }
  return std::nullopt;
}

/// The three reply formats of `get_network`: JSON, space-separated key=value, and INI.
inline std::optional<SeyondNetworkState> parse_network_reply(const std::string & reply)
{
  try {
    const auto json = nlohmann::json::parse(reply);
    const auto & ipv4 = json.at("response").at("IPv4");
    return SeyondNetworkState{
      ipv4.at("NETWORK").get<std::string>(), ipv4.at("GATEWAY").get<std::string>()};
  } catch (const std::exception &) {
  }

  std::optional<std::string> netmask;
  std::optional<std::string> gateway;
  if (reply.find("IP=") != std::string::npos) {
    std::istringstream fields(reply);
    std::string field;
    while (fields >> field) {
      const auto equals = field.find('=');
      if (equals == std::string::npos) continue;
      const auto key = field.substr(0, equals);
      if (key == "netmask") netmask = field.substr(equals + 1);
      if (key == "gateway") gateway = field.substr(equals + 1);
    }
  } else {
    netmask = ini_value(reply, "mask");
    gateway = ini_value(reply, "gateway");
  }
  if (!netmask || !gateway || netmask->empty() || gateway->empty()) return std::nullopt;
  return SeyondNetworkState{*netmask, *gateway};
}

/// One key of a `get_i_config <section> <key>` reply: JSON or an INI section.
inline std::optional<std::string> parse_i_config_value(
  const std::string & reply, const std::string & section, const std::string & key)
{
  try {
    const auto json = nlohmann::json::parse(reply);
    const auto & value = json.at("response").at(key);
    return value.is_string() ? value.get<std::string>() : value.dump();
  } catch (const std::exception &) {
  }

  const auto header = "[" + section + "]";
  const auto start = reply.find(header);
  if (start == std::string::npos) return std::nullopt;
  auto body = reply.substr(start + header.size());
  const auto next = body.find('[');
  if (next != std::string::npos) body.resize(next);
  return ini_value(body, key);
}

/// Comma- or space-separated numbers, or nothing if any field is not a finite number.
inline std::optional<std::vector<double>> parse_numbers(const std::string & text)
{
  std::string normalized = text;
  for (auto & character : normalized) {
    if (character == ',') character = ' ';
  }
  std::istringstream fields(normalized);
  std::vector<double> numbers;
  std::string field;
  while (fields >> field) {
    char * end = nullptr;
    const double value = std::strtod(field.c_str(), &end);
    if (end == field.c_str() || *end != '\0' || !std::isfinite(value)) return std::nullopt;
    numbers.push_back(value);
  }
  if (numbers.empty()) return std::nullopt;
  return numbers;
}

/// Whether a reported setting already equals the one setup would write. Only
/// the fields being written are compared, so trailing reported fields (such as
/// a destination address after the ports) do not force a rewrite.
inline bool setting_matches(const std::string & reported, const std::string & desired)
{
  const auto wanted = parse_numbers(desired);
  if (!wanted) return trim(reported) == trim(desired);

  // Keep only as many leading fields as the desired value has.
  std::string normalized = trim(reported);
  for (auto & character : normalized) {
    if (character == ',') character = ' ';
  }
  std::istringstream fields(normalized);
  std::string head;
  std::string field;
  for (size_t index = 0; index < wanted->size() && fields >> field; ++index) {
    head += (index ? " " : "") + field;
  }
  const auto have = parse_numbers(head);
  if (!have || have->size() != wanted->size()) return false;
  for (size_t index = 0; index < wanted->size(); ++index) {
    if (std::abs((*have)[index] - (*wanted)[index]) > 1e-6) return false;
  }
  return true;
}

}  // namespace nebula::drivers::detail

#endif  // NEBULA_SEYOND_HW_INTERFACES__SENSOR_STATE_HPP_
