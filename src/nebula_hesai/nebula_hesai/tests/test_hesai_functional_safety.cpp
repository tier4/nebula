// Copyright 2025 TIER IV, Inc.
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

#include "nebula_hesai/diagnostics/functional_safety_advanced.hpp"
#include "nebula_hesai/diagnostics/packet_loss_diagnostic.hpp"
#include "nebula_hesai_decoders/decoders/functional_safety.hpp"

#include <boost/range/algorithm/sort.hpp>

#include <gtest/gtest-param-test.h>
#include <gtest/gtest.h>
#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#ifndef _TEST_RESOURCES_PATH
static_assert(false, " _TEST_RESOURCES_PATH is not defined");
#endif

using Severity = nebula::drivers::FunctionalSafetySeverity;
using diagnostic_msgs::msg::DiagnosticStatus;

struct CsvTestCase
{
  std::filesystem::path path;
  bool expected_valid;
  std::vector<nebula::ros::ErrorDefinition> expected_error_definitions;
};

struct PopulateStatusTestCase
{
  std::string name;
  Severity arg_severity;
  nebula::drivers::FunctionalSafetyErrorCodes arg_error_codes;

  std::vector<uint16_t> exempted_error_codes;
  uint8_t expected_status_level;  ///< DiagnosticStatus::{OK, WARN, ERROR}
};

namespace
{

std::vector<CsvTestCase> csv_test_cases()
{
  auto to_path = [](const std::string & name) {
    return std::filesystem::path(_TEST_RESOURCES_PATH) / "fusa_codes" / (name + ".csv");
  };
  return {
    {to_path("invalid_bigger_than_uint16"), false, {}},
    {to_path("invalid_lidar_state"), false, {}},
    {to_path("invalid_no_0x"), false, {}},
    {to_path("invalid_not_enough_fields"), false, {}},
    {to_path("valid_with_duplicates"),
     true,
     {
       {0x1111, "Aaa", Severity::OK},
     }},
    {to_path("valid_with_multi_severity_duplicates"),
     true,
     {
       {0x1111, "Aaa OR Bbb", Severity::ERROR},
     }},
    {to_path("valid_with_empty_lines"),
     true,
     {
       {0x1111, "Aaa", Severity::OK},
       {0x0a0b, "Bbb", Severity::OK},
     }},
    {to_path("valid_with_header"),
     true,
     {
       {0x1111, "Aaa", Severity::OK},
       {0x2222, "Bbb", Severity::WARNING},
       {0x3333, "Ccc", Severity::WARNING},
       {0x4444, "Ddd", Severity::ERROR},
       {0x5555, "Eee", Severity::ERROR},
     }},
  };
}

std::vector<nebula::ros::ErrorDefinition> error_definitions()
{
  return {
    {0x1111, "Aaa", Severity::OK},
    {0x2222, "Bbb", Severity::WARNING},
    {0x3333, "Ccc", Severity::ERROR},
  };
}

std::vector<PopulateStatusTestCase> populate_status_test_cases()
{
  return {
    // If no error codes are provided, the status level is the severity reported by the sensor
    {"no_codes_ok", Severity::OK, {}, {}, DiagnosticStatus::OK},
    {"no_codes_warn", Severity::WARNING, {}, {}, DiagnosticStatus::WARN},
    {"no_codes_error", Severity::ERROR, {}, {}, DiagnosticStatus::ERROR},
    // Error definitions override severity reported by the sensor
    {"def_ok", Severity::ERROR, {0x1111}, {}, DiagnosticStatus::OK},
    {"def_warn", Severity::ERROR, {0x2222}, {}, DiagnosticStatus::WARN},
    {"def_error", Severity::OK, {0x3333}, {}, DiagnosticStatus::ERROR},
    // The reported status is the worst severity of the non-exempted error codes
    {"exempt_ok_leave_error",
     Severity::OK,
     {0x1111, 0x2222, 0x3333},
     {0x1111},
     DiagnosticStatus::ERROR},
    {"exempt_error_leave_warn",
     Severity::OK,
     {0x1111, 0x2222, 0x3333},
     {0x3333},
     DiagnosticStatus::WARN},
    {"exempt_all_but_ok",
     Severity::OK,
     {0x1111, 0x2222, 0x3333},
     {0x2222, 0x3333},
     DiagnosticStatus::OK},
    // If all are exempted, the status is OK
    {"exempt_all",
     Severity::ERROR,
     {0x1111, 0x2222, 0x3333},
     {0x1111, 0x2222, 0x3333},
     DiagnosticStatus::OK},
  };
}

}  // namespace

class CsvReaderTest : public ::testing::TestWithParam<CsvTestCase>
{
};

TEST_P(CsvReaderTest, ReadCsv)
{
  const auto & test_case = GetParam();
  if (!test_case.expected_valid) {
    EXPECT_THROW(nebula::ros::read_error_definitions_from_csv(test_case.path), std::runtime_error);
    return;
  }

  std::vector<nebula::ros::ErrorDefinition> parsed;
  EXPECT_NO_THROW(parsed = nebula::ros::read_error_definitions_from_csv(test_case.path));

  auto expected = test_case.expected_error_definitions;

  boost::range::sort(parsed, [](const auto & a, const auto & b) { return a.code < b.code; });
  boost::range::sort(expected, [](const auto & a, const auto & b) { return a.code < b.code; });

  EXPECT_EQ(parsed, expected);
}

INSTANTIATE_TEST_SUITE_P(
  CsvReaderTest, CsvReaderTest, testing::ValuesIn(csv_test_cases()),
  [](const testing::TestParamInfo<CsvTestCase> & p) { return p.param.path.stem().string(); });

TEST(FunctionalSafetyAdvanced, ConstructorValidation)
{
  EXPECT_NO_THROW(nebula::ros::FunctionalSafetyAdvanced({}, {}));
  EXPECT_NO_THROW(nebula::ros::FunctionalSafetyAdvanced({{0x1111, "Aaa", Severity::OK}}, {}));
  EXPECT_NO_THROW(nebula::ros::FunctionalSafetyAdvanced({}, {0x1111}));
  EXPECT_NO_THROW(nebula::ros::FunctionalSafetyAdvanced({{0x1111, "Aaa", Severity::OK}}, {0x1111}));
}

class PopulateStatusTest : public ::testing::TestWithParam<PopulateStatusTestCase>
{
};

TEST_P(PopulateStatusTest, PopulateStatus)
{
  const auto & test_case = GetParam();
  nebula::ros::FunctionalSafetyAdvanced functional_safety_advanced(
    error_definitions(), test_case.exempted_error_codes);
  diagnostic_msgs::msg::DiagnosticStatus status;
  functional_safety_advanced.populate_status(
    test_case.arg_severity, test_case.arg_error_codes, status);
  EXPECT_EQ(status.level, test_case.expected_status_level);
}

INSTANTIATE_TEST_SUITE_P(
  PopulateStatusTest, PopulateStatusTest, testing::ValuesIn(populate_status_test_cases()),
  [](const testing::TestParamInfo<PopulateStatusTestCase> & p) { return p.param.name; });

TEST(FunctionalSafetyAdvanced, PopulateStatus)
{
  nebula::ros::FunctionalSafetyAdvanced functional_safety_advanced(error_definitions(), {});
  diagnostic_msgs::msg::DiagnosticStatus status;
  functional_safety_advanced.populate_status(Severity::OK, {0x1111}, status);
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "Operating nominally");
}

TEST(FunctionalSafetyAdvanced, ReadingAMissingCsvThrows)
{
  try {
    nebula::ros::read_error_definitions_from_csv("/nonexistent/error_definitions.csv");
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(e.what(), "Failed to open CSV file: /nonexistent/error_definitions.csv");
  }
}

TEST(FunctionalSafetyAdvanced, ErrorDefinitionsArePrintedWithCodeAndSeverity)
{
  std::ostringstream os;
  os << nebula::ros::ErrorDefinition{0x0a1b, "Aaa", Severity::WARNING} << ", "
     << nebula::ros::ErrorDefinition{0x1111, "Bbb", Severity::OK} << ", "
     << nebula::ros::ErrorDefinition{0xffff, "Ccc", Severity::ERROR};
  EXPECT_EQ(os.str(), "0x0a1b (WARNING), 0x1111 (OK), 0xffff (ERROR)");
}

TEST(FunctionalSafetyAdvanced, ErrorDefinitionsWithAnInvalidSeverityCannotBeReported)
{
  // Characterization: an error definition with a severity that is not one of the known ones makes
  // reporting the status of the code throw. (The CSV reader never produces such definitions.)
  const auto invalid_severity = static_cast<Severity>(9);
  nebula::ros::FunctionalSafetyAdvanced functional_safety_advanced(
    {{0x1111, "Aaa", invalid_severity}}, {});
  diagnostic_msgs::msg::DiagnosticStatus status;
  try {
    functional_safety_advanced.populate_status(Severity::OK, {0x1111}, status);
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(e.what(), "Unknown severity level: 9");
  }
}

TEST(FunctionalSafetyAdvanced, PopulateStatusListsKnownUnknownAndExemptedCodes)
{
  nebula::ros::FunctionalSafetyAdvanced functional_safety_advanced(error_definitions(), {0x2222});
  diagnostic_msgs::msg::DiagnosticStatus status;
  functional_safety_advanced.populate_status(Severity::OK, {0x3333, 0x2222, 0x7777}, status);

  // 0x3333 is an error, 0x7777 has no definition and is reported with the sensor severity (OK)
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, "Sensor reports 2 errors");
  std::map<std::string, std::string> values;
  for (const auto & kv : status.values) {
    values[kv.key] = kv.value;
  }
  EXPECT_EQ(values.at("0x3333"), "[E] Ccc");
  EXPECT_EQ(values.at("0x2222"), "[Exempted] [W] Bbb");
  EXPECT_EQ(values.at("0x7777"), "[O] Unknown error");
}

TEST(FunctionalSafetyStatusStrings, DescribeTheSeverityAndNumberOfErrors)
{
  using nebula::ros::detail::error_codes_to_string;
  using nebula::ros::detail::status_to_string;

  EXPECT_EQ(status_to_string(Severity::OK, 0), "Operating nominally");
  EXPECT_EQ(status_to_string(Severity::WARNING, 0), "Unknown warning");
  EXPECT_EQ(status_to_string(Severity::ERROR, 0), "Unknown error");
  EXPECT_EQ(status_to_string(Severity::OK, 2), "Sensor reports OK, but sent 2 error codes.");
  EXPECT_EQ(status_to_string(Severity::WARNING, 3), "Sensor reports 3 warnings");
  EXPECT_EQ(status_to_string(Severity::ERROR, 1), "Sensor reports 1 errors");

  EXPECT_EQ(error_codes_to_string({}), "No error codes");
  EXPECT_EQ(error_codes_to_string({0x1}), "0x0001");
  EXPECT_EQ(error_codes_to_string({0x1234, 0xabcd}), "0x1234, 0xabcd");
}

namespace
{
/// Writes a CSV with a single line into a temporary file and parses it
std::vector<nebula::ros::ErrorDefinition> parse_csv_line(const std::string & line)
{
  const auto path =
    std::filesystem::temp_directory_path() / ("hesai_fusa_" + std::to_string(::getpid()) + ".csv");
  {
    std::ofstream file(path);
    file << line << "\n";
  }
  try {
    auto result = nebula::ros::read_error_definitions_from_csv(path);
    std::filesystem::remove(path);
    return result;
  } catch (...) {
    std::filesystem::remove(path);
    throw;
  }
}
}  // namespace

TEST(FunctionalSafetyAdvanced, FaultCodeBoundsAreChecked)
{
  const auto max = parse_csv_line("0xFFFF;Max;ERROR");
  ASSERT_EQ(max.size(), 1U);
  EXPECT_EQ(max[0].code, 0xFFFF);

  EXPECT_THROW(parse_csv_line("0x10000;Too big;ERROR"), std::runtime_error);
  EXPECT_THROW(parse_csv_line("1234;No prefix;ERROR"), std::runtime_error);
  EXPECT_THROW(parse_csv_line("0;Too short;ERROR"), std::runtime_error);
  // Characterization: a code without digits is not rejected with a line-specific error, but with
  // the exception of std::stoul
  EXPECT_THROW(parse_csv_line("0x;No digits;ERROR"), std::invalid_argument);
}

TEST(PacketLossDiagnosticTask, SeverityDependsOnTheNumberOfLostPacketsSinceTheLastRun)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  nebula::ros::PacketLossDiagnosticTask task(3, clock);

  const auto run = [&task]() {
    diagnostic_updater::DiagnosticStatusWrapper wrapper;
    task.run(wrapper);
    return static_cast<DiagnosticStatus>(wrapper);
  };

  auto status = run();
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "No packet loss");

  task.on_lost(1);
  task.on_lost(1);
  status = run();
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_EQ(status.message, "Slight packet loss");
  EXPECT_EQ(status.values.at(0).key, "Lost packets");
  EXPECT_EQ(status.values.at(0).value, "2");
  EXPECT_EQ(status.values.at(1).value, "3");

  // The count is reset after each run, and the threshold itself already is an error
  task.on_lost(3);
  status = run();
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, "Severe packet loss");

  task.on_lost(100);
  EXPECT_EQ(run().level, DiagnosticStatus::ERROR);
  EXPECT_EQ(run().level, DiagnosticStatus::OK);
}
