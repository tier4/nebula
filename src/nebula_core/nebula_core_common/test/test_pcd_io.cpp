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

#include "nebula_core_common/io/pcd.hpp"
#include "nebula_core_common/point_types.hpp"

#include <gtest/gtest.h>
#include <unistd.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#ifndef NEBULA_CORE_COMMON_TEST_RESOURCES_DIR
#error "NEBULA_CORE_COMMON_TEST_RESOURCES_DIR must be defined"
#endif

namespace
{

namespace fs = std::filesystem;
using nebula::drivers::PointCloud;
using nebula::drivers::PointField;
using nebula::drivers::PointXYZ;
using nebula::drivers::PointXYZIR;
using nebula::drivers::io::PcdReader;
using nebula::drivers::io::PcdWriter;

class PcdIoTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    temp_dir_ =
      fs::temp_directory_path() / fs::path("nebula_pcd_test_" + std::to_string(::getpid()));
    fs::create_directories(temp_dir_);
  }

  void TearDown() override { fs::remove_all(temp_dir_); }

  static void write_text_file(const fs::path & path, const std::string & content)
  {
    std::ofstream file(path, std::ios::binary);
    ASSERT_TRUE(file.is_open());
    file << content;
    ASSERT_TRUE(file.good());
  }

  static fs::path fixture_path(const fs::path & relative_path)
  {
    return fs::path(NEBULA_CORE_COMMON_TEST_RESOURCES_DIR) / relative_path;
  }

  fs::path temp_dir_;
};

TEST_F(PcdIoTest, ReadHandCraftedAsciiPointXYZ)
{
  const auto path = fixture_path("pcd/ascii_xyz.pcd");
  ASSERT_TRUE(fs::exists(path));

  const auto cloud = PcdReader::read<PointXYZ>(path.string());
  ASSERT_EQ(cloud.size(), 2U);
  EXPECT_FLOAT_EQ(cloud[0].x, 1.5F);
  EXPECT_FLOAT_EQ(cloud[0].y, -2.25F);
  EXPECT_FLOAT_EQ(cloud[0].z, 3.0F);
  EXPECT_FLOAT_EQ(cloud[1].x, -4.5F);
  EXPECT_FLOAT_EQ(cloud[1].y, 5.125F);
  EXPECT_FLOAT_EQ(cloud[1].z, 6.75F);
}

TEST_F(PcdIoTest, ReadHandCraftedBinaryPointXYZ)
{
  const auto path = fixture_path("pcd/binary_xyz_pcl.pcd");
  ASSERT_TRUE(fs::exists(path));

  const auto cloud = PcdReader::read<PointXYZ>(path.string());
  ASSERT_EQ(cloud.size(), 2U);
  EXPECT_FLOAT_EQ(cloud[0].x, 1.25F);
  EXPECT_FLOAT_EQ(cloud[0].y, 2.5F);
  EXPECT_FLOAT_EQ(cloud[0].z, -3.75F);
  EXPECT_FLOAT_EQ(cloud[1].x, -10.0F);
  EXPECT_FLOAT_EQ(cloud[1].y, 20.0F);
  EXPECT_FLOAT_EQ(cloud[1].z, 30.0F);
}

TEST_F(PcdIoTest, RoundTripBinaryPointXYZ)
{
  PointCloud<PointXYZ> input_cloud;
  input_cloud.push_back(PointXYZ{1.0F, 2.0F, 3.0F});
  input_cloud.push_back(PointXYZ{-4.5F, 5.5F, -6.5F});
  input_cloud.push_back(PointXYZ{0.0F, -0.125F, 42.25F});

  const auto path = temp_dir_ / "round_trip_xyz.pcd";
  PcdWriter::write_binary(path.string(), input_cloud);

  const auto loaded_cloud = PcdReader::read<PointXYZ>(path.string());
  ASSERT_EQ(loaded_cloud.size(), input_cloud.size());
  for (size_t i = 0; i < input_cloud.size(); ++i) {
    EXPECT_FLOAT_EQ(loaded_cloud[i].x, input_cloud[i].x);
    EXPECT_FLOAT_EQ(loaded_cloud[i].y, input_cloud[i].y);
    EXPECT_FLOAT_EQ(loaded_cloud[i].z, input_cloud[i].z);
  }
}

TEST_F(PcdIoTest, RoundTripBinaryPointXYZIRWithPadding)
{
  PointCloud<PointXYZIR> input_cloud;
  PointXYZIR p0{};
  p0.x = 1.0F;
  p0.y = 2.0F;
  p0.z = 3.0F;
  p0.intensity = 10.5F;
  p0.ring = 3U;
  input_cloud.push_back(p0);

  PointXYZIR p1{};
  p1.x = -4.5F;
  p1.y = 5.5F;
  p1.z = -6.5F;
  p1.intensity = 42.0F;
  p1.ring = 511U;
  input_cloud.push_back(p1);

  const auto path = temp_dir_ / "round_trip_xyzir.pcd";
  PcdWriter::write_binary(path.string(), input_cloud);

  const auto loaded_cloud = PcdReader::read<PointXYZIR>(path.string());
  ASSERT_EQ(loaded_cloud.size(), input_cloud.size());
  for (size_t i = 0; i < input_cloud.size(); ++i) {
    EXPECT_FLOAT_EQ(loaded_cloud[i].x, input_cloud[i].x);
    EXPECT_FLOAT_EQ(loaded_cloud[i].y, input_cloud[i].y);
    EXPECT_FLOAT_EQ(loaded_cloud[i].z, input_cloud[i].z);
    EXPECT_FLOAT_EQ(loaded_cloud[i].intensity, input_cloud[i].intensity);
    EXPECT_EQ(loaded_cloud[i].ring, input_cloud[i].ring);
  }
}

TEST_F(PcdIoTest, BinaryCompressedFormatThrows)
{
  const auto path = temp_dir_ / "compressed.pcd";
  write_text_file(
    path,
    "# .PCD v0.7 - Point Cloud Data file format\n"
    "VERSION 0.7\n"
    "FIELDS x y z\n"
    "SIZE 4 4 4\n"
    "TYPE F F F\n"
    "COUNT 1 1 1\n"
    "WIDTH 1\n"
    "HEIGHT 1\n"
    "POINTS 1\n"
    "DATA binary_compressed\n");

  EXPECT_THROW(static_cast<void>(PcdReader::read<PointXYZ>(path.string())), std::runtime_error);
}

/// A point with one field of each data type, to cover all parsers
struct AllTypesPoint
{
  int8_t i8;
  uint8_t u8;
  int16_t i16;
  uint16_t u16;
  int32_t i32;
  uint32_t u32;
  float f32;
  double f64;

  static std::array<PointField, 8> fields()
  {
    return {
      PointField{"i8", offsetof(AllTypesPoint, i8), PointField::DataType::Int8, 1},
      PointField{"u8", offsetof(AllTypesPoint, u8), PointField::DataType::UInt8, 1},
      PointField{"i16", offsetof(AllTypesPoint, i16), PointField::DataType::Int16, 1},
      PointField{"u16", offsetof(AllTypesPoint, u16), PointField::DataType::UInt16, 1},
      PointField{"i32", offsetof(AllTypesPoint, i32), PointField::DataType::Int32, 1},
      PointField{"u32", offsetof(AllTypesPoint, u32), PointField::DataType::UInt32, 1},
      PointField{"f32", offsetof(AllTypesPoint, f32), PointField::DataType::Float32, 1},
      PointField{"f64", offsetof(AllTypesPoint, f64), PointField::DataType::Float64, 1}};
  }
};

/// A point type that claims two overlapping fields
struct OverlappingPoint
{
  float x;
  float y;

  static std::array<PointField, 2> fields()
  {
    return {
      PointField{"x", 0, PointField::DataType::Float32, 1},
      PointField{"y", 2, PointField::DataType::Float32, 1}};
  }
};

constexpr const char * all_types_header =
  "VERSION .7\n"
  "FIELDS i8 u8 i16 u16 i32 u32 f32 f64\n"
  "SIZE 1 1 2 2 4 4 4 8\n"
  "TYPE I U I U I U F F\n"
  "COUNT 1 1 1 1 1 1 1 1\n"
  "WIDTH 2\n"
  "HEIGHT 1\n"
  "POINTS 2\n";

std::string header_with(const std::string & fields, const std::string & rest)
{
  return "FIELDS " + fields + "\n" + rest;
}

TEST_F(PcdIoTest, ReadAsciiWithAllDataTypes)
{
  const auto path = temp_dir_ / "all_types.pcd";
  write_text_file(
    path, std::string(all_types_header) +
            "DATA ascii\n"
            "-5 200 -300 60000 -70000 4000000000 1.5 -2.25e3\n"
            "127 0 32767 65535 2147483647 0 0.125 1e-3\n");

  const auto cloud = PcdReader::read<AllTypesPoint>(path.string());
  ASSERT_EQ(cloud.size(), 2U);
  EXPECT_EQ(cloud[0].i8, -5);
  EXPECT_EQ(cloud[0].u8, 200U);
  EXPECT_EQ(cloud[0].i16, -300);
  EXPECT_EQ(cloud[0].u16, 60000U);
  EXPECT_EQ(cloud[0].i32, -70000);
  EXPECT_EQ(cloud[0].u32, 4000000000U);
  EXPECT_FLOAT_EQ(cloud[0].f32, 1.5F);
  EXPECT_DOUBLE_EQ(cloud[0].f64, -2250.0);
  EXPECT_EQ(cloud[1].i8, 127);
  EXPECT_EQ(cloud[1].u8, 0U);
  EXPECT_EQ(cloud[1].i16, 32767);
  EXPECT_EQ(cloud[1].u16, 65535U);
  EXPECT_EQ(cloud[1].i32, 2147483647);
  EXPECT_EQ(cloud[1].u32, 0U);
  EXPECT_FLOAT_EQ(cloud[1].f32, 0.125F);
  EXPECT_DOUBLE_EQ(cloud[1].f64, 0.001);
}

TEST_F(PcdIoTest, RoundTripBinaryWithAllDataTypes)
{
  PointCloud<AllTypesPoint> input;
  input.push_back(
    AllTypesPoint{-1, 255, -32768, 65535, -2147483647 - 1, 4294967295U, -0.5F, 1e100});
  input.push_back(AllTypesPoint{127, 0, 32767, 0, 2147483647, 0, 3.25F, -1e-100});

  const auto path = temp_dir_ / "round_trip_all_types.pcd";
  PcdWriter::write_binary(path.string(), input);

  const auto output = PcdReader::read<AllTypesPoint>(path.string());
  ASSERT_EQ(output.size(), 2U);
  for (size_t i = 0; i < 2; ++i) {
    EXPECT_EQ(output[i].i8, input[i].i8);
    EXPECT_EQ(output[i].u8, input[i].u8);
    EXPECT_EQ(output[i].i16, input[i].i16);
    EXPECT_EQ(output[i].u16, input[i].u16);
    EXPECT_EQ(output[i].i32, input[i].i32);
    EXPECT_EQ(output[i].u32, input[i].u32);
    EXPECT_FLOAT_EQ(output[i].f32, input[i].f32);
    EXPECT_DOUBLE_EQ(output[i].f64, input[i].f64);
  }

  // Integer types are written as I (signed) or U (unsigned), floating point types as F.
  std::ifstream file(path);
  std::stringstream content;
  content << file.rdbuf();
  // Alignment gaps are described by `_` fields
  EXPECT_NE(content.str().find("\nFIELDS i8 u8 i16 u16 _ i32 u32 f32 _ f64\n"), std::string::npos);
  EXPECT_NE(content.str().find("\nSIZE 1 1 2 2 1 4 4 4 1 8\n"), std::string::npos);
  EXPECT_NE(content.str().find("\nTYPE I U I U U I U F U F\n"), std::string::npos);
  EXPECT_NE(content.str().find("\nCOUNT 1 1 1 1 2 1 1 1 4 1\n"), std::string::npos);
}

TEST_F(PcdIoTest, WrittenHeaderDescribesPaddingBytes)
{
  PointCloud<PointXYZIR> cloud;
  cloud.push_back(PointXYZIR{});
  const auto path = temp_dir_ / "header.pcd";
  PcdWriter::write_binary(path.string(), cloud);

  std::ifstream file(path, std::ios::binary);
  std::string header;
  for (std::string line; std::getline(file, line) && line.rfind("DATA", 0) != 0;) {
    header += line + "\n";
  }

  // Fields at 0, 4, 8, 16 and 20 in a 32 byte struct: padding is filled up with `_` fields
  EXPECT_EQ(
    header,
    "# .PCD v0.7 - Point Cloud Data file format\n"
    "VERSION 0.7\n"
    "FIELDS x y z _ intensity ring _\n"
    "SIZE 4 4 4 1 4 2 1\n"
    "TYPE F F F U F U U\n"
    "COUNT 1 1 1 4 1 1 10\n"
    "WIDTH 1\n"
    "HEIGHT 1\n"
    "VIEWPOINT 0 0 0 1 0 0 0\n"
    "POINTS 1\n");

  // 7 header lines + data: the file ends with the 32 raw bytes of the point
  EXPECT_EQ(fs::file_size(path), header.size() + std::string("DATA binary\n").size() + 32);
}

TEST_F(PcdIoTest, EmptyCloudRoundTrips)
{
  const auto path = temp_dir_ / "empty.pcd";
  PcdWriter::write_binary(path.string(), PointCloud<PointXYZ>{});
  EXPECT_TRUE(PcdReader::read<PointXYZ>(path.string()).empty());
}

TEST_F(PcdIoTest, WriteToAnUnwritablePathThrows)
{
  const auto path = temp_dir_ / "missing_dir" / "out.pcd";
  try {
    PcdWriter::write_binary(path.string(), PointCloud<PointXYZ>{});
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_EQ(std::string(e.what()), "Failed to open PCD file for writing: " + path.string());
  }
}

TEST_F(PcdIoTest, WriteToAFullDeviceThrows)
{
  if (!fs::exists("/dev/full")) {
    GTEST_SKIP() << "/dev/full is not available";
  }

  PointCloud<PointXYZ> cloud;
  cloud.resize(10000, PointXYZ{1.F, 2.F, 3.F});
  try {
    PcdWriter::write_binary("/dev/full", cloud);
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_EQ(std::string(e.what()), "Error writing PCD file: /dev/full");
  }
}

TEST_F(PcdIoTest, OverlappingFieldsCannotBeWritten)
{
  PointCloud<OverlappingPoint> cloud;
  cloud.push_back(OverlappingPoint{1.F, 2.F});
  EXPECT_THROW(
    PcdWriter::write_binary((temp_dir_ / "overlap.pcd").string(), cloud), std::runtime_error);
}

TEST_F(PcdIoTest, InvalidDataTypesAreRejected)
{
  const auto invalid = static_cast<PointField::DataType>(99);
  EXPECT_THROW(
    static_cast<void>(nebula::drivers::io::detail::datatype_to_pcd_type(invalid)),
    std::runtime_error);
  EXPECT_THROW(
    static_cast<void>(nebula::drivers::io::detail::datatype_size(invalid)), std::runtime_error);

  EXPECT_EQ(nebula::drivers::io::detail::datatype_size(PointField::DataType::Float64), 8U);
  EXPECT_EQ(nebula::drivers::io::detail::datatype_to_pcd_type(PointField::DataType::Int32), 'I');
  EXPECT_EQ(nebula::drivers::io::detail::pcd_type_size('F', 4), 4U);
}

TEST_F(PcdIoTest, ReadMissingFileThrows)
{
  const auto path = temp_dir_ / "does_not_exist.pcd";
  try {
    static_cast<void>(PcdReader::read<PointXYZ>(path.string()));
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_EQ(std::string(e.what()), "Failed to open PCD file: " + path.string());
  }
}

TEST_F(PcdIoTest, UnknownDataFormatThrows)
{
  const auto path = temp_dir_ / "unknown_format.pcd";
  write_text_file(
    path,
    header_with("x y z", "SIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 1\nPOINTS 1\nDATA csv\n"));
  try {
    static_cast<void>(PcdReader::read<PointXYZ>(path.string()));
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(e.what(), "Unknown DATA format: csv");
  }
}

struct HeaderErrorCase
{
  std::string name;
  std::string content;
  std::string expected_message;
};

TEST_F(PcdIoTest, MalformedHeadersAreRejectedWithAnExplanation)
{
  const std::string size_type_count = "SIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n";
  const std::vector<HeaderErrorCase> cases = {
    {"no_data_line", "FIELDS x y z\n" + size_type_count + "WIDTH 1\n",
     "Malformed PCD header: missing DATA line"},
    {"empty_file", "", "Malformed PCD header: missing DATA line"},
    {"only_comments", "# nothing\n\n   \n", "Malformed PCD header: missing DATA line"},
    {"no_fields_line", "WIDTH 1\nDATA ascii\n", "Malformed PCD header: missing FIELDS line"},
    {"no_size_line", "FIELDS x y z\nTYPE F F F\nCOUNT 1 1 1\nDATA ascii\n",
     "Malformed PCD header: missing SIZE line"},
    {"no_type_line", "FIELDS x y z\nSIZE 4 4 4\nCOUNT 1 1 1\nDATA ascii\n",
     "Malformed PCD header: missing TYPE line"},
    {"zero_count", "FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 0 1\nDATA ascii\n",
     "Malformed PCD header: invalid COUNT value"},
    {"zero_size", "FIELDS x y z\nSIZE 4 0 4\nTYPE F F F\nCOUNT 1 1 1\nDATA ascii\n",
     "Malformed PCD header: missing SIZE line"},
    {"size_before_fields", "SIZE 4 4 4\nFIELDS x y z\nDATA ascii\n",
     "SIZE count does not match FIELDS count"},
    {"size_count_mismatch", "FIELDS x y z\nSIZE 4 4\nDATA ascii\n",
     "SIZE count does not match FIELDS count"},
    {"type_count_mismatch", "FIELDS x y z\nSIZE 4 4 4\nTYPE F F F F\nDATA ascii\n",
     "TYPE count does not match FIELDS count"},
    {"count_count_mismatch", "FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1\nDATA ascii\n",
     "COUNT count does not match FIELDS count"},
    {"fields_without_names", "FIELDS\nDATA ascii\n", "Malformed PCD header line: FIELDS"},
    {"size_without_values", "FIELDS x\nSIZE\nDATA ascii\n", "Malformed PCD header line: SIZE"},
    {"type_without_values", "FIELDS x\nSIZE 4\nTYPE\nDATA ascii\n",
     "Malformed PCD header line: TYPE"},
    {"count_without_values", "FIELDS x\nSIZE 4\nTYPE F\nCOUNT\nDATA ascii\n",
     "Malformed PCD header line: COUNT"},
    {"width_without_value", "FIELDS x\nWIDTH\nDATA ascii\n", "Malformed PCD header line: WIDTH"},
    {"height_without_value", "FIELDS x\nHEIGHT\nDATA ascii\n", "Malformed PCD header line: HEIGHT"},
    {"points_without_value", "FIELDS x\nPOINTS\nDATA ascii\n", "Malformed PCD header line: POINTS"},
    {"data_without_value", "FIELDS x\nDATA\n", "Malformed PCD header line: DATA"},
  };

  for (const auto & test_case : cases) {
    SCOPED_TRACE(test_case.name);
    const auto path = temp_dir_ / (test_case.name + ".pcd");
    write_text_file(path, test_case.content);
    try {
      static_cast<void>(PcdReader::read<PointXYZ>(path.string()));
      ADD_FAILURE() << "expected an exception";
    } catch (const std::runtime_error & e) {
      EXPECT_EQ(std::string(e.what()), test_case.expected_message);
    }
  }
}

TEST_F(PcdIoTest, NumbersInTheHeaderAreValidated)
{
  const auto path = temp_dir_ / "bad_number.pcd";
  write_text_file(path, "FIELDS x y z\nSIZE four 4 4\nTYPE F F F\nCOUNT 1 1 1\nDATA ascii\n");
  EXPECT_THROW(static_cast<void>(PcdReader::read<PointXYZ>(path.string())), std::invalid_argument);

  write_text_file(
    path, "FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nWIDTH 99999999999999999999\nDATA ascii\n");
  EXPECT_THROW(static_cast<void>(PcdReader::read<PointXYZ>(path.string())), std::out_of_range);
}

TEST_F(PcdIoTest, HeaderCommentsBlankLinesAndUnknownKeywordsAreIgnored)
{
  const auto path = temp_dir_ / "lenient.pcd";
  write_text_file(
    path,
    "# a comment\n"
    "\n"
    "   VERSION 0.7   \n"
    "VIEWPOINT 0 0 0 1 0 0 0\n"
    "NONSENSE 1 2 3\r\n"
    "FIELDS\tx y\tz\r\n"
    "SIZE 4 4 4\r\n"
    "TYPE F F F\r\n"
    "COUNT 1 1 1\r\n"
    "WIDTH 2\r\n"
    "HEIGHT 1\r\n"
    "DATA ascii\r\n"
    "1 2 3\r\n"
    "4 5 6\r\n");

  const auto cloud = PcdReader::read<PointXYZ>(path.string());
  ASSERT_EQ(cloud.size(), 2U);
  EXPECT_FLOAT_EQ(cloud[1].z, 6.F);
}

TEST_F(PcdIoTest, PointCountDefaultsToWidthTimesHeight)
{
  const auto path = temp_dir_ / "width_height.pcd";
  write_text_file(
    path,
    "FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 2\nHEIGHT 2\nDATA ascii\n"
    "1 1 1\n2 2 2\n3 3 3\n4 4 4\n5 5 5\n");
  const auto cloud = PcdReader::read<PointXYZ>(path.string());
  // POINTS is missing: 2 * 2 points are read, the surplus line is ignored
  ASSERT_EQ(cloud.size(), 4U);
  EXPECT_FLOAT_EQ(cloud[3].x, 4.F);

  // POINTS takes precedence over WIDTH * HEIGHT
  write_text_file(
    path,
    "FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 2\nHEIGHT 2\nPOINTS 1\nDATA ascii\n"
    "1 1 1\n2 2 2\n");
  EXPECT_EQ(PcdReader::read<PointXYZ>(path.string()).size(), 1U);
}

TEST_F(PcdIoTest, TruncatedAsciiDataThrows)
{
  const auto path = temp_dir_ / "truncated_ascii.pcd";
  write_text_file(
    path,
    "FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nPOINTS 3\nDATA ascii\n1 2 3\n4 5 6\n");
  try {
    static_cast<void>(PcdReader::read<PointXYZ>(path.string()));
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(e.what(), "Unexpected end of file while reading ASCII data");
  }
}

TEST_F(PcdIoTest, AsciiLineWithTooFewValuesThrows)
{
  const auto path = temp_dir_ / "short_line.pcd";
  write_text_file(
    path, "FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nPOINTS 1\nDATA ascii\n1 2\n");
  try {
    static_cast<void>(PcdReader::read<PointXYZ>(path.string()));
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(e.what(), "Not enough values in ASCII line");
  }
}

TEST_F(PcdIoTest, AsciiValuesThatAreNotNumbersThrow)
{
  const auto path = temp_dir_ / "nan_value.pcd";
  write_text_file(
    path, "FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nPOINTS 1\nDATA ascii\n1 two 3\n");
  EXPECT_THROW(static_cast<void>(PcdReader::read<PointXYZ>(path.string())), std::invalid_argument);

  write_text_file(
    path, "FIELDS i32\nSIZE 4\nTYPE I\nCOUNT 1\nPOINTS 1\nDATA ascii\n99999999999999999999999\n");
  EXPECT_THROW(static_cast<void>(PcdReader::read<AllTypesPoint>(path.string())), std::out_of_range);
}

TEST_F(PcdIoTest, AsciiIntegersAreTruncatedToTheTargetType)
{
  // Characterization: values are parsed as 64 bit integers and then narrowed without a range
  // check. 300 does not fit a uint8_t and becomes 44, -1 becomes 255.
  const auto path = temp_dir_ / "narrowing.pcd";
  write_text_file(
    path, "FIELDS u8 i8\nSIZE 1 1\nTYPE U I\nCOUNT 1 1\nPOINTS 2\nDATA ascii\n300 200\n-1 -129\n");
  const auto cloud = PcdReader::read<AllTypesPoint>(path.string());
  ASSERT_EQ(cloud.size(), 2U);
  EXPECT_EQ(cloud[0].u8, 44U);
  EXPECT_EQ(cloud[0].i8, static_cast<int8_t>(200));
  EXPECT_EQ(cloud[1].u8, 255U);
  EXPECT_EQ(cloud[1].i8, 127);
}

TEST_F(PcdIoTest, TruncatedBinaryDataThrows)
{
  const auto path = temp_dir_ / "truncated_binary.pcd";
  {
    std::ofstream file(path, std::ios::binary);
    file << "FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nPOINTS 2\nDATA binary\n";
    const float values[5] = {1.F, 2.F, 3.F, 4.F, 5.F};  // 5 of the 6 floats
    file.write(reinterpret_cast<const char *>(values), sizeof(values));
  }
  try {
    static_cast<void>(PcdReader::read<PointXYZ>(path.string()));
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(e.what(), "Unexpected end of file while reading binary data");
  }
}

TEST_F(PcdIoTest, FieldsAreMatchedByNameAndExtraFieldsAreSkipped)
{
  // The PCD has an additional field `foo` (2 values) between y and z, and misses the point type's
  // other fields. `z` is read from the right place, unmatched point fields stay zero.
  const auto path = temp_dir_ / "extra_fields.pcd";
  write_text_file(
    path,
    "FIELDS x foo y z\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 2 1 1\nPOINTS 1\nDATA ascii\n"
    "1 9 9 2 3\n");
  const auto ascii = PcdReader::read<PointXYZIR>(path.string());
  ASSERT_EQ(ascii.size(), 1U);
  EXPECT_FLOAT_EQ(ascii[0].x, 1.F);
  EXPECT_FLOAT_EQ(ascii[0].y, 2.F);
  EXPECT_FLOAT_EQ(ascii[0].z, 3.F);
  EXPECT_FLOAT_EQ(ascii[0].intensity, 0.F);
  EXPECT_EQ(ascii[0].ring, 0U);

  {
    std::ofstream file(path, std::ios::binary);
    file << "FIELDS x foo y z\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 2 1 1\nPOINTS 1\nDATA binary\n";
    const float values[5] = {1.F, 9.F, 9.F, 2.F, 3.F};
    file.write(reinterpret_cast<const char *>(values), sizeof(values));
  }
  const auto binary = PcdReader::read<PointXYZIR>(path.string());
  ASSERT_EQ(binary.size(), 1U);
  EXPECT_FLOAT_EQ(binary[0].x, 1.F);
  EXPECT_FLOAT_EQ(binary[0].y, 2.F);
  EXPECT_FLOAT_EQ(binary[0].z, 3.F);
  EXPECT_FLOAT_EQ(binary[0].intensity, 0.F);
}

TEST_F(PcdIoTest, BinaryFieldsLargerThanTheTargetFieldAreCopiedPartially)
{
  // The PCD stores `x` as a double but PointXYZ has a float: only the first 4 bytes are copied
  // (the raw bytes of the double), which is not a numeric conversion.
  const auto path = temp_dir_ / "double_x.pcd";
  const double x = 1.0;
  {
    std::ofstream file(path, std::ios::binary);
    file << "FIELDS x\nSIZE 8\nTYPE F\nCOUNT 1\nPOINTS 1\nDATA binary\n";
    file.write(reinterpret_cast<const char *>(&x), sizeof(x));
  }
  const auto cloud = PcdReader::read<PointXYZ>(path.string());
  ASSERT_EQ(cloud.size(), 1U);
  float expected = 0.F;
  std::memcpy(&expected, &x, sizeof(float));
  EXPECT_EQ(cloud[0].x, expected);
  EXPECT_NE(cloud[0].x, 1.F);
}

}  // namespace

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
