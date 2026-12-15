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

#include "nebula_core_decoders/angles.hpp"
#include "nebula_core_decoders/point_filters/downsample_mask.hpp"

#include <nebula_core_common/loggers/console_logger.hpp>
#include <nebula_core_common/nebula_common.hpp>
#include <nebula_core_common/point_types.hpp>

#include <gtest/gtest.h>
#include <png.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <ios>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#ifndef _TEST_RESOURCES_PATH
static_assert(false, " _TEST_RESOURCES_PATH is not defined");
#endif

static std::filesystem::path downsample_mask_path()
{
  return std::filesystem::path(_TEST_RESOURCES_PATH) / "downsample_masks";
}

TEST(TestDownsampleMask, TestDithering)
{
  using nebula::drivers::point_filters::g_default_dither_transform;
  using nebula::drivers::point_filters::impl::dither;
  using nebula::drivers::point_filters::impl::GrayscaleImage;

  size_t quantization_levels = 10;
  size_t w = 10;
  size_t h = 10;

  std::vector<uint32_t> keep_quantiles = {0, 33, 50, 67, 100};

  for (uint32_t quantile : keep_quantiles) {
    auto image_path = downsample_mask_path() / ("q" + std::to_string(quantile) + ".png");
    ASSERT_TRUE(std::filesystem::is_regular_file(image_path));

    auto in = GrayscaleImage::read(image_path);
    GrayscaleImage out{in.get_width(), in.get_height()};
    dither(in, out, quantization_levels, g_default_dither_transform);

    size_t n_kept = 0;
    for (size_t x = 0; x < w; ++x) {
      for (size_t y = 0; y < h; ++y) {
        uint8_t px = out.get_pixel(x, y);
        EXPECT_TRUE(px == 0 || px == 255);
        n_kept += out.get_pixel(x, y) / 255;
      }
    }

    EXPECT_NEAR(n_kept, quantile, 9);
    EXPECT_LE(n_kept, quantile);

    if (quantile % quantization_levels == 0) {
      EXPECT_EQ(n_kept, quantile);
    }
  }
}

TEST(TestDownsampleMask, TestFilter)
{
  using nebula::drivers::AngleRange;
  using nebula::drivers::MilliDegrees;
  using nebula::drivers::NebulaPoint;
  using nebula::drivers::loggers::ConsoleLogger;
  using nebula::drivers::point_filters::DownsampleMaskFilter;
  using nebula::drivers::point_filters::g_default_dither_transform;

  auto logger = std::make_shared<ConsoleLogger>("TestFilter");
  auto image_path = downsample_mask_path() / ("q50.png");
  AngleRange<int32_t, MilliDegrees> azi_range_mdeg{-5, 5};
  uint16_t azi_step_mdeg = 1;
  uint8_t n_channels = 10;

  DownsampleMaskFilter f{
    image_path.native(),       azi_range_mdeg, azi_step_mdeg, n_channels, logger, false,
    g_default_dither_transform};

  size_t n_kept = 0;
  int32_t azi_kept_min = std::numeric_limits<int32_t>::max();
  int32_t azi_kept_max = std::numeric_limits<int32_t>::min();
  uint8_t channel_kept_min = std::numeric_limits<uint8_t>::max();
  uint8_t channel_kept_max = std::numeric_limits<uint8_t>::min();

  // Test points across the whole range, and also slightly outside the bounds (bound +-1)
  for (int32_t azimuth_mdeg = azi_range_mdeg.start - 1; azimuth_mdeg < azi_range_mdeg.end + 1;
       azimuth_mdeg += azi_step_mdeg) {
    for (uint8_t channel = 0; channel < n_channels + 1; ++channel) {
      NebulaPoint p{};
      p.channel = channel;
      p.azimuth = nebula::drivers::deg2rad(azimuth_mdeg / 1000.);

      if (!f.excluded(p)) {
        n_kept++;
        azi_kept_min = std::min(azi_kept_min, azimuth_mdeg);
        azi_kept_max = std::max(azi_kept_max, azimuth_mdeg);
        channel_kept_min = std::min(channel_kept_min, channel);
        channel_kept_max = std::max(channel_kept_max, channel);
      }
    }
  }

  // Exactly one point for each mask pixel has been checked, number of points kept shall be equal to
  // the mask's number of white pixels
  EXPECT_EQ(n_kept, 50);

  // The mask has white pixels at all borders, so it is expected that points at all borders have
  // been kept. It is also expected that no points beyond the borders have been kept. The upper
  // bounds are exclusive, thus `max - 1` here
  EXPECT_EQ(azi_kept_min, azi_range_mdeg.start);
  EXPECT_EQ(azi_kept_max, azi_range_mdeg.end - 1);
  EXPECT_EQ(channel_kept_min, 0);
  EXPECT_EQ(channel_kept_max, n_channels - 1);
}

TEST(TestDownsampleMask, TestImageRoundTrip)
{
  using nebula::drivers::point_filters::impl::GrayscaleImage;

  auto path = std::filesystem::temp_directory_path() / "nebula_test_downsample_mask_round_trip.png";

  GrayscaleImage out{3, 2};
  for (size_t y = 0; y < out.get_height(); ++y) {
    for (size_t x = 0; x < out.get_width(); ++x) {
      out.set_pixel(x, y, static_cast<uint8_t>(50 * (y * out.get_width() + x)));
    }
  }
  out.write(path);

  auto in = GrayscaleImage::read(path);
  std::filesystem::remove(path);

  ASSERT_EQ(in.get_width(), out.get_width());
  ASSERT_EQ(in.get_height(), out.get_height());
  for (size_t y = 0; y < out.get_height(); ++y) {
    for (size_t x = 0; x < out.get_width(); ++x) {
      EXPECT_EQ(in.get_pixel(x, y), out.get_pixel(x, y));
    }
  }
}

TEST(TestDownsampleMask, TestImageReadFailure)
{
  using nebula::drivers::point_filters::impl::GrayscaleImage;

  EXPECT_THROW(
    GrayscaleImage::read(downsample_mask_path() / "does_not_exist.png"), std::runtime_error);
  EXPECT_THROW(GrayscaleImage::read(__FILE__), std::runtime_error);
}

/// Write `pixels` as a single-row PNG of the given libpng format and return whether
/// `GrayscaleImage::read` rejects it.
template <typename SampleT>
static bool read_rejects_format(png_uint_32 format, const std::vector<SampleT> & pixels)
{
  using nebula::drivers::point_filters::impl::GrayscaleImage;

  auto path = std::filesystem::temp_directory_path() / "nebula_test_downsample_mask_format.png";

  png_image png{};
  png.version = PNG_IMAGE_VERSION;
  png.width = static_cast<png_uint_32>(pixels.size() / PNG_IMAGE_SAMPLE_CHANNELS(format));
  png.height = 1;
  png.format = format;
  if (png_image_write_to_file(&png, path.c_str(), 0, pixels.data(), 0, nullptr) == 0) {
    ADD_FAILURE() << "Could not write " << path << ": " << png.message;
    return false;
  }

  bool rejected = false;
  try {
    GrayscaleImage::read(path);
  } catch (const std::runtime_error &) {
    rejected = true;
  }

  std::filesystem::remove(path);
  return rejected;
}

TEST(TestDownsampleMask, TestImageReadRejectsNonGrayscale)
{
  EXPECT_FALSE(read_rejects_format<uint8_t>(PNG_FORMAT_GRAY, {0, 128, 255}));

  EXPECT_TRUE(read_rejects_format<uint8_t>(PNG_FORMAT_RGB, {0, 0, 0, 128, 128, 128}));
  EXPECT_TRUE(read_rejects_format<uint8_t>(PNG_FORMAT_RGBA, {0, 0, 0, 255, 128, 128, 128, 255}));
  EXPECT_TRUE(read_rejects_format<uint8_t>(PNG_FORMAT_GA, {0, 255, 128, 255}));
  EXPECT_TRUE(read_rejects_format<uint16_t>(PNG_FORMAT_LINEAR_Y, {0, 32768, 65535}));
}

TEST(TestDownsampleMask, TestImageReadOversized)
{
  using nebula::drivers::point_filters::impl::GrayscaleImage;

  // A PNG whose header claims 2147483647 x 2147483647 pixels, followed by an empty IDAT chunk
  const std::vector<uint8_t> png = {
    0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a, 0x00, 0x00, 0x00, 0x0d, 0x49, 0x48, 0x44,
    0x52, 0x7f, 0xff, 0xff, 0xff, 0x7f, 0xff, 0xff, 0xff, 0x08, 0x00, 0x00, 0x00, 0x00, 0x31,
    0xa2, 0x54, 0xba, 0x00, 0x00, 0x00, 0x00, 0x49, 0x44, 0x41, 0x54, 0x35, 0xaf, 0x06, 0x1e};

  auto path = std::filesystem::temp_directory_path() / "nebula_test_downsample_mask_oversized.png";
  {
    std::ofstream file{path, std::ios::binary};
    for (uint8_t byte : png) {
      file.put(static_cast<char>(byte));
    }
  }

  EXPECT_THROW(GrayscaleImage::read(path), std::exception);
  std::filesystem::remove(path);
}

namespace
{

/// Logger that remembers what it was asked to log.
class RecordingLogger : public nebula::drivers::loggers::Logger
{
public:
  void debug(const std::string & message) override { debugs.push_back(message); }
  void info(const std::string & message) override { infos.push_back(message); }
  void warn(const std::string & message) override { warns.push_back(message); }
  void error(const std::string & message) override { errors.push_back(message); }
  std::shared_ptr<nebula::drivers::loggers::Logger> child(const std::string &) override
  {
    return std::make_shared<RecordingLogger>();
  }

  std::vector<std::string> debugs, infos, warns, errors;
};

/// A fresh, empty directory for one test, removed again afterwards.
class TempDir
{
public:
  explicit TempDir(const std::string & name)
  : path_(std::filesystem::temp_directory_path() / ("nebula_test_downsample_mask_" + name))
  {
    std::filesystem::remove_all(path_);
    std::filesystem::create_directories(path_);
  }
  ~TempDir()
  {
    // A test may have made the directory read-only
    std::filesystem::permissions(path_, std::filesystem::perms::owner_all);
    std::filesystem::remove_all(path_);
  }
  [[nodiscard]] const std::filesystem::path & path() const { return path_; }

private:
  std::filesystem::path path_;
};

using nebula::drivers::AngleRange;
using nebula::drivers::MilliDegrees;
using nebula::drivers::point_filters::DownsampleMaskFilter;
using nebula::drivers::point_filters::g_default_dither_transform;
using nebula::drivers::point_filters::impl::dither;
using nebula::drivers::point_filters::impl::GrayscaleImage;

GrayscaleImage uniform_image(size_t width, size_t height, uint8_t value)
{
  GrayscaleImage image{width, height};
  for (size_t y = 0; y < height; ++y) {
    for (size_t x = 0; x < width; ++x) {
      image.set_pixel(x, y, value);
    }
  }
  return image;
}

}  // namespace

TEST(TestDownsampleMask, TestDitheringKeepsTheDocumentedPositionsPerPixelValue)
{
  // With 10 quantization levels a pixel value v keeps n = v * 10 / 255 (integer division) out of
  // 10 dither positions: those at round(10 / n * i) for i in [0, n)
  const std::vector<std::pair<uint8_t, std::vector<size_t>>> expected = {
    {0, {}},                                // n = 0: nothing is kept
    {25, {}},                               // n = 0 (25 * 10 / 255)
    {26, {0}},                              // n = 1
    {128, {0, 2, 4, 6, 8}},                 // n = 5
    {153, {0, 2, 3, 5, 7, 8}},              // n = 6: round(10/6 * i) = 0, 2, 3, 5, 7, 8
    {255, {0, 1, 2, 3, 4, 5, 6, 7, 8, 9}},  // n = 10
  };

  for (const auto & [value, kept_positions] : expected) {
    SCOPED_TRACE(testing::Message() << "pixel value " << static_cast<int>(value));
    // The dither position of column x is x, so the output row shows which positions are kept
    const auto in = uniform_image(10, 1, value);
    GrayscaleImage out{10, 1};
    dither(in, out, 10, [](size_t x, size_t) { return x; });

    for (size_t x = 0; x < 10; ++x) {
      const bool expected_keep =
        std::find(kept_positions.begin(), kept_positions.end(), x) != kept_positions.end();
      EXPECT_EQ(out.get_pixel(x, 0), expected_keep ? 255 : 0) << "position " << x;
    }
  }
}

TEST(TestDownsampleMask, TestDitherTransformSelectsThePositionAndWrapsAroundTheLevels)
{
  // A transform that ignores the column and always yields position 13 (= 3 mod 10)
  const auto in = uniform_image(4, 2, 128);  // n = 5: positions 0, 2, 4, 6, 8 are kept
  GrayscaleImage out{4, 2};
  dither(in, out, 10, [](size_t, size_t) { return size_t{13}; });
  EXPECT_EQ(out.get_pixel(0, 0), 0);

  // Position 12 (= 2 mod 10) is kept
  dither(in, out, 10, [](size_t, size_t) { return size_t{12}; });
  for (size_t y = 0; y < 2; ++y) {
    for (size_t x = 0; x < 4; ++x) EXPECT_EQ(out.get_pixel(x, y), 255);
  }

  // The default transform is x + y, so a row below shifts the pattern by one position
  GrayscaleImage skewed{10, 2};
  dither(uniform_image(10, 2, 128), skewed, 10, g_default_dither_transform);
  for (size_t x = 0; x < 9; ++x) {
    EXPECT_EQ(skewed.get_pixel(x, 1), skewed.get_pixel(x + 1, 0)) << x;
  }
}

TEST(TestDownsampleMask, TestDitherRejectsImagesOfDifferentSizes)
{
  const auto in = uniform_image(4, 3, 255);

  for (const auto & [width, height] : {std::pair<size_t, size_t>{5, 3}, {4, 2}, {3, 4}}) {
    GrayscaleImage out{width, height};
    try {
      dither(in, out, 10, g_default_dither_transform);
      ADD_FAILURE() << "No exception for an output of " << width << "x" << height;
    } catch (const std::runtime_error & e) {
      // The message names the expected and the actual size
      const std::string expected_message = "Expected downsample mask of size (" +
                                           std::to_string(width) + ", " + std::to_string(height) +
                                           "), got (4, 3)";
      EXPECT_EQ(std::string(e.what()), expected_message);
    }
  }
}

TEST(TestDownsampleMask, TestImageWriteFailure)
{
  const TempDir dir{"write_failure"};
  const auto image = uniform_image(2, 2, 7);

  EXPECT_THROW(image.write(dir.path() / "no_such_dir" / "image.png"), std::runtime_error);

  // A path that is a directory cannot be written. (Unlike a read-only directory, this also fails
  // for root, which is how CI runs.)
  std::filesystem::create_directory(dir.path() / "image.png");
  EXPECT_THROW(image.write(dir.path() / "image.png"), std::runtime_error);
}

TEST(TestDownsampleMask, TestImageReadRejectsATruncatedFile)
{
  const TempDir dir{"truncated"};
  const auto path = dir.path() / "image.png";

  GrayscaleImage image{64, 64};
  for (size_t y = 0; y < 64; ++y) {
    for (size_t x = 0; x < 64; ++x) image.set_pixel(x, y, static_cast<uint8_t>(x * 3 + y * 5));
  }
  image.write(path);
  const auto full_size = std::filesystem::file_size(path);
  ASSERT_GT(full_size, 100u);

  // Cut the file in the middle of its pixel data: the header is intact, the data is not
  std::filesystem::resize_file(path, full_size / 2);
  EXPECT_THROW(GrayscaleImage::read(path), std::runtime_error);
}

TEST(TestDownsampleMask, TestFilterRejectsInvalidArguments)
{
  const auto logger = std::make_shared<RecordingLogger>();
  const auto image = (downsample_mask_path() / "q50.png").native();
  const AngleRange<int32_t, MilliDegrees> valid_range{-5, 5};

  auto make = [&](
                const std::string & file, AngleRange<int32_t, MilliDegrees> range,
                uint32_t resolution, size_t channels) {
    return DownsampleMaskFilter{
      file, range, resolution, channels, logger, false, g_default_dither_transform};
  };

  EXPECT_NO_THROW(make(image, valid_range, 1, 10));
  EXPECT_THROW(make(image, valid_range, 0, 10), std::invalid_argument);
  EXPECT_THROW(make(image, valid_range, 1, 0), std::invalid_argument);
  // The azimuth range must have a positive extent
  EXPECT_THROW(make(image, {5, 5}, 1, 10), std::invalid_argument);
  // A file that does not exist
  EXPECT_THROW(make("/no/such/mask.png", valid_range, 1, 10), std::runtime_error);
}

TEST(TestDownsampleMask, TestFilterAcceptsAWrapAroundRangeButOnlyMapsPointsBeforeTheWrap)
{
  // Characterization of the current behaviour. The constructor takes an azimuth range that wraps
  // around 0 deg (355 deg to 5 deg, an extent of 10 deg), but `excluded()` measures the distance
  // from the start of the range without wrapping. Points after the wrap, e.g. 2 deg, therefore get
  // a negative column and are always excluded, although they are inside of the range.
  // No supported sensor has a wrap-around range at the moment.
  const auto logger = std::make_shared<RecordingLogger>();
  const auto keep_everything = (downsample_mask_path() / "q100.png").native();  // 10 x 10 pixels
  const DownsampleMaskFilter filter{
    keep_everything, {355000, 5000}, 1000, 10, logger, false, g_default_dither_transform};

  auto excluded_at = [&](double azimuth_deg) {
    nebula::drivers::NebulaPoint p{};
    p.azimuth = nebula::drivers::deg2rad(azimuth_deg);
    p.channel = 0;
    return filter.excluded(p);
  };

  EXPECT_FALSE(excluded_at(355.0));
  EXPECT_FALSE(excluded_at(357.0));
  EXPECT_FALSE(excluded_at(359.0));
  EXPECT_TRUE(excluded_at(2.0));  // inside the range, but excluded
  EXPECT_TRUE(excluded_at(180.0));
}

TEST(TestDownsampleMask, TestFilterRejectsAMaskOfTheWrongSize)
{
  const auto logger = std::make_shared<RecordingLogger>();
  const auto image = (downsample_mask_path() / "q50.png").native();  // 10 x 10 pixels

  auto make = [&](AngleRange<int32_t, MilliDegrees> range, uint32_t resolution, size_t channels) {
    return DownsampleMaskFilter{
      image, range, resolution, channels, logger, false, g_default_dither_transform};
  };

  // The mask needs one column per azimuth step and one row per channel
  EXPECT_THROW(make({-5, 5}, 1, 11), std::runtime_error);    // 11 channels
  EXPECT_THROW(make({-5, 5}, 2, 10), std::runtime_error);    // 5 columns
  EXPECT_THROW(make({-10, 10}, 1, 10), std::runtime_error);  // 20 columns
  EXPECT_NO_THROW(make({-5, 5}, 1, 10));
}

TEST(TestDownsampleMask, TestFilterExportsTheDitheredMaskNextToTheInput)
{
  const TempDir dir{"export"};
  const auto input = dir.path() / "mask.png";
  // Left half black, right half white, so some columns are always excluded and some kept
  GrayscaleImage image{10, 4};
  for (size_t y = 0; y < 4; ++y) {
    for (size_t x = 0; x < 10; ++x) image.set_pixel(x, y, x < 5 ? 0 : 255);
  }
  image.write(input);

  const auto logger = std::make_shared<RecordingLogger>();
  const DownsampleMaskFilter filter{
    input.native(), {0, 10}, 1, 4, logger, true, g_default_dither_transform};

  const auto exported = dir.path() / "mask_dithered.png";
  ASSERT_TRUE(std::filesystem::is_regular_file(exported));
  EXPECT_TRUE(logger->warns.empty());
  ASSERT_EQ(logger->infos.size(), 1u);
  EXPECT_EQ(logger->infos[0], "Wrote dithered mask to " + exported.native());

  // The exported image has the same size and only black or white pixels, matching the filter
  const auto dithered = GrayscaleImage::read(exported);
  ASSERT_EQ(dithered.get_width(), 10u);
  ASSERT_EQ(dithered.get_height(), 4u);
  for (size_t y = 0; y < 4; ++y) {
    for (size_t x = 0; x < 10; ++x) {
      const uint8_t pixel = dithered.get_pixel(x, y);
      EXPECT_TRUE(pixel == 0 || pixel == 255);
      EXPECT_EQ(pixel == 0, x < 5) << x << "," << y;  // black input drops everything, white keeps
    }
  }

  // Without the flag, no file is written
  std::filesystem::remove(exported);
  const DownsampleMaskFilter no_export{
    input.native(), {0, 10}, 1, 4, logger, false, g_default_dither_transform};
  EXPECT_FALSE(std::filesystem::exists(exported));
}

TEST(TestDownsampleMask, TestFilterWarnsInsteadOfThrowingWhenTheExportFails)
{
  const TempDir dir{"export_failure"};
  const auto input = dir.path() / "mask.png";
  uniform_image(10, 4, 255).write(input);

  // The export path is a directory, so writing the dithered mask fails, but the input can be read.
  // (Unlike a read-only directory, this also fails for root, which is how CI runs.)
  std::filesystem::create_directory(dir.path() / "mask_dithered.png");

  const auto logger = std::make_shared<RecordingLogger>();
  EXPECT_NO_THROW((
    DownsampleMaskFilter{input.native(), {0, 10}, 1, 4, logger, true, g_default_dither_transform}));

  EXPECT_TRUE(logger->infos.empty());
  ASSERT_EQ(logger->warns.size(), 1u);
  EXPECT_NE(logger->warns[0].find("Could not write"), std::string::npos) << logger->warns[0];
}

TEST(TestDownsampleMask, TestExcludedUsesTheNearestColumnAndRejectsOutOfRangePoints)
{
  const TempDir dir{"excluded"};
  const auto input = dir.path() / "mask.png";
  // Column x is white (kept) if x is even; every channel has the same pattern
  GrayscaleImage image{10, 3};
  for (size_t y = 0; y < 3; ++y) {
    for (size_t x = 0; x < 10; ++x) image.set_pixel(x, y, x % 2 == 0 ? 255 : 0);
  }
  image.write(input);

  const auto logger = std::make_shared<RecordingLogger>();
  // A transform that puts every pixel at position 0, so a white pixel (n = 10) is always kept and
  // a black pixel (n = 0) never is
  const DownsampleMaskFilter filter{
    input.native(), {0, 10000}, 1000, 3, logger, false, [](size_t, size_t) { return size_t{0}; }};

  auto excluded_at = [&](double azimuth_deg, uint16_t channel) {
    nebula::drivers::NebulaPoint p{};
    p.azimuth = nebula::drivers::deg2rad(azimuth_deg);
    p.channel = channel;
    return filter.excluded(p);
  };

  // Column x covers azimuth x degrees (rounded to the nearest column)
  EXPECT_FALSE(excluded_at(0.0, 0));
  EXPECT_TRUE(excluded_at(1.0, 0));
  EXPECT_FALSE(excluded_at(2.0, 2));
  EXPECT_FALSE(excluded_at(1.6, 1));  // rounds to column 2
  EXPECT_TRUE(excluded_at(1.4, 1));   // rounds to column 1
  // Outside of the azimuth range, before the first and from the end column on
  EXPECT_TRUE(excluded_at(-1.0, 0));
  EXPECT_TRUE(excluded_at(10.0, 0));
  EXPECT_TRUE(excluded_at(20.0, 0));
  // A channel that is not in the mask
  EXPECT_TRUE(excluded_at(0.0, 3));
  EXPECT_TRUE(excluded_at(0.0, 200));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);

  int result = RUN_ALL_TESTS();
  return result;
}
