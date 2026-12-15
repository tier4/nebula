// Copyright 2026 TIER IV, Inc.

#include <nebula_core_common/point_cloud.hpp>
#include <nebula_core_ros/cie_thread_factory.hpp>
#include <nebula_core_ros/compatibility/serialized_bag_message.hpp>
#include <nebula_core_ros/parameter_descriptors.hpp>
#include <nebula_core_ros/point_cloud_conversions.hpp>
#include <nebula_core_ros/rclcpp_logger.hpp>
#include <nebula_core_ros/watchdog_timer.hpp>
#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace nebula::ros
{
namespace
{
using namespace std::chrono_literals;  // NOLINT(build/namespaces)

// ---- parameter descriptors -----------------------------------------------------------------

TEST(TestParameterDescriptors, ReadWriteAndReadOnly)
{
  const auto read_write = param_read_write();
  EXPECT_FALSE(read_write.read_only);
  const auto read_only = param_read_only();
  EXPECT_TRUE(read_only.read_only);
}

TEST(TestParameterDescriptors, Ranges)
{
  const auto floats = float_range(-1.5, 2.5, 0.25);
  ASSERT_EQ(floats.size(), 1U);
  EXPECT_DOUBLE_EQ(floats[0].from_value, -1.5);
  EXPECT_DOUBLE_EQ(floats[0].to_value, 2.5);
  EXPECT_DOUBLE_EQ(floats[0].step, 0.25);

  const auto ints = int_range(-3, 7, 2);
  ASSERT_EQ(ints.size(), 1U);
  EXPECT_EQ(ints[0].from_value, -3);
  EXPECT_EQ(ints[0].to_value, 7);
  EXPECT_EQ(ints[0].step, 2U);
}

TEST(TestParameterDescriptors, GetParamFindsByName)
{
  const std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("a", 1), rclcpp::Parameter("b", "text"), rclcpp::Parameter("c", 2.5)};

  int a = -1;
  EXPECT_TRUE(get_param(params, "a", a));
  EXPECT_EQ(a, 1);

  std::string b;
  EXPECT_TRUE(get_param(params, "b", b));
  EXPECT_EQ(b, "text");

  // A missing parameter leaves the value untouched
  double missing = 7.0;
  EXPECT_FALSE(get_param(params, "d", missing));
  EXPECT_EQ(missing, 7.0);
  EXPECT_FALSE(get_param(std::vector<rclcpp::Parameter>{}, "a", a));
  EXPECT_EQ(a, 1);

  // A parameter of another type throws
  double wrong_type = 0.0;
  EXPECT_THROW(
    get_param(params, "b", wrong_type), rclcpp::exceptions::InvalidParameterTypeException);
}

// ---- thread factory --------------------------------------------------------------------------

TEST(TestCieThreadFactory, WithoutAgnocastSpawnsPlainThreads)
{
  auto factory = make_cie_thread_factory("thread_name");
  ASSERT_TRUE(static_cast<bool>(factory));
  std::atomic_bool ran{false};
  const auto parent_id = std::this_thread::get_id();
  std::thread::id child_id{};
  auto thread = factory([&]() {
    child_id = std::this_thread::get_id();
    ran = true;
  });
  thread.join();
  EXPECT_TRUE(ran);
  EXPECT_NE(child_id, parent_id);
}

// ---- bag messages ----------------------------------------------------------------------------

TEST(TestSerializedBagMessage, TimestampIsTheReceiveTimestamp)
{
  rosbag2_storage::SerializedBagMessage message;
#ifdef ROS_DISTRO_HUMBLE
  // Humble has a single timestamp
  message.time_stamp = 123456789;
#else
  message.recv_timestamp = 123456789;
  message.send_timestamp = 5;
#endif
  EXPECT_EQ(get_timestamp_ns(message), 123456789ULL);
}

// ---- logger ----------------------------------------------------------------------------------

TEST(TestRclcppLogger, LogsAllLevelsWithTheLoggerName)
{
  ASSERT_EQ(
    rcutils_logging_set_logger_level("test_logger", RCUTILS_LOG_SEVERITY_DEBUG), RCUTILS_RET_OK);
  drivers::loggers::RclcppLogger logger("test_logger");

  testing::internal::CaptureStderr();
  logger.debug("debug message");
  logger.info("info message");
  logger.warn("warn message");
  logger.error("error message");
  const std::string log = testing::internal::GetCapturedStderr();

  EXPECT_NE(log.find("[DEBUG]"), std::string::npos) << log;
  EXPECT_NE(log.find("[INFO]"), std::string::npos) << log;
  EXPECT_NE(log.find("[WARN]"), std::string::npos) << log;
  EXPECT_NE(log.find("[ERROR]"), std::string::npos) << log;
  EXPECT_NE(log.find("[test_logger]: debug message"), std::string::npos) << log;
  EXPECT_NE(log.find("[test_logger]: info message"), std::string::npos) << log;
  EXPECT_NE(log.find("[test_logger]: warn message"), std::string::npos) << log;
  EXPECT_NE(log.find("[test_logger]: error message"), std::string::npos) << log;
}

TEST(TestRclcppLogger, ChildLoggersAppendTheirName)
{
  ASSERT_EQ(
    rcutils_logging_set_logger_level("parent.child", RCUTILS_LOG_SEVERITY_INFO), RCUTILS_RET_OK);
  drivers::loggers::RclcppLogger parent(rclcpp::get_logger("parent"));
  auto child = parent.child("child");
  ASSERT_NE(child, nullptr);

  testing::internal::CaptureStderr();
  child->info("from the child");
  const std::string log = testing::internal::GetCapturedStderr();
  EXPECT_NE(log.find("[parent.child]: from the child"), std::string::npos) << log;
}

// ---- point cloud conversion ------------------------------------------------------------------

struct TestPoint
{
  float x;
  uint8_t intensity;
  uint16_t channel;
  uint32_t time;
  double precise;

  static std::vector<drivers::PointField> fields()
  {
    using DataType = drivers::PointField::DataType;
    return {
      {"x", offsetof(TestPoint, x), DataType::Float32, 1},
      {"intensity", offsetof(TestPoint, intensity), DataType::UInt8, 1},
      {"channel", offsetof(TestPoint, channel), DataType::UInt16, 1},
      {"time", offsetof(TestPoint, time), DataType::UInt32, 1},
      {"precise", offsetof(TestPoint, precise), DataType::Float64, 1},
    };
  }
};

TEST(TestPointCloudConversion, DataTypesMapToRosConstants)
{
  using DataType = drivers::PointField::DataType;
  using sensor_msgs::msg::PointField;
  struct Case
  {
    DataType type;
    uint8_t ros;
    uint32_t size;
  };
  const Case cases[] = {
    {DataType::Int8, PointField::INT8, 1},       {DataType::UInt8, PointField::UINT8, 1},
    {DataType::Int16, PointField::INT16, 2},     {DataType::UInt16, PointField::UINT16, 2},
    {DataType::Int32, PointField::INT32, 4},     {DataType::UInt32, PointField::UINT32, 4},
    {DataType::Float32, PointField::FLOAT32, 4}, {DataType::Float64, PointField::FLOAT64, 8},
  };
  for (const auto & c : cases) {
    EXPECT_EQ(detail::to_ros_datatype(c.type), c.ros);
    EXPECT_EQ(detail::datatype_size(c.type), c.size);
  }

  const auto invalid = static_cast<DataType>(99);
  EXPECT_THROW(detail::to_ros_datatype(invalid), std::runtime_error);
  EXPECT_THROW(detail::datatype_size(invalid), std::runtime_error);
}

TEST(TestPointCloudConversion, ConvertsLayoutAndData)
{
  drivers::PointCloud<TestPoint> cloud;
  cloud.resize(3);
  for (size_t i = 0; i < 3; ++i) {
    cloud[i] = TestPoint{
      1.5f * static_cast<float>(i), static_cast<uint8_t>(10 + i), static_cast<uint16_t>(100 + i),
      static_cast<uint32_t>(1000 + i), 0.25 * static_cast<double>(i)};
  }

  const auto msg = to_ros_msg(cloud);
  EXPECT_EQ(msg.height, 1U);
  EXPECT_EQ(msg.width, 3U);
  EXPECT_EQ(msg.point_step, sizeof(TestPoint));
  EXPECT_EQ(msg.row_step, 3 * sizeof(TestPoint));
  EXPECT_FALSE(msg.is_bigendian);
  EXPECT_TRUE(msg.is_dense);
  ASSERT_EQ(msg.fields.size(), 5U);
  EXPECT_EQ(msg.fields[0].name, "x");
  EXPECT_EQ(msg.fields[0].datatype, sensor_msgs::msg::PointField::FLOAT32);
  EXPECT_EQ(msg.fields[0].offset, offsetof(TestPoint, x));
  EXPECT_EQ(msg.fields[0].count, 1U);
  EXPECT_EQ(msg.fields[1].name, "intensity");
  EXPECT_EQ(msg.fields[1].datatype, sensor_msgs::msg::PointField::UINT8);
  EXPECT_EQ(msg.fields[1].offset, offsetof(TestPoint, intensity));
  EXPECT_EQ(msg.fields[2].datatype, sensor_msgs::msg::PointField::UINT16);
  EXPECT_EQ(msg.fields[3].datatype, sensor_msgs::msg::PointField::UINT32);
  EXPECT_EQ(msg.fields[4].datatype, sensor_msgs::msg::PointField::FLOAT64);
  EXPECT_EQ(msg.fields[4].offset, offsetof(TestPoint, precise));

  ASSERT_EQ(msg.data.size(), 3 * sizeof(TestPoint));
  for (size_t i = 0; i < 3; ++i) {
    TestPoint p;
    std::memcpy(&p, msg.data.data() + i * sizeof(TestPoint), sizeof(TestPoint));
    EXPECT_EQ(p.x, cloud[i].x);
    EXPECT_EQ(p.intensity, 10 + i);
    EXPECT_EQ(p.channel, 100 + i);
    EXPECT_EQ(p.time, 1000 + i);
    EXPECT_EQ(p.precise, cloud[i].precise);
  }
}

TEST(TestPointCloudConversion, EmptyCloudHasNoData)
{
  drivers::PointCloud<TestPoint> cloud;
  const auto msg = to_ros_msg(cloud);
  EXPECT_EQ(msg.width, 0U);
  EXPECT_EQ(msg.row_step, 0U);
  EXPECT_TRUE(msg.data.empty());
  EXPECT_EQ(msg.fields.size(), 5U);
}

TEST(TestPointCloudConversion, SharedPointersAreAccepted)
{
  auto cloud = std::make_shared<drivers::PointCloud<TestPoint>>();
  cloud->resize(2);
  (*cloud)[1].intensity = 42;

  const auto from_mutable = to_ros_msg(cloud);
  EXPECT_EQ(from_mutable.width, 2U);
  EXPECT_EQ(from_mutable.data[sizeof(TestPoint) + offsetof(TestPoint, intensity)], 42);

  const std::shared_ptr<const drivers::PointCloud<TestPoint>> const_cloud = cloud;
  const auto from_const = to_ros_msg(const_cloud);
  EXPECT_EQ(from_const.width, 2U);
  EXPECT_EQ(from_const.data, from_mutable.data);
}

TEST(TestPointCloudConversion, NullPointersGiveAnEmptyMessage)
{
  const std::shared_ptr<drivers::PointCloud<TestPoint>> null_cloud;
  const auto a = to_ros_msg(null_cloud);
  EXPECT_EQ(a.width, 0U);
  EXPECT_TRUE(a.fields.empty());
  EXPECT_TRUE(a.data.empty());

  const std::shared_ptr<const drivers::PointCloud<TestPoint>> null_const_cloud;
  const auto b = to_ros_msg(null_const_cloud);
  EXPECT_EQ(b.width, 0U);
  EXPECT_TRUE(b.fields.empty());
}

// ---- watchdog --------------------------------------------------------------------------------

class WatchdogTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(WatchdogTest, ReportsLivenessAndLateness)
{
  auto node = std::make_shared<rclcpp::Node>("watchdog_test_node");
  std::mutex mutex;
  std::vector<bool> results;
  WatchdogTimer watchdog(*node, 50ms, [&](bool alive) {
    std::lock_guard lock(mutex);
    results.push_back(alive);
  });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  // Updated more often than the interval: always alive
  const auto start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - start < 300ms) {
    watchdog.update();
    executor.spin_some();
    std::this_thread::sleep_for(5ms);
  }
  {
    std::lock_guard lock(mutex);
    ASSERT_GE(results.size(), 3U);
    for (bool alive : results) EXPECT_TRUE(alive);
    results.clear();
  }

  // No updates anymore: late
  const auto stop_updating = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - stop_updating < 400ms) {
    executor.spin_some();
    std::this_thread::sleep_for(5ms);
  }
  std::lock_guard lock(mutex);
  ASSERT_GE(results.size(), 3U);
  EXPECT_FALSE(results.back());
  // The first expiries are still within the interval of the last update, and the later ones are not
  EXPECT_TRUE(std::any_of(results.begin(), results.end(), [](bool alive) { return !alive; }));
}

}  // namespace
}  // namespace nebula::ros
