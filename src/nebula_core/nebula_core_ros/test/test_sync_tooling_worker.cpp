// Copyright 2026 TIER IV, Inc.

#include <nebula_core_ros/sync_tooling/sync_tooling_worker.hpp>
#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/u_int8_multi_array.hpp>

#include <gtest/gtest.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace nebula::ros
{
namespace
{
using std_msgs::msg::UInt8MultiArray;
using namespace std::chrono_literals;  // NOLINT(build/namespaces)

std::string local_hostname()
{
  std::array<char, 256> buffer{};
  gethostname(buffer.data(), buffer.size() - 1);
  return std::string(buffer.data());
}

class SyncToolingWorkerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    node_ = std::make_shared<agnocast_wrapper::Node>("sync_tooling_worker_test");
    listener_ = std::make_shared<rclcpp::Node>("sync_tooling_listener");
    subscription_ = listener_->create_subscription<UInt8MultiArray>(
      "/sync_tooling_test", 10, [this](const UInt8MultiArray::SharedPtr msg) {
        GraphUpdate update;
        ASSERT_TRUE(update.ParseFromArray(msg->data.data(), static_cast<int>(msg->data.size())));
        received_.push_back(update);
      });
    worker_ =
      std::make_unique<SyncToolingWorker>(node_.get(), "/sync_tooling_test", "lidar_front", 24);
    // Wait for the connection
    for (int i = 0; i < 100 && worker_publisher_count() == 0; ++i) {
      rclcpp::spin_some(listener_);
      std::this_thread::sleep_for(10ms);
    }
  }

  size_t worker_publisher_count() { return listener_->count_publishers("/sync_tooling_test"); }

  /// Wait until `n` updates have been received
  bool wait_for(size_t n)
  {
    for (int i = 0; i < 200 && received_.size() < n; ++i) {
      rclcpp::spin_some(listener_);
      std::this_thread::sleep_for(10ms);
    }
    return received_.size() >= n;
  }

  std::shared_ptr<agnocast_wrapper::Node> node_;
  std::shared_ptr<rclcpp::Node> listener_;
  rclcpp::Subscription<UInt8MultiArray>::SharedPtr subscription_;
  std::unique_ptr<SyncToolingWorker> worker_;
  std::vector<GraphUpdate> received_;
};

TEST(TestClockIds, PtpAndSensorIds)
{
  const auto ptp = make_ptp_clock_id("00:11:22:33:44:55:66:77");
  ASSERT_TRUE(ptp.has_ptp_clock_id());
  EXPECT_EQ(ptp.ptp_clock_id().id(), "00:11:22:33:44:55:66:77");
  EXPECT_FALSE(ptp.has_sensor_id());

  const auto sensor = make_sensor_clock_id("lidar_front");
  ASSERT_TRUE(sensor.has_sensor_id());
  EXPECT_EQ(sensor.sensor_id().frame_id(), "lidar_front");
  EXPECT_FALSE(sensor.has_ptp_clock_id());
}

TEST_F(SyncToolingWorkerTest, ClockAlias)
{
  worker_->submit_clock_alias("aa:bb");
  ASSERT_TRUE(wait_for(1));
  ASSERT_TRUE(received_[0].has_clock_alias_update());
  const auto & update = received_[0].clock_alias_update();
  ASSERT_EQ(update.aliases_size(), 2);
  EXPECT_EQ(update.aliases(0).sensor_id().frame_id(), "lidar_front");
  EXPECT_EQ(update.aliases(1).ptp_clock_id().id(), "aa:bb");
}

TEST_F(SyncToolingWorkerTest, ClockDiffMeasurement)
{
  worker_->submit_clock_diff_measurement(-123456789012);
  ASSERT_TRUE(wait_for(1));
  ASSERT_TRUE(received_[0].has_clock_diff_measurement());
  const auto & m = received_[0].clock_diff_measurement();
  EXPECT_EQ(m.diff_ns(), -123456789012);
  EXPECT_EQ(m.src().system_clock_id().hostname(), local_hostname());
  EXPECT_EQ(m.dst().sensor_id().frame_id(), "lidar_front");
}

TEST_F(SyncToolingWorkerTest, MasterUpdateWithAndWithoutMaster)
{
  worker_->submit_master_update("master:id");
  worker_->submit_master_update(std::nullopt);
  ASSERT_TRUE(wait_for(2));

  ASSERT_TRUE(received_[0].has_clock_master_update());
  EXPECT_EQ(received_[0].clock_master_update().clock_id().sensor_id().frame_id(), "lidar_front");
  ASSERT_TRUE(received_[0].clock_master_update().has_master());
  EXPECT_EQ(received_[0].clock_master_update().master().ptp_clock_id().id(), "master:id");

  ASSERT_TRUE(received_[1].has_clock_master_update());
  EXPECT_FALSE(received_[1].clock_master_update().has_master());
}

TEST_F(SyncToolingWorkerTest, ParentPort)
{
  worker_->submit_parent_port("parent:id", 7);
  ASSERT_TRUE(wait_for(1));
  ASSERT_TRUE(received_[0].has_ptp_parent_update());
  const auto & u = received_[0].ptp_parent_update();
  EXPECT_EQ(u.clock_id().sensor_id().frame_id(), "lidar_front");
  EXPECT_EQ(u.parent().clock_id().ptp_clock_id().id(), "parent:id");
  EXPECT_EQ(u.parent().port_number(), 7U);
  EXPECT_EQ(u.parent().ptp_domain(), 24U);
}

TEST_F(SyncToolingWorkerTest, PortStateUpdate)
{
  worker_->submit_port_state_update(make_ptp_clock_id("port:clock"), 3, PortState::PS_SLAVE);
  ASSERT_TRUE(wait_for(1));
  ASSERT_TRUE(received_[0].has_port_state_update());
  const auto & u = received_[0].port_state_update();
  EXPECT_EQ(u.port_id().clock_id().ptp_clock_id().id(), "port:clock");
  EXPECT_EQ(u.port_id().port_number(), 3U);
  EXPECT_EQ(u.port_id().ptp_domain(), 24U);
  EXPECT_EQ(u.port_state(), PortState::PS_SLAVE);
}

TEST_F(SyncToolingWorkerTest, SelfReportedClockState)
{
  worker_->submit_self_reported_clock_state(SelfReportedClockStateUpdate::LOCKED);
  ASSERT_TRUE(wait_for(1));
  ASSERT_TRUE(received_[0].has_self_reported_clock_state_update());
  const auto & u = received_[0].self_reported_clock_state_update();
  EXPECT_EQ(u.clock_id().sensor_id().frame_id(), "lidar_front");
  EXPECT_EQ(u.state(), SelfReportedClockStateUpdate::LOCKED);
}

}  // namespace
}  // namespace nebula::ros
