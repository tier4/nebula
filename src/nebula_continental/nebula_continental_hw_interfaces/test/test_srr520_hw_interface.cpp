// Copyright 2026 TIER IV, Inc.

#include "nebula_continental_hw_interfaces/continental_srr520_hw_interface.hpp"

#include <gtest/gtest.h>
#include <linux/can.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using std::chrono_literals::operator""ms;

class DummyLogger : public nebula::drivers::loggers::Logger
{
public:
  void debug(const std::string &) override {}
  void info(const std::string &) override {}
  void warn(const std::string &) override {}
  void error(const std::string & message) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    errors_.push_back(message);
  }
  std::vector<std::string> errors()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return errors_;
  }
  std::shared_ptr<nebula::drivers::loggers::Logger> child(const std::string &) override
  {
    return std::make_shared<DummyLogger>();
  }

private:
  std::mutex mutex_;
  std::vector<std::string> errors_;
};

class MockCanServer
{
public:
  MockCanServer()
  {
    if (socketpair(AF_UNIX, SOCK_DGRAM, 0, fds_) == -1) {
      throw std::runtime_error("Failed to create socketpair");
    }

    running_ = true;
    thread_ = std::thread([this]() {
      while (running_) {
        fd_set readfds;
        FD_ZERO(&readfds);
        FD_SET(fds_[1], &readfds);

        // AF_UNIX datagrams are received whole
        timeval tv{0, 50000};  // 50ms timeout
        int ret = select(fds_[1] + 1, &readfds, nullptr, nullptr, &tv);

        if (ret > 0 && FD_ISSET(fds_[1], &readfds)) {
          canfd_frame frame{};
          ssize_t bytes = recv(fds_[1], &frame, sizeof(frame), 0);
          if (bytes > 0) {
            std::lock_guard<std::mutex> lock(mutex_);
            received_frames_.push_back(frame);
          }
        }
      }
    });
  }

  ~MockCanServer()
  {
    running_ = false;
    if (thread_.joinable()) thread_.join();
    if (fds_[0] != -1) close(fds_[0]);
    if (fds_[1] != -1) close(fds_[1]);
  }

  std::vector<canfd_frame> get_received_frames()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return received_frames_;
  }

  void clear_frames()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    received_frames_.clear();
  }

  std::string get_interface_name() const { return "mock_fd:" + std::to_string(fds_[0]); }
  int get_sender_fd() const { return fds_[1]; }

private:
  int fds_[2]{-1, -1};
  std::atomic_bool running_{false};
  std::thread thread_;
  std::mutex mutex_;
  std::vector<canfd_frame> received_frames_;
};

class TestSrr520HwInterface : public ::testing::Test
{
protected:
  void SetUp() override
  {
    logger_ = std::make_shared<DummyLogger>();
    hw_interface_ =
      std::make_shared<nebula::drivers::continental_srr520::ContinentalSRR520HwInterface>(logger_);

    mock_sensor_ = std::make_unique<MockCanServer>();

    config_ =
      std::make_shared<nebula::drivers::continental_srr520::ContinentalSRR520SensorConfiguration>();

    config_->interface = mock_sensor_->get_interface_name();
    config_->receiver_timeout_sec = 0.5;
    config_->use_bus_time = false;
    config_->sync_use_bus_time = false;

    hw_interface_->set_sensor_configuration(config_);
  }

  void TearDown() override
  {
    if (hw_interface_) {
      hw_interface_->sensor_interface_stop();
    }
    mock_sensor_.reset();
  }

  std::shared_ptr<DummyLogger> logger_;
  std::shared_ptr<nebula::drivers::continental_srr520::ContinentalSRR520SensorConfiguration>
    config_;
  std::shared_ptr<nebula::drivers::continental_srr520::ContinentalSRR520HwInterface> hw_interface_;
  std::unique_ptr<MockCanServer> mock_sensor_;
};

// --- Test Cases ---

TEST_F(TestSrr520HwInterface, TestLifecycle)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->sensor_interface_stop(), nebula::Status::OK);
}

TEST_F(TestSrr520HwInterface, TestPacketCallback)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  std::atomic_bool callback_triggered{false};
  hw_interface_->register_packet_callback(
    [&](std::unique_ptr<nebula_msgs::msg::NebulaPacket> packet) {
      callback_triggered = true;
      EXPECT_GT(packet->data.size(), 0u);
    });

  // Inject a fake CAN packet from the mock sensor
  canfd_frame fake_frame{};
  fake_frame.can_id = 0x123;
  fake_frame.len = 8;
  for (int i = 0; i < 8; ++i) fake_frame.data[i] = i;

  send(mock_sensor_->get_sender_fd(), &fake_frame, sizeof(fake_frame), 0);

  for (int i = 0; i < 20; ++i) {
    if (callback_triggered) break;
    std::this_thread::sleep_for(50ms);
  }

  EXPECT_TRUE(callback_triggered);
}

TEST_F(TestSrr520HwInterface, TestConfigureSensor)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  EXPECT_EQ(
    hw_interface_->configure_sensor(0, 40.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, false, false),
    nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(
    hw_interface_->configure_sensor(1, 2.0f, 0.5f, 1.0f, 0.1f, 0.1f, 2.5f, 0.5f, true, false),
    nebula::Status::OK);

  std::this_thread::sleep_for(100ms);
  auto frames = mock_sensor_->get_received_frames();
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].can_id, nebula::drivers::continental_srr520::sensor_config_can_message_id);
  EXPECT_EQ(frames[0].len, 16u);

  // Verify basic payload content - sensor ID is in data[0]
  EXPECT_EQ(frames[0].data[0], 1);
  // Verify plug/reset value in data[15]
  EXPECT_EQ(frames[0].data[15], 0x00);  // plug_bottom=true -> 0x00, reset=false -> 0x00
}

TEST_F(TestSrr520HwInterface, TestSetVehicleDynamics)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  EXPECT_EQ(
    hw_interface_->set_vehicle_dynamics(20.0f, 0.f, 0.f, 0.f, true),
    nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(
    hw_interface_->set_vehicle_dynamics(2.5f, 1.0f, 0.1f, 15.0f, false), nebula::Status::OK);

  std::this_thread::sleep_for(100ms);
  auto frames = mock_sensor_->get_received_frames();
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].can_id, nebula::drivers::continental_srr520::veh_dyn_can_message_id);
  EXPECT_EQ(frames[0].len, 8u);
  EXPECT_EQ(frames[0].data[5], 0x01);
}

TEST_F(TestSrr520HwInterface, TestSensorSync)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  // Force sensor_sync to send follow up messages
  for (int i = 0; i < 3; ++i) {
    hw_interface_->sensor_sync();
    // In SRR520 'sync_use_bus_time == false', it sends TWO frames per sync: sync and follow-up
    std::this_thread::sleep_for(50ms);
  }

  auto frames = mock_sensor_->get_received_frames();
  // 3 calls * 2 frames = 6 frames
  EXPECT_EQ(frames.size(), 6u);
  for (const auto & frame : frames) {
    EXPECT_EQ(frame.can_id, nebula::drivers::continental_srr520::sync_follow_up_can_message_id);
    EXPECT_EQ(frame.len, 8u);
  }
}

TEST_F(TestSrr520HwInterface, TestSensorSyncFollowUp)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  // First need to do an initial sync so that sync_follow_up_sent_ is reset
  hw_interface_->sensor_sync();
  mock_sensor_->clear_frames();

  // Test providing a follow up manual stamp
  builtin_interfaces::msg::Time follow_up_stamp;
  follow_up_stamp.sec = 1000;
  follow_up_stamp.nanosec = 0;

  config_->sync_use_bus_time = true;
  hw_interface_->sensor_sync_follow_up(follow_up_stamp);

  std::this_thread::sleep_for(50ms);
  auto frames = mock_sensor_->get_received_frames();
}

namespace
{
namespace srr = nebula::drivers::continental_srr520;

bool has_error(const std::vector<std::string> & errors, const std::string & part)
{
  return std::any_of(errors.begin(), errors.end(), [&](const std::string & e) {
    return e.find(part) != std::string::npos;
  });
}

/// Independent CRC-8H2F (poly 0x2F, init 0xFF, xor out 0xFF, no reflection)
uint8_t crc8h2f(const std::vector<uint8_t> & bytes)
{
  uint8_t crc = 0xFF;
  for (uint8_t b : bytes) {
    crc ^= b;
    for (int i = 0; i < 8; ++i)
      crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x2F) : (crc << 1);
  }
  return crc ^ 0xFF;
}

uint16_t be16(const canfd_frame & frame, int index)
{
  return static_cast<uint16_t>((frame.data[index] << 8) | frame.data[index + 1]);
}
}  // namespace

class TestSrr520HwInterfaceFrames : public TestSrr520HwInterface
{
protected:
  std::vector<canfd_frame> wait_for(size_t count)
  {
    for (int i = 0; i < 40; ++i) {
      auto frames = mock_sensor_->get_received_frames();
      if (frames.size() >= count) return frames;
      std::this_thread::sleep_for(25ms);
    }
    return mock_sensor_->get_received_frames();
  }

  void SetUp() override
  {
    TestSrr520HwInterface::SetUp();
    config_->receiver_timeout_sec = 0.05;
    ASSERT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);
  }
};

TEST_F(TestSrr520HwInterface, StartFailsForAnUnknownInterface)
{
  config_->interface = "does_not_exist0";
  hw_interface_->set_sensor_configuration(config_);
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::CAN_CONNECTION_ERROR);
  EXPECT_TRUE(has_error(logger_->errors(), "Error connecting to CAN interface"));
  // Stopping an interface that did not start is harmless
  EXPECT_EQ(hw_interface_->sensor_interface_stop(), nebula::Status::OK);
}

TEST_F(TestSrr520HwInterface, InvalidFilterEntriesAreSkippedAndDoNotPreventStart)
{
  config_->filters = "this is not a filter";
  hw_interface_->set_sensor_configuration(config_);
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);
  EXPECT_TRUE(logger_->errors().empty());
}

TEST_F(TestSrr520HwInterface, ReceivedFramesBecomePacketsWithBigEndianIdPrefix)
{
  config_->receiver_timeout_sec = 0.05;
  hw_interface_->set_sensor_configuration(config_);

  std::mutex mutex;
  std::vector<std::unique_ptr<nebula_msgs::msg::NebulaPacket>> packets;
  hw_interface_->register_packet_callback([&](std::unique_ptr<nebula_msgs::msg::NebulaPacket> p) {
    std::lock_guard<std::mutex> lock(mutex);
    packets.push_back(std::move(p));
  });
  ASSERT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  canfd_frame extended{};
  extended.can_id = 0x01ABCDEFu | CAN_EFF_FLAG;
  extended.len = 3;
  extended.data[0] = 0xAA;
  extended.data[1] = 0xBB;
  extended.data[2] = 0xCC;
  canfd_frame full{};
  full.can_id = 0x384;  // 900
  full.len = 64;
  for (int i = 0; i < 64; ++i) full.data[i] = static_cast<uint8_t>(i);

  canfd_frame error_frame{};
  error_frame.can_id = CAN_ERR_FLAG | 0x1;
  error_frame.len = 8;

  const auto before = std::chrono::system_clock::now();
  send(mock_sensor_->get_sender_fd(), &error_frame, sizeof(error_frame), 0);
  send(mock_sensor_->get_sender_fd(), &extended, sizeof(extended), 0);
  send(mock_sensor_->get_sender_fd(), &full, sizeof(full), 0);

  for (int i = 0; i < 40; ++i) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (packets.size() >= 2) break;
    }
    std::this_thread::sleep_for(25ms);
  }
  const auto after = std::chrono::system_clock::now();
  hw_interface_->sensor_interface_stop();

  std::lock_guard<std::mutex> lock(mutex);
  // The error frame is reported and skipped
  EXPECT_TRUE(has_error(logger_->errors(), "CAN FD message is an error frame"));
  ASSERT_EQ(packets.size(), 2u);

  EXPECT_EQ(packets[0]->data, (std::vector<uint8_t>{0x01, 0xAB, 0xCD, 0xEF, 0xAA, 0xBB, 0xCC}));
  ASSERT_EQ(packets[1]->data.size(), 68u);
  EXPECT_EQ(packets[1]->data[0], 0x00);
  EXPECT_EQ(packets[1]->data[1], 0x00);
  EXPECT_EQ(packets[1]->data[2], 0x03);
  EXPECT_EQ(packets[1]->data[3], 0x84);
  for (int i = 0; i < 64; ++i) EXPECT_EQ(packets[1]->data[4 + i], i);

  // use_bus_time is off, so the stamp is the time of reception
  const auto stamp_ns = static_cast<int64_t>(packets[0]->stamp.sec) * 1'000'000'000 +
                        static_cast<int64_t>(packets[0]->stamp.nanosec);
  const auto before_ns =
    std::chrono::duration_cast<std::chrono::nanoseconds>(before.time_since_epoch()).count();
  const auto after_ns =
    std::chrono::duration_cast<std::chrono::nanoseconds>(after.time_since_epoch()).count();
  EXPECT_GE(stamp_ns, before_ns);
  EXPECT_LE(stamp_ns, after_ns);
}

TEST_F(TestSrr520HwInterface, BusTimeWithoutHardwareTimestampFallsBackToSystemTime)
{
  config_->use_bus_time = true;
  config_->receiver_timeout_sec = 0.05;
  hw_interface_->set_sensor_configuration(config_);

  std::atomic_bool received{false};
  std::atomic<uint32_t> stamp_sec{0};
  hw_interface_->register_packet_callback([&](std::unique_ptr<nebula_msgs::msg::NebulaPacket> p) {
    stamp_sec = p->stamp.sec;
    received = true;
  });
  ASSERT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  canfd_frame frame{};
  frame.can_id = 5;
  frame.len = 1;
  send(mock_sensor_->get_sender_fd(), &frame, sizeof(frame), 0);
  for (int i = 0; i < 40 && !received; ++i) std::this_thread::sleep_for(25ms);
  hw_interface_->sensor_interface_stop();

  ASSERT_TRUE(received);
  // A mock socket has no hardware timestamps: the stamp is the current time, not 0
  EXPECT_GT(stamp_sec, 1'600'000'000u);
}

TEST_F(TestSrr520HwInterface, SendFailuresAreReportedAsConnectionErrors)
{
  int fds[2];
  ASSERT_EQ(socketpair(AF_UNIX, SOCK_DGRAM, 0, fds), 0);
  close(fds[1]);  // nobody receives the frames
  config_->interface = "mock_fd:" + std::to_string(fds[0]);
  config_->receiver_timeout_sec = 0.05;
  hw_interface_->set_sensor_configuration(config_);
  ASSERT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  EXPECT_EQ(
    hw_interface_->configure_sensor(1, 0, 0, 0, 0, 0, 2.5f, 0, true, false),
    nebula::Status::CAN_CONNECTION_ERROR);
  EXPECT_EQ(
    hw_interface_->set_vehicle_dynamics(0, 0, 0, 0, true), nebula::Status::CAN_CONNECTION_ERROR);
  EXPECT_TRUE(has_error(logger_->errors(), "Error sending CAN message"));
  hw_interface_->sensor_interface_stop();
  close(fds[0]);
}

TEST_F(TestSrr520HwInterfaceFrames, ConfigureSensorEncodesEveryFieldAndFlag)
{
  // 2.0 m -> (2.0 + 32.767) / 0.001, truncated; floating point may be one count lower
  ASSERT_EQ(
    hw_interface_->configure_sensor(7, 2.0f, -1.0f, 0.5f, 1.0f, 0.25f, 2.5f, 3.0f, false, true),
    nebula::Status::OK);
  const auto frames = wait_for(1);
  ASSERT_EQ(frames.size(), 1u);
  const auto & f = frames[0];
  EXPECT_EQ(f.can_id, srr::sensor_config_can_message_id);
  ASSERT_EQ(f.len, 16u);
  EXPECT_EQ(f.data[0], 7);
  EXPECT_NEAR(be16(f, 1), 34767, 1);
  EXPECT_NEAR(be16(f, 3), 31767, 1);
  EXPECT_NEAR(be16(f, 5), 33267, 1);
  EXPECT_NEAR(be16(f, 7), 33017, 1);
  EXPECT_NEAR(be16(f, 9), 2500, 1);
  EXPECT_NEAR(be16(f, 11), (1.0 + 3.14159) / 9.5877e-05, 1);
  EXPECT_NEAR(be16(f, 13), 35767, 1);
  EXPECT_EQ(f.data[15], 0x81);  // plug top -> 0x01, reset -> 0x80
}

TEST_F(TestSrr520HwInterfaceFrames, ConfigureSensorPlugAndResetFlagsAreIndependent)
{
  EXPECT_EQ(
    hw_interface_->configure_sensor(0, 0, 0, 0, 0, 0, 0, 0, true, true), nebula::Status::OK);
  EXPECT_EQ(
    hw_interface_->configure_sensor(0, 0, 0, 0, 0, 0, 0, 0, false, false), nebula::Status::OK);
  const auto frames = wait_for(2);
  ASSERT_EQ(frames.size(), 2u);
  EXPECT_EQ(frames[0].data[15], 0x80);
  EXPECT_EQ(frames[1].data[15], 0x01);
  // zero values map to the offsets
  EXPECT_NEAR(be16(frames[0], 1), 32767, 1);
  EXPECT_EQ(be16(frames[0], 9), 0);
  EXPECT_NEAR(be16(frames[0], 11), 3.14159 / 9.5877e-05, 1);
}

TEST_F(TestSrr520HwInterfaceFrames, ConfigureSensorRejectsEachOutOfRangeValue)
{
  auto & hw = *hw_interface_;
  const auto err = nebula::Status::SENSOR_CONFIG_ERROR;
  EXPECT_EQ(hw.configure_sensor(0, -32.8f, 0, 0, 0, 0, 0, 0, true, false), err);
  EXPECT_EQ(hw.configure_sensor(0, 0, 32.8f, 0, 0, 0, 0, 0, true, false), err);
  EXPECT_EQ(hw.configure_sensor(0, 0, -32.8f, 0, 0, 0, 0, 0, true, false), err);
  EXPECT_EQ(hw.configure_sensor(0, 0, 0, 32.8f, 0, 0, 0, 0, true, false), err);
  EXPECT_EQ(hw.configure_sensor(0, 0, 0, -32.8f, 0, 0, 0, 0, true, false), err);
  EXPECT_EQ(hw.configure_sensor(0, 0, 0, 0, 3.15f, 0, 0, 0, true, false), err);
  EXPECT_EQ(hw.configure_sensor(0, 0, 0, 0, -3.15f, 0, 0, 0, true, false), err);
  EXPECT_EQ(hw.configure_sensor(0, 0, 0, 0, 0, 32.8f, 0, 0, true, false), err);
  EXPECT_EQ(hw.configure_sensor(0, 0, 0, 0, 0, -32.8f, 0, 0, true, false), err);
  EXPECT_EQ(hw.configure_sensor(0, 0, 0, 0, 0, 0, 65.6f, 0, true, false), err);
  EXPECT_EQ(hw.configure_sensor(0, 0, 0, 0, 0, 0, -0.1f, 0, true, false), err);
  EXPECT_EQ(hw.configure_sensor(0, 0, 0, 0, 0, 0, 0, 32.8f, true, false), err);
  EXPECT_EQ(hw.configure_sensor(0, 0, 0, 0, 0, 0, 0, -32.8f, true, false), err);
  EXPECT_TRUE(has_error(logger_->errors(), "Sensor configuration values out of range!"));
  std::this_thread::sleep_for(100ms);
  EXPECT_TRUE(mock_sensor_->get_received_frames().empty());

  // The limits themselves are accepted
  EXPECT_EQ(
    hw.configure_sensor(
      0, -32.767f, 32.767f, -32.767f, -3.14159f, 32.767f, 65.534f, 32.767f, true, false),
    nebula::Status::OK);
  EXPECT_EQ(wait_for(1).size(), 1u);

  // ... and so are the opposite limits of each value
  EXPECT_EQ(
    hw.configure_sensor(
      0, 32.767f, -32.767f, 32.767f, 3.14159f, -32.767f, 0.f, -32.767f, true, false),
    nebula::Status::OK);
  EXPECT_EQ(wait_for(2).size(), 2u);
}

TEST_F(TestSrr520HwInterfaceFrames, VehicleDynamicsEncodesAllFields)
{
  // accel 2.5 -> (2.5 + 12.7) / 0.1 = 152; lat accel -1 -> 117; yaw rate 1.0; speed 20 m/s
  ASSERT_EQ(
    hw_interface_->set_vehicle_dynamics(2.5f, -1.0f, 1.0f, 20.0f, false), nebula::Status::OK);
  const auto frames = wait_for(1);
  ASSERT_EQ(frames.size(), 1u);
  const auto & f = frames[0];
  EXPECT_EQ(f.can_id, srr::veh_dyn_can_message_id);
  ASSERT_EQ(f.len, 8u);
  EXPECT_NEAR(f.data[0], 152, 1);
  EXPECT_NEAR(f.data[1], 117, 1);
  const int yaw = (f.data[2] << 4) | (f.data[3] >> 4);
  const int velocity = ((f.data[3] & 0x0F) << 8) | f.data[4];
  EXPECT_NEAR(yaw, (1.0 + 3.14159) / 0.001534729, 1);
  EXPECT_NEAR(velocity, 20.0 / 0.024425989, 1);
  EXPECT_EQ(f.data[5], 1);  // forward
  EXPECT_EQ(f.data[6], 0);
  EXPECT_EQ(f.data[7], 0);
}

TEST_F(TestSrr520HwInterfaceFrames, VehicleDynamicsDirection)
{
  EXPECT_EQ(hw_interface_->set_vehicle_dynamics(0, 0, 0, 10.f, true), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_vehicle_dynamics(0, 0, 0, -10.f, false), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_vehicle_dynamics(0, 0, 0, 0.f, false), nebula::Status::OK);
  const auto frames = wait_for(3);
  ASSERT_EQ(frames.size(), 3u);
  EXPECT_EQ(frames[0].data[5], 0);  // standstill wins over the speed
  EXPECT_EQ(frames[1].data[5], 2);  // backwards
  EXPECT_EQ(frames[2].data[5], 2);  // zero speed without the standstill flag counts as backwards
  // The speed is sent as a magnitude
  const int velocity0 = ((frames[0].data[3] & 0x0F) << 8) | frames[0].data[4];
  const int velocity1 = ((frames[1].data[3] & 0x0F) << 8) | frames[1].data[4];
  EXPECT_EQ(velocity0, velocity1);
  EXPECT_NEAR(velocity1, 10.0 / 0.024425989, 1);
  // zero acceleration is the offset 12.7 / 0.1
  EXPECT_NEAR(frames[0].data[0], 127, 1);
  EXPECT_NEAR(frames[0].data[1], 127, 1);
}

TEST_F(TestSrr520HwInterfaceFrames, VehicleDynamicsRejectsEachOutOfRangeValue)
{
  auto & hw = *hw_interface_;
  const auto err = nebula::Status::SENSOR_CONFIG_ERROR;
  EXPECT_EQ(hw.set_vehicle_dynamics(12.8f, 0, 0, 0, false), err);
  EXPECT_EQ(hw.set_vehicle_dynamics(-12.8f, 0, 0, 0, false), err);
  EXPECT_EQ(hw.set_vehicle_dynamics(0, 12.8f, 0, 0, false), err);
  EXPECT_EQ(hw.set_vehicle_dynamics(0, -12.8f, 0, 0, false), err);
  EXPECT_EQ(hw.set_vehicle_dynamics(0, 0, 3.15f, 0, false), err);
  EXPECT_EQ(hw.set_vehicle_dynamics(0, 0, -3.15f, 0, false), err);
  EXPECT_EQ(hw.set_vehicle_dynamics(0, 0, 0, 101.f, false), err);
  EXPECT_EQ(hw.set_vehicle_dynamics(0, 0, 0, -101.f, false), err);
  EXPECT_TRUE(has_error(logger_->errors(), "Vehicle dynamics out of range!"));
  std::this_thread::sleep_for(100ms);
  EXPECT_TRUE(mock_sensor_->get_received_frames().empty());
}

TEST_F(TestSrr520HwInterfaceFrames, CharacterizeVelocityLimitIgnoresTheFractionalPart)
{
  // Characterization of a suspected bug: the limit is checked with the unqualified `abs`, which
  // for a float argument resolves to the integer overload in this translation unit and truncates
  // 100.5 to 100. The documented limit is 100 m/s, but speeds up to (excluding) 101 are accepted.
  EXPECT_EQ(hw_interface_->set_vehicle_dynamics(0, 0, 0, 100.5f, false), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_vehicle_dynamics(0, 0, 0, -100.99f, false), nebula::Status::OK);
  EXPECT_EQ(
    hw_interface_->set_vehicle_dynamics(0, 0, 0, 101.f, false),
    nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(wait_for(2).size(), 2u);
}

TEST_F(TestSrr520HwInterfaceFrames, SyncWithoutBusTimeSendsSyncAndFollowUpWithCrc)
{
  hw_interface_->sensor_sync();
  hw_interface_->sensor_sync();
  const auto frames = wait_for(4);
  ASSERT_EQ(frames.size(), 4u);

  // Each sync is followed by its follow-up right away, so there is nothing to warn about
  EXPECT_TRUE(logger_->errors().empty());

  for (size_t pair = 0; pair < 2; ++pair) {
    const auto & sync = frames[2 * pair];
    const auto & follow_up = frames[2 * pair + 1];
    EXPECT_EQ(sync.can_id, srr::sync_follow_up_can_message_id);
    EXPECT_EQ(follow_up.can_id, srr::sync_follow_up_can_message_id);
    ASSERT_EQ(sync.len, 8u);
    ASSERT_EQ(follow_up.len, 8u);

    EXPECT_EQ(sync.data[0], 0x20);
    EXPECT_EQ(follow_up.data[0], 0x28);
    // The sequence counter is increased once per sync/follow-up pair
    EXPECT_EQ(sync.data[2], pair);
    EXPECT_EQ(follow_up.data[2], pair);
    EXPECT_EQ(sync.data[3], 0);
    EXPECT_EQ(follow_up.data[3], 0);

    const std::vector<uint8_t> sync_crc_input{
      sync.data[2], sync.data[3], sync.data[4], sync.data[5], sync.data[6], sync.data[7], 0};
    EXPECT_EQ(sync.data[1], crc8h2f(sync_crc_input));
    const std::vector<uint8_t> follow_crc_input{
      follow_up.data[2],
      follow_up.data[3],
      follow_up.data[4],
      follow_up.data[5],
      follow_up.data[6],
      follow_up.data[7],
      0};
    EXPECT_EQ(follow_up.data[1], crc8h2f(follow_crc_input));
  }

  // Sync carries the seconds, follow-up the nanoseconds of the same time stamp
  const uint32_t sec = (frames[0].data[4] << 24) | (frames[0].data[5] << 16) |
                       (frames[0].data[6] << 8) | frames[0].data[7];
  const uint32_t nsec = (frames[1].data[4] << 24) | (frames[1].data[5] << 16) |
                        (frames[1].data[6] << 8) | frames[1].data[7];
  const auto now_sec = std::chrono::duration_cast<std::chrono::seconds>(
                         std::chrono::system_clock::now().time_since_epoch())
                         .count();
  EXPECT_NEAR(static_cast<double>(sec), static_cast<double>(now_sec), 5.0);
  EXPECT_LT(nsec, 1'000'000'000u);
}

TEST_F(TestSrr520HwInterfaceFrames, SyncCounterWrapsAroundAfterSixteenPairs)
{
  for (int i = 0; i < 17; ++i) hw_interface_->sensor_sync();
  const auto frames = wait_for(34);
  ASSERT_EQ(frames.size(), 34u);
  EXPECT_EQ(frames[2 * 15].data[2] & 0x0F, 15);
  EXPECT_EQ(frames[2 * 16].data[2] & 0x0F, 0);
}

TEST_F(TestSrr520HwInterfaceFrames, FollowUpIsOnlySentWhenSyncingOnBusTime)
{
  // Without bus time sync the follow-up is part of sensor_sync() already
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 100;
  hw_interface_->sensor_sync_follow_up(stamp);
  std::this_thread::sleep_for(100ms);
  EXPECT_TRUE(mock_sensor_->get_received_frames().empty());
}

TEST_F(TestSrr520HwInterfaceFrames, FollowUpSecondsAreTheDifferenceToTheSyncSecondAtAnyClockParity)
{
  config_->sync_use_bus_time = true;
  // The sync stamp is taken from the system clock; two rounds in different seconds make sure that
  // the result does not depend on the parity of the current second
  for (int round = 0; round < 2; ++round) {
    hw_interface_->sensor_sync();
    auto frames = wait_for(2 * round + 1);
    ASSERT_EQ(frames.size(), 2u * round + 1);
    const auto & sync = frames.back();
    const uint32_t sync_sec =
      (sync.data[4] << 24) | (sync.data[5] << 16) | (sync.data[6] << 8) | sync.data[7];

    builtin_interfaces::msg::Time stamp;
    stamp.sec = sync_sec + 1;  // the bus stamp is one second and 5 ns after the sync second
    stamp.nanosec = 5;
    hw_interface_->sensor_sync_follow_up(stamp);
    frames = wait_for(2 * round + 2);
    ASSERT_EQ(frames.size(), 2u * round + 2);
    const auto & f = frames.back();
    EXPECT_EQ(f.data[3], 1) << "round " << round;  // seconds & 3
    EXPECT_EQ(f.data[4], 0);
    EXPECT_EQ(f.data[5], 0);
    EXPECT_EQ(f.data[6], 0);
    EXPECT_EQ(f.data[7], 5);
    std::this_thread::sleep_for(1100ms);
  }
}

TEST_F(TestSrr520HwInterfaceFrames, FollowUpOnBusTimeCarriesTheDelayToTheSyncSeconds)
{
  config_->sync_use_bus_time = true;
  hw_interface_->sensor_sync();  // only the sync frame, the follow-up waits for the bus stamp
  EXPECT_TRUE(logger_->errors().empty());
  auto frames = wait_for(1);
  ASSERT_EQ(frames.size(), 1u);
  const uint32_t sync_sec = (frames[0].data[4] << 24) | (frames[0].data[5] << 16) |
                            (frames[0].data[6] << 8) | frames[0].data[7];

  // The bus transmitted the sync frame 123456789 ns after the full second
  builtin_interfaces::msg::Time stamp;
  stamp.sec = sync_sec;
  stamp.nanosec = 123456789;
  hw_interface_->sensor_sync_follow_up(stamp);
  frames = wait_for(2);
  ASSERT_EQ(frames.size(), 2u);
  const auto & f = frames[1];
  EXPECT_EQ(f.can_id, srr::sync_follow_up_can_message_id);
  EXPECT_EQ(f.data[0], 0x28);
  EXPECT_EQ(f.data[2], 0);
  EXPECT_EQ(f.data[3], 0);
  EXPECT_EQ(f.data[4], 0x07);
  EXPECT_EQ(f.data[5], 0x5B);
  EXPECT_EQ(f.data[6], 0xCD);
  EXPECT_EQ(f.data[7], 0x15);
  const std::vector<uint8_t> crc_input{f.data[2], f.data[3], f.data[4], f.data[5],
                                       f.data[6], f.data[7], 0};
  EXPECT_EQ(f.data[1], crc8h2f(crc_input));

  // A second follow-up for the same sync is ignored
  hw_interface_->sensor_sync_follow_up(stamp);
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(mock_sensor_->get_received_frames().size(), 2u);

  // The next sync starts a new pair with the incremented counter, and does not warn
  hw_interface_->sensor_sync();
  frames = wait_for(3);
  ASSERT_EQ(frames.size(), 3u);
  EXPECT_EQ(frames[2].data[2] & 0x0F, 1);
  EXPECT_TRUE(logger_->errors().empty());

  // A sync that follows a sync whose follow-up was never sent is reported
  hw_interface_->sensor_sync();
  EXPECT_TRUE(has_error(logger_->errors(), "without having sent a FollowUp message first"));
  hw_interface_->sensor_sync_follow_up(stamp);
  wait_for(5);

  // Seconds of the follow-up delay are limited to the lowest two bits
  hw_interface_->sensor_sync();
  stamp.sec = static_cast<int32_t>(
    std::chrono::duration_cast<std::chrono::seconds>(
      std::chrono::system_clock::now().time_since_epoch())
      .count() +
    5);
  stamp.nanosec = 0;
  hw_interface_->sensor_sync_follow_up(stamp);
  frames = wait_for(7);
  ASSERT_EQ(frames.size(), 7u);
  EXPECT_EQ(frames[6].data[3], 5 & 0x3);
}

TEST_F(TestSrr520HwInterface, SyncWithoutASocketIsReported)
{
  hw_interface_->sensor_sync();
  EXPECT_TRUE(has_error(logger_->errors(), "Can sender is invalid so can not do sync up"));

  // sync_use_bus_time is off, so the follow-up logs the problem and returns
  builtin_interfaces::msg::Time stamp;
  hw_interface_->sensor_sync_follow_up(stamp);
  EXPECT_TRUE(has_error(logger_->errors(), "Can sender is invalid so can not do follow up"));
}

int main(int argc, char * argv[])
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
