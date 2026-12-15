// Copyright 2026 TIER IV, Inc.

#include "nebula_robosense_hw_interfaces/robosense_hw_interface.hpp"

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>

#include <atomic>
#include <chrono>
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
  void error(const std::string &) override {}
  std::shared_ptr<nebula::drivers::loggers::Logger> child(const std::string &) override
  {
    return std::make_shared<DummyLogger>();
  }
};

class RecordingLogger : public nebula::drivers::loggers::Logger
{
public:
  void debug(const std::string &) override {}
  void info(const std::string & message) override { infos.push_back(message); }
  void warn(const std::string &) override {}
  void error(const std::string & message) override { errors.push_back(message); }
  std::shared_ptr<nebula::drivers::loggers::Logger> child(const std::string &) override
  {
    return std::make_shared<RecordingLogger>();
  }
  std::vector<std::string> infos;
  std::vector<std::string> errors;
};

class TestRobosenseHwInterface : public ::testing::Test
{
protected:
  void SetUp() override
  {
    logger_ = std::make_shared<DummyLogger>();
    hw_interface_ = std::make_shared<nebula::drivers::RobosenseHwInterface>(logger_);

    config_ = std::make_shared<nebula::drivers::RobosenseSensorConfiguration>();
    config_->host_ip = "127.0.0.1";
    config_->data_port = 2368;
    config_->sensor_ip = "127.0.0.2";
    config_->gnss_port = 7788;
    config_->sensor_model = nebula::drivers::SensorModel::ROBOSENSE_HELIOS;

    hw_interface_->set_sensor_configuration(config_);
  }

  void TearDown() override
  {
    // Neither info nor sensor stop methods exist, they just destroy the UDP socket unique_ptrs.
    // They are closed when hw_interface_ is destroyed.
  }

  void setup_mock_sender(uint16_t src_port, uint16_t dst_port)
  {
    mock_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    int opt = 1;
    setsockopt(mock_fd_, SOL_SOCKET, SO_REUSEADDR | SO_REUSEPORT, &opt, sizeof(opt));

    sockaddr_in src_addr{};
    src_addr.sin_family = AF_INET;
    src_addr.sin_port = htons(src_port);                  // explicitly use the required sender port
    inet_pton(AF_INET, "127.0.0.2", &src_addr.sin_addr);  // bind to the mock IP

    if (bind(mock_fd_, reinterpret_cast<struct sockaddr *>(&src_addr), sizeof(src_addr)) < 0) {
      throw std::runtime_error("bind mock fd failed");
    }

    dst_addr_.sin_family = AF_INET;
    dst_addr_.sin_port = htons(dst_port);
    inet_pton(AF_INET, "127.0.0.1", &dst_addr_.sin_addr);
  }

  void send_mock_payload()
  {
    std::vector<uint8_t> dummy_payload(512, 0xAB);
    sendto(
      mock_fd_, dummy_payload.data(), dummy_payload.size(), 0,
      reinterpret_cast<struct sockaddr *>(&dst_addr_), sizeof(dst_addr_));
  }

  std::shared_ptr<DummyLogger> logger_;
  std::shared_ptr<nebula::drivers::RobosenseSensorConfiguration> config_;
  std::shared_ptr<nebula::drivers::RobosenseHwInterface> hw_interface_;

  int mock_fd_{-1};
  sockaddr_in dst_addr_{};
};

TEST_F(TestRobosenseHwInterface, TestLifecycle)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->info_interface_start(), nebula::Status::OK);
}

TEST_F(TestRobosenseHwInterface, TestSetSensorConfigurationValidation)
{
  auto bad_config = std::make_shared<nebula::drivers::RobosenseSensorConfiguration>();
  bad_config->sensor_model = nebula::drivers::SensorModel::UNKNOWN;
  EXPECT_EQ(
    hw_interface_->set_sensor_configuration(bad_config), nebula::Status::INVALID_SENSOR_MODEL);
}

TEST_F(TestRobosenseHwInterface, TestSensorPacketCallback)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  std::atomic_bool callback_triggered{false};
  hw_interface_->register_scan_callback([&](std::vector<uint8_t> & buffer) {
    if (buffer.size() > 0) callback_triggered = true;
  });

  setup_mock_sender(config_->data_port, config_->data_port);

  for (int i = 0; i < 5; ++i) {
    send_mock_payload();
    std::this_thread::sleep_for(10ms);
    if (callback_triggered) break;
  }

  EXPECT_TRUE(callback_triggered);
  if (mock_fd_ != -1) close(mock_fd_);
}

TEST_F(TestRobosenseHwInterface, TestInfoPacketCallback)
{
  EXPECT_EQ(hw_interface_->info_interface_start(), nebula::Status::OK);

  std::atomic_bool callback_triggered{false};
  hw_interface_->register_info_callback([&](std::vector<uint8_t> & buffer) {
    if (buffer.size() > 0) callback_triggered = true;
  });

  setup_mock_sender(config_->gnss_port, config_->gnss_port);

  for (int i = 0; i < 5; ++i) {
    send_mock_payload();
    std::this_thread::sleep_for(10ms);
    if (callback_triggered) break;
  }

  EXPECT_TRUE(callback_triggered);
  if (mock_fd_ != -1) close(mock_fd_);
}

TEST_F(TestRobosenseHwInterface, TestCallbacksWithoutRegistrationAreIgnored)
{
  std::vector<uint8_t> buffer(8, 0x11);
  EXPECT_NO_THROW(hw_interface_->receive_sensor_packet_callback(buffer));
  EXPECT_NO_THROW(hw_interface_->receive_info_packet_callback(buffer));
  EXPECT_EQ(buffer, std::vector<uint8_t>(8, 0x11));
}

TEST_F(TestRobosenseHwInterface, TestCallbacksAreDispatchedToTheirOwnHandler)
{
  std::vector<std::vector<uint8_t>> scans;
  std::vector<std::vector<uint8_t>> infos;
  EXPECT_EQ(
    hw_interface_->register_scan_callback([&](std::vector<uint8_t> & b) { scans.push_back(b); }),
    nebula::Status::OK);
  EXPECT_EQ(
    hw_interface_->register_info_callback([&](std::vector<uint8_t> & b) { infos.push_back(b); }),
    nebula::Status::OK);

  std::vector<uint8_t> scan_buffer{1, 2, 3};
  std::vector<uint8_t> info_buffer{4, 5};
  hw_interface_->receive_sensor_packet_callback(scan_buffer);
  hw_interface_->receive_info_packet_callback(info_buffer);

  ASSERT_EQ(scans.size(), 1u);
  ASSERT_EQ(infos.size(), 1u);
  EXPECT_EQ(scans[0], scan_buffer);
  EXPECT_EQ(infos[0], info_buffer);

  // Registering a new callback replaces the old one
  int replaced_calls = 0;
  hw_interface_->register_scan_callback([&](std::vector<uint8_t> &) { ++replaced_calls; });
  hw_interface_->receive_sensor_packet_callback(scan_buffer);
  EXPECT_EQ(replaced_calls, 1);
  EXPECT_EQ(scans.size(), 1u);
}

TEST_F(TestRobosenseHwInterface, TestSetSensorConfigurationAcceptsAllRobosenseModels)
{
  using nebula::drivers::SensorModel;
  for (auto model :
       {SensorModel::ROBOSENSE_BPEARL_V3, SensorModel::ROBOSENSE_BPEARL_V4,
        SensorModel::ROBOSENSE_HELIOS}) {
    auto config = std::make_shared<nebula::drivers::RobosenseSensorConfiguration>(*config_);
    config->sensor_model = model;
    EXPECT_EQ(hw_interface_->set_sensor_configuration(config), nebula::Status::OK);
  }

  auto other = std::make_shared<nebula::drivers::RobosenseSensorConfiguration>(*config_);
  other->sensor_model = SensorModel::HESAI_PANDAR64;
  EXPECT_EQ(hw_interface_->set_sensor_configuration(other), nebula::Status::INVALID_SENSOR_MODEL);
}

TEST_F(TestRobosenseHwInterface, TestStartupFailureIsReportedAsUdpConnectionError)
{
  auto logger = std::make_shared<RecordingLogger>();
  nebula::drivers::RobosenseHwInterface interface(logger);

  // 192.0.2.1 (TEST-NET-1) is not a local address, so binding to it fails
  auto config = std::make_shared<nebula::drivers::RobosenseSensorConfiguration>(*config_);
  config->host_ip = "192.0.2.1";
  ASSERT_EQ(interface.set_sensor_configuration(config), nebula::Status::OK);

  EXPECT_EQ(interface.sensor_interface_start(), nebula::Status::UDP_CONNECTION_ERROR);
  ASSERT_EQ(logger->infos.size(), 1u);
  EXPECT_EQ(logger->infos[0], "Starting UDP server for data packets on: 127.0.0.2: 2368");
  ASSERT_EQ(logger->errors.size(), 1u);
  EXPECT_NE(logger->errors[0].find(" 127.0.0.2,2368: "), std::string::npos) << logger->errors[0];

  EXPECT_EQ(interface.info_interface_start(), nebula::Status::UDP_CONNECTION_ERROR);
  ASSERT_EQ(logger->infos.size(), 2u);
  EXPECT_EQ(logger->infos[1], "Starting UDP server for info packets on: 127.0.0.2: 7788");
  ASSERT_EQ(logger->errors.size(), 2u);
  EXPECT_NE(logger->errors[1].find(" 127.0.0.2,7788: "), std::string::npos) << logger->errors[1];
}

int main(int argc, char * argv[])
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
