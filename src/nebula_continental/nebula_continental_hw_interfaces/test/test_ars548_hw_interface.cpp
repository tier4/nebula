// Copyright 2026 TIER IV, Inc.

#include "nebula_continental_hw_interfaces/continental_ars548_hw_interface.hpp"

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using std::chrono_literals::operator""ms;

class MockUdpServer
{
public:
  MockUdpServer(const std::string & ip, uint16_t port)
  {
    fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) throw std::runtime_error("socket failed");

    int opt = 1;
    setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR | SO_REUSEPORT, &opt, sizeof(opt));

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    inet_pton(AF_INET, ip.c_str(), &address.sin_addr);

    if (bind(fd_, reinterpret_cast<struct sockaddr *>(&address), sizeof(address)) < 0) {
      throw std::runtime_error("bind failed");
    }

    running_ = true;
    thread_ = std::thread([this]() {
      while (running_) {
        fd_set readfds;
        FD_ZERO(&readfds);
        FD_SET(fd_, &readfds);

        timeval tv{0, 50000};  // 50ms timeout
        int ret = select(fd_ + 1, &readfds, nullptr, nullptr, &tv);

        if (ret > 0 && FD_ISSET(fd_, &readfds)) {
          std::vector<uint8_t> buffer(65536);
          sockaddr_in client_addr{};
          socklen_t client_len = sizeof(client_addr);
          ssize_t bytes = recvfrom(
            fd_, buffer.data(), buffer.size(), 0, reinterpret_cast<struct sockaddr *>(&client_addr),
            &client_len);

          if (bytes > 0) {
            std::lock_guard<std::mutex> lock(mutex_);
            received_packets_.push_back(
              std::vector<uint8_t>(buffer.begin(), buffer.begin() + bytes));
          }
        }
      }
    });
  }

  ~MockUdpServer()
  {
    running_ = false;
    if (thread_.joinable()) thread_.join();
    if (fd_ >= 0) close(fd_);
  }

  std::vector<std::vector<uint8_t>> get_received_packets()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return received_packets_;
  }

  void clear_packets()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    received_packets_.clear();
  }

private:
  int fd_{-1};
  std::atomic_bool running_{false};
  std::thread thread_;
  std::mutex mutex_;
  std::vector<std::vector<uint8_t>> received_packets_;
};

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

class TestArs548HwInterface : public ::testing::Test
{
protected:
  void SetUp() override
  {
    logger_ = std::make_shared<DummyLogger>();
    hw_interface_ =
      std::make_shared<nebula::drivers::continental_ars548::ContinentalARS548HwInterface>(logger_);

    config_ =
      std::make_shared<nebula::drivers::continental_ars548::ContinentalARS548SensorConfiguration>();
    config_->host_ip = "127.0.0.1";
    config_->data_port = 42102;
    config_->sensor_ip = "127.0.0.1";
    config_->configuration_sensor_port = 42101;
    config_->multicast_ip = "224.0.2.2";

    hw_interface_->set_sensor_configuration(config_);

    // Start a mock server representing the ARS548 sensor listening for configuration commands
    mock_sensor_ =
      std::make_unique<MockUdpServer>(config_->sensor_ip, config_->configuration_sensor_port);
  }

  void TearDown() override
  {
    if (hw_interface_) {
      hw_interface_->sensor_interface_stop();
    }
    mock_sensor_.reset();
  }

  std::shared_ptr<DummyLogger> logger_;
  std::shared_ptr<nebula::drivers::continental_ars548::ContinentalARS548SensorConfiguration>
    config_;
  std::shared_ptr<nebula::drivers::continental_ars548::ContinentalARS548HwInterface> hw_interface_;
  std::unique_ptr<MockUdpServer> mock_sensor_;
};

// --- Test Cases ---

TEST_F(TestArs548HwInterface, TestLifecycle)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->sensor_interface_stop(), nebula::Status::OK);
}

TEST_F(TestArs548HwInterface, TestPacketCallback)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  std::atomic_bool callback_triggered{false};
  hw_interface_->register_packet_callback(
    [&](std::unique_ptr<nebula_msgs::msg::NebulaPacket> packet) {
      callback_triggered = true;
      EXPECT_GT(packet->data.size(), 0u);
    });

  // Inject a fake data packet from the mock sensor
  int sockfd = socket(AF_INET, SOCK_DGRAM, 0);

  int opt = 1;
  setsockopt(sockfd, SOL_SOCKET, SO_REUSEADDR | SO_REUSEPORT, &opt, sizeof(opt));

  sockaddr_in src_addr{};
  src_addr.sin_family = AF_INET;
  src_addr.sin_port = htons(config_->data_port);
  inet_pton(AF_INET, config_->sensor_ip.c_str(), &src_addr.sin_addr);
  bind(sockfd, reinterpret_cast<struct sockaddr *>(&src_addr), sizeof(src_addr));

  sockaddr_in dest_addr{};
  dest_addr.sin_family = AF_INET;
  dest_addr.sin_port = htons(config_->data_port);
  inet_pton(AF_INET, config_->multicast_ip.c_str(), &dest_addr.sin_addr);

  // Buffer must be >= sizeof(HeaderPacket) (8 bytes) to pass validation check
  std::vector<uint8_t> fake_data(16, 0xAA);
  sendto(
    sockfd, fake_data.data(), fake_data.size(), 0, reinterpret_cast<struct sockaddr *>(&dest_addr),
    sizeof(dest_addr));
  close(sockfd);

  for (int i = 0; i < 20; ++i) {
    if (callback_triggered) break;
    std::this_thread::sleep_for(50ms);
  }

  EXPECT_TRUE(callback_triggered);
}

TEST_F(TestArs548HwInterface, TestSetSensorMounting)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  EXPECT_EQ(
    hw_interface_->set_sensor_mounting(101.f, 0.f, 1.0f, 0.f, 0.f, 0),
    nebula::Status::SENSOR_CONFIG_ERROR);

  EXPECT_EQ(
    hw_interface_->set_sensor_mounting(2.0f, 0.5f, 1.0f, 0.1f, 0.05f, 1), nebula::Status::OK);

  std::this_thread::sleep_for(100ms);
  auto packets = mock_sensor_->get_received_packets();
  ASSERT_EQ(packets.size(), 1u);
  EXPECT_EQ(packets[0].size(), sizeof(nebula::drivers::continental_ars548::ConfigurationPacket));
}

TEST_F(TestArs548HwInterface, TestSetVehicleParameters)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  EXPECT_EQ(
    hw_interface_->set_vehicle_parameters(101.f, 2.0f, 1.5f, 3.0f),
    nebula::Status::SENSOR_CONFIG_ERROR);

  EXPECT_EQ(hw_interface_->set_vehicle_parameters(4.5f, 2.0f, 1.5f, 3.0f), nebula::Status::OK);

  std::this_thread::sleep_for(100ms);
  auto packets = mock_sensor_->get_received_packets();
  ASSERT_EQ(packets.size(), 1u);
  EXPECT_EQ(packets[0].size(), sizeof(nebula::drivers::continental_ars548::ConfigurationPacket));
}

TEST_F(TestArs548HwInterface, TestSetRadarParameters)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  EXPECT_EQ(
    hw_interface_->set_radar_parameters(90, 1, 50, 10, 1, 0), nebula::Status::SENSOR_CONFIG_ERROR);

  EXPECT_EQ(hw_interface_->set_radar_parameters(300, 1, 50, 10, 1, 0), nebula::Status::OK);

  std::this_thread::sleep_for(100ms);
  auto packets = mock_sensor_->get_received_packets();
  ASSERT_EQ(packets.size(), 1u);
  EXPECT_EQ(packets[0].size(), sizeof(nebula::drivers::continental_ars548::ConfigurationPacket));
}

TEST_F(TestArs548HwInterface, TestSetSensorIpAddress)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  EXPECT_EQ(
    hw_interface_->set_sensor_ip_address("invalid_ip"), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw_interface_->set_sensor_ip_address("192.168.2.5"), nebula::Status::OK);

  std::this_thread::sleep_for(100ms);
  auto packets = mock_sensor_->get_received_packets();
  ASSERT_EQ(packets.size(), 1u);
  EXPECT_EQ(packets[0].size(), sizeof(nebula::drivers::continental_ars548::ConfigurationPacket));
}

TEST_F(TestArs548HwInterface, TestSetAccelerationLateralCog)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  EXPECT_EQ(hw_interface_->set_acceleration_lateral_cog(70.0f), nebula::Status::ERROR_1);
  EXPECT_EQ(hw_interface_->set_acceleration_lateral_cog(5.0f), nebula::Status::OK);

  std::this_thread::sleep_for(100ms);
  auto packets = mock_sensor_->get_received_packets();
  ASSERT_EQ(packets.size(), 1u);
  EXPECT_EQ(
    packets[0].size(), sizeof(nebula::drivers::continental_ars548::AccelerationLateralCoGPacket));
}

TEST_F(TestArs548HwInterface, TestSetAccelerationLongitudinalCog)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  EXPECT_EQ(hw_interface_->set_acceleration_longitudinal_cog(-70.f), nebula::Status::ERROR_1);
  EXPECT_EQ(hw_interface_->set_acceleration_longitudinal_cog(-2.5f), nebula::Status::OK);

  std::this_thread::sleep_for(100ms);
  auto packets = mock_sensor_->get_received_packets();
  ASSERT_EQ(packets.size(), 1u);
  EXPECT_EQ(
    packets[0].size(),
    sizeof(nebula::drivers::continental_ars548::AccelerationLongitudinalCoGPacket));
}

TEST_F(TestArs548HwInterface, TestSetCharacteristicSpeed)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  EXPECT_EQ(hw_interface_->set_characteristic_speed(-1.f), nebula::Status::ERROR_1);
  EXPECT_EQ(hw_interface_->set_characteristic_speed(20.0f), nebula::Status::OK);

  std::this_thread::sleep_for(100ms);
  auto packets = mock_sensor_->get_received_packets();
  ASSERT_EQ(packets.size(), 1u);
  EXPECT_EQ(
    packets[0].size(), sizeof(nebula::drivers::continental_ars548::CharacteristicSpeedPacket));
}

TEST_F(TestArs548HwInterface, TestSetDrivingDirection)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  EXPECT_EQ(hw_interface_->set_driving_direction(0), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_driving_direction(1), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_driving_direction(-1), nebula::Status::OK);

  std::this_thread::sleep_for(100ms);
  auto packets = mock_sensor_->get_received_packets();
  ASSERT_EQ(packets.size(), 3u);
  for (const auto & packet : packets) {
    EXPECT_EQ(packet.size(), sizeof(nebula::drivers::continental_ars548::DrivingDirectionPacket));
  }
}

TEST_F(TestArs548HwInterface, TestSetSteeringAngleFrontAxle)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  EXPECT_EQ(hw_interface_->set_steering_angle_front_axle(100.f), nebula::Status::ERROR_1);
  EXPECT_EQ(hw_interface_->set_steering_angle_front_axle(45.f), nebula::Status::OK);

  std::this_thread::sleep_for(100ms);
  auto packets = mock_sensor_->get_received_packets();
  ASSERT_EQ(packets.size(), 1u);
  EXPECT_EQ(
    packets[0].size(), sizeof(nebula::drivers::continental_ars548::SteeringAngleFrontAxlePacket));
}

TEST_F(TestArs548HwInterface, TestSetVelocityVehicle)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  EXPECT_EQ(hw_interface_->set_velocity_vehicle(400.f), nebula::Status::ERROR_1);
  EXPECT_EQ(hw_interface_->set_velocity_vehicle(120.f), nebula::Status::OK);

  std::this_thread::sleep_for(100ms);
  auto packets = mock_sensor_->get_received_packets();
  ASSERT_EQ(packets.size(), 1u);
  EXPECT_EQ(packets[0].size(), sizeof(nebula::drivers::continental_ars548::VelocityVehiclePacket));
}

TEST_F(TestArs548HwInterface, TestSetYawRate)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  EXPECT_EQ(hw_interface_->set_yaw_rate(-200.f), nebula::Status::ERROR_1);
  EXPECT_EQ(hw_interface_->set_yaw_rate(10.f), nebula::Status::OK);

  std::this_thread::sleep_for(100ms);
  auto packets = mock_sensor_->get_received_packets();
  ASSERT_EQ(packets.size(), 1u);
  EXPECT_EQ(packets[0].size(), sizeof(nebula::drivers::continental_ars548::YawRatePacket));
}

TEST_F(TestArs548HwInterface, TestSafeSendFailure)
{
  // Do not call sensor_interface_start().
  // Thus udp_socket_ is null, and setting parameters should naturally fail at safe_send().
  EXPECT_EQ(hw_interface_->set_velocity_vehicle(120.f), nebula::Status::UDP_CONNECTION_ERROR);
}

namespace
{
namespace ars = nebula::drivers::continental_ars548;

template <typename T>
T parse(const std::vector<uint8_t> & bytes)
{
  T packet{};
  EXPECT_EQ(bytes.size(), sizeof(T));
  std::memcpy(&packet, bytes.data(), std::min(bytes.size(), sizeof(T)));
  return packet;
}

bool has_error(const std::vector<std::string> & errors, const std::string & part)
{
  return std::any_of(errors.begin(), errors.end(), [&](const std::string & e) {
    return e.find(part) != std::string::npos;
  });
}
}  // namespace

class TestArs548HwInterfacePayloads : public TestArs548HwInterface
{
protected:
  /// Waits for the mock sensor to have received `count` packets and returns them
  std::vector<std::vector<uint8_t>> wait_for(size_t count)
  {
    for (int i = 0; i < 40; ++i) {
      auto packets = mock_sensor_->get_received_packets();
      if (packets.size() >= count) return packets;
      std::this_thread::sleep_for(25ms);
    }
    return mock_sensor_->get_received_packets();
  }

  void SetUp() override
  {
    TestArs548HwInterface::SetUp();
    ASSERT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);
  }
};

TEST_F(TestArs548HwInterface, StartFailsWithAnUnusableHostAddress)
{
  config_->host_ip = "not an ip";
  hw_interface_->set_sensor_configuration(config_);
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::UDP_CONNECTION_ERROR);
  EXPECT_TRUE(has_error(logger_->errors(), "Failed to start sensor interface"));
  EXPECT_TRUE(has_error(logger_->errors(), "127.0.0.1:42102"));
  // No socket, so sending fails as well
  EXPECT_EQ(hw_interface_->set_velocity_vehicle(1.f), nebula::Status::UDP_CONNECTION_ERROR);
}

TEST_F(TestArs548HwInterface, StopRemovesTheSocket)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_velocity_vehicle(1.f), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->sensor_interface_stop(), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_velocity_vehicle(1.f), nebula::Status::UDP_CONNECTION_ERROR);
  EXPECT_TRUE(has_error(logger_->errors(), "UDP socket not initialized"));
}

TEST_F(TestArs548HwInterface, SendErrorsAreReportedAsConnectionErrors)
{
  // The kernel refuses datagrams to port 0
  config_->configuration_sensor_port = 0;
  hw_interface_->set_sensor_configuration(config_);
  ASSERT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_velocity_vehicle(1.f), nebula::Status::UDP_CONNECTION_ERROR);
  EXPECT_TRUE(has_error(logger_->errors(), "Failed to send packet"));
}

TEST_F(TestArs548HwInterface, TooShortPacketsAreDroppedAndLogged)
{
  ASSERT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);
  std::atomic_int received{0};
  hw_interface_->register_packet_callback(
    [&](std::unique_ptr<nebula_msgs::msg::NebulaPacket> packet) {
      received++;
      EXPECT_EQ(packet->data.size(), 8u);
      EXPECT_GT(packet->stamp.sec, 0);
    });

  int sockfd = socket(AF_INET, SOCK_DGRAM, 0);
  int opt = 1;
  setsockopt(sockfd, SOL_SOCKET, SO_REUSEADDR | SO_REUSEPORT, &opt, sizeof(opt));
  sockaddr_in src_addr{};
  src_addr.sin_family = AF_INET;
  src_addr.sin_port = htons(config_->data_port);
  inet_pton(AF_INET, config_->sensor_ip.c_str(), &src_addr.sin_addr);
  ASSERT_EQ(bind(sockfd, reinterpret_cast<struct sockaddr *>(&src_addr), sizeof(src_addr)), 0);
  sockaddr_in dest_addr{};
  dest_addr.sin_family = AF_INET;
  dest_addr.sin_port = htons(config_->data_port);
  inet_pton(AF_INET, config_->multicast_ip.c_str(), &dest_addr.sin_addr);

  const std::vector<uint8_t> too_short(7, 0x11);
  const std::vector<uint8_t> just_enough(8, 0x22);
  sendto(
    sockfd, too_short.data(), too_short.size(), 0, reinterpret_cast<struct sockaddr *>(&dest_addr),
    sizeof(dest_addr));
  sendto(
    sockfd, just_enough.data(), just_enough.size(), 0,
    reinterpret_cast<struct sockaddr *>(&dest_addr), sizeof(dest_addr));
  close(sockfd);

  for (int i = 0; i < 40 && received == 0; ++i) std::this_thread::sleep_for(25ms);
  EXPECT_EQ(received, 1);
  EXPECT_TRUE(has_error(logger_->errors(), "Unrecognized packet. Too short"));
}

TEST_F(TestArs548HwInterfacePayloads, SensorMountingPayloadAndLimits)
{
  auto & hw = *hw_interface_;
  // Each limit is inclusive; each violation is rejected without sending anything
  // The limits are compared as doubles, so the float nearest to pi (which is slightly larger than
  // pi) is already rejected; the largest accepted floats are the ones just below.
  const float pi = std::nextafterf(static_cast<float>(M_PI), 0.f);
  const float half_pi = std::nextafterf(static_cast<float>(M_PI_2), 0.f);
  EXPECT_EQ(
    hw.set_sensor_mounting(0, 0, 1, static_cast<float>(M_PI), 0, 0),
    nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw.set_sensor_mounting(-100.1f, 0, 1, 0, 0, 0), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw.set_sensor_mounting(0, 100.1f, 1, 0, 0, 0), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw.set_sensor_mounting(0, -100.1f, 1, 0, 0, 0), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw.set_sensor_mounting(0, 0, 0.0f, 0, 0, 0), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw.set_sensor_mounting(0, 0, 10.1f, 0, 0, 0), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw.set_sensor_mounting(0, 0, 1, -3.15f, 0, 0), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw.set_sensor_mounting(0, 0, 1, 3.15f, 0, 0), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw.set_sensor_mounting(0, 0, 1, 0, -1.58f, 0), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw.set_sensor_mounting(0, 0, 1, 0, 1.58f, 0), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_TRUE(has_error(logger_->errors(), "Invalid SetSensorMounting values"));
  EXPECT_TRUE(mock_sensor_->get_received_packets().empty());

  EXPECT_EQ(hw.set_sensor_mounting(-100.f, 100.f, 10.f, -pi, half_pi, 1), nebula::Status::OK);
  EXPECT_EQ(hw.set_sensor_mounting(100.f, -100.f, 0.01f, pi, -half_pi, 0), nebula::Status::OK);
  EXPECT_EQ(hw.set_sensor_mounting(1.5f, -2.5f, 0.75f, 0.5f, -0.25f, 1), nebula::Status::OK);

  const auto packets = wait_for(3);
  ASSERT_EQ(packets.size(), 3u);
  const auto p = parse<ars::ConfigurationPacket>(packets[2]);
  EXPECT_EQ(p.header.service_id.value(), 0);
  EXPECT_EQ(p.header.method_id.value(), 390);
  EXPECT_EQ(p.header.length.value(), 56u);
  EXPECT_FLOAT_EQ(p.configuration.longitudinal.value(), 1.5f);
  EXPECT_FLOAT_EQ(p.configuration.lateral.value(), -2.5f);
  EXPECT_FLOAT_EQ(p.configuration.vertical.value(), 0.75f);
  EXPECT_FLOAT_EQ(p.configuration.yaw.value(), 0.5f);
  EXPECT_FLOAT_EQ(p.configuration.pitch.value(), -0.25f);
  EXPECT_EQ(p.configuration.plug_orientation, 1);
  EXPECT_EQ(p.new_sensor_mounting, 1);
  EXPECT_EQ(p.new_vehicle_parameters, 0);
  EXPECT_EQ(p.new_radar_parameters, 0);
  EXPECT_EQ(p.new_network_configuration, 0);
}

TEST_F(TestArs548HwInterfacePayloads, VehicleParametersPayloadAndLimits)
{
  auto & hw = *hw_interface_;
  EXPECT_EQ(hw.set_vehicle_parameters(0.009f, 1, 1, 1), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw.set_vehicle_parameters(1, 0.009f, 1, 1), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw.set_vehicle_parameters(1, 100.1f, 1, 1), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw.set_vehicle_parameters(1, 1, 0.009f, 1), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw.set_vehicle_parameters(1, 1, 100.1f, 1), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw.set_vehicle_parameters(1, 1, 1, 0.009f), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw.set_vehicle_parameters(1, 1, 1, 100.1f), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_TRUE(has_error(logger_->errors(), "Invalid SetVehicleParameters values"));
  EXPECT_TRUE(mock_sensor_->get_received_packets().empty());

  EXPECT_EQ(hw.set_vehicle_parameters(100.f, 100.f, 100.f, 100.f), nebula::Status::OK);
  // The lower limit is inclusive for every value
  EXPECT_EQ(hw.set_vehicle_parameters(0.01f, 1, 1, 1), nebula::Status::OK);
  EXPECT_EQ(hw.set_vehicle_parameters(1, 0.01f, 1, 1), nebula::Status::OK);
  EXPECT_EQ(hw.set_vehicle_parameters(1, 1, 0.01f, 1), nebula::Status::OK);
  EXPECT_EQ(hw.set_vehicle_parameters(1, 1, 1, 0.01f), nebula::Status::OK);
  EXPECT_EQ(hw.set_vehicle_parameters(4.5f, 2.0f, 1.5f, 3.0f), nebula::Status::OK);

  const auto packets = wait_for(6);
  ASSERT_EQ(packets.size(), 6u);
  const auto p = parse<ars::ConfigurationPacket>(packets[5]);
  EXPECT_EQ(p.header.method_id.value(), 390);
  EXPECT_FLOAT_EQ(p.configuration.length.value(), 4.5f);
  EXPECT_FLOAT_EQ(p.configuration.width.value(), 2.0f);
  EXPECT_FLOAT_EQ(p.configuration.height.value(), 1.5f);
  EXPECT_FLOAT_EQ(p.configuration.wheelbase.value(), 3.0f);
  EXPECT_EQ(p.new_vehicle_parameters, 1);
  EXPECT_EQ(p.new_sensor_mounting, 0);
}

TEST_F(TestArs548HwInterfacePayloads, RadarParametersPayloadAndLimits)
{
  auto & hw = *hw_interface_;
  EXPECT_EQ(hw.set_radar_parameters(92, 0, 50, 10, 1, 0), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw.set_radar_parameters(1515, 0, 50, 10, 1, 0), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_TRUE(has_error(logger_->errors(), "Invalid maximum_distance value"));
  EXPECT_EQ(hw.set_radar_parameters(300, 0, 49, 10, 1, 0), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw.set_radar_parameters(300, 0, 101, 10, 1, 0), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_TRUE(has_error(logger_->errors(), "Invalid cycle_time_ms value"));
  // time slot: at least 10 ms, below the cycle time, at most 90 ms
  EXPECT_EQ(hw.set_radar_parameters(300, 0, 50, 9, 1, 0), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw.set_radar_parameters(300, 0, 50, 50, 1, 0), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw.set_radar_parameters(300, 0, 100, 91, 1, 0), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_TRUE(has_error(logger_->errors(), "Invalid time_slot_ms value"));
  EXPECT_TRUE(mock_sensor_->get_received_packets().empty());

  EXPECT_EQ(hw.set_radar_parameters(93, 0, 50, 49, 1, 0), nebula::Status::OK);
  EXPECT_EQ(hw.set_radar_parameters(1514, 2, 100, 90, 2, 1), nebula::Status::OK);

  const auto packets = wait_for(2);
  ASSERT_EQ(packets.size(), 2u);
  const auto p = parse<ars::ConfigurationPacket>(packets[1]);
  EXPECT_EQ(p.configuration.maximum_distance.value(), 1514);
  EXPECT_EQ(p.configuration.frequency_slot, 2);
  EXPECT_EQ(p.configuration.cycle_time, 100);
  EXPECT_EQ(p.configuration.time_slot, 90);
  EXPECT_EQ(p.configuration.hcc, 2);
  EXPECT_EQ(p.configuration.powersave_standstill, 1);
  EXPECT_EQ(p.new_radar_parameters, 1);
  EXPECT_EQ(p.new_sensor_mounting, 0);
}

TEST_F(TestArs548HwInterfacePayloads, SensorIpPayload)
{
  EXPECT_EQ(hw_interface_->set_sensor_ip_address("192.168.2.5"), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_sensor_ip_address("300.1.1.1"), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_TRUE(has_error(logger_->errors(), "Setting invalid IP=300.1.1.1"));

  const auto packets = wait_for(1);
  ASSERT_EQ(packets.size(), 1u);
  const auto p = parse<ars::ConfigurationPacket>(packets[0]);
  EXPECT_EQ(p.configuration.sensor_ip_address00, 192);
  EXPECT_EQ(p.configuration.sensor_ip_address01, 168);
  EXPECT_EQ(p.configuration.sensor_ip_address02, 2);
  EXPECT_EQ(p.configuration.sensor_ip_address03, 5);
  // The second interface keeps its fixed link-local address
  EXPECT_EQ(p.configuration.sensor_ip_address10, 169);
  EXPECT_EQ(p.configuration.sensor_ip_address11, 254);
  EXPECT_EQ(p.configuration.sensor_ip_address12, 116);
  EXPECT_EQ(p.configuration.sensor_ip_address13, 113);
  EXPECT_EQ(p.new_network_configuration, 1);
  EXPECT_EQ(p.new_sensor_mounting, 0);
}

TEST_F(TestArs548HwInterfacePayloads, VehicleDynamicsPayloads)
{
  auto & hw = *hw_interface_;
  // Boundaries are inclusive
  EXPECT_EQ(hw.set_acceleration_lateral_cog(-65.f), nebula::Status::OK);
  EXPECT_EQ(hw.set_acceleration_lateral_cog(65.f), nebula::Status::OK);
  EXPECT_EQ(hw.set_acceleration_lateral_cog(-65.1f), nebula::Status::ERROR_1);
  EXPECT_EQ(hw.set_acceleration_longitudinal_cog(65.f), nebula::Status::OK);
  EXPECT_EQ(hw.set_acceleration_longitudinal_cog(65.1f), nebula::Status::ERROR_1);
  EXPECT_EQ(hw.set_characteristic_speed(255.f), nebula::Status::OK);
  EXPECT_EQ(hw.set_characteristic_speed(255.1f), nebula::Status::ERROR_1);
  EXPECT_EQ(hw.set_steering_angle_front_axle(-90.f), nebula::Status::OK);
  EXPECT_EQ(hw.set_steering_angle_front_axle(-90.1f), nebula::Status::ERROR_1);
  EXPECT_EQ(hw.set_velocity_vehicle(350.f), nebula::Status::OK);
  EXPECT_EQ(hw.set_velocity_vehicle(-0.1f), nebula::Status::ERROR_1);
  EXPECT_EQ(hw.set_yaw_rate(std::nextafterf(163.83f, 0.f)), nebula::Status::OK);
  EXPECT_EQ(hw.set_yaw_rate(163.9f), nebula::Status::ERROR_1);
  EXPECT_TRUE(has_error(logger_->errors(), "Invalid lateral_acceleration value"));
  EXPECT_TRUE(has_error(logger_->errors(), "Invalid longitudinal_acceleration value"));
  EXPECT_TRUE(has_error(logger_->errors(), "Invalid characteristic_speed value"));
  EXPECT_TRUE(has_error(logger_->errors(), "Invalid angle_rad value"));
  EXPECT_TRUE(has_error(logger_->errors(), "Invalid velocity value"));
  EXPECT_TRUE(has_error(logger_->errors(), "Invalid yaw rate value"));

  const auto packets = wait_for(7);
  ASSERT_EQ(packets.size(), 7u);

  const auto lat = parse<ars::AccelerationLateralCoGPacket>(packets[1]);
  EXPECT_EQ(lat.header.method_id.value(), 321);
  EXPECT_EQ(lat.header.length.value(), 32u);
  EXPECT_FLOAT_EQ(lat.acceleration_lateral.value(), 65.f);

  const auto lon = parse<ars::AccelerationLongitudinalCoGPacket>(packets[2]);
  EXPECT_EQ(lon.header.method_id.value(), 322);
  EXPECT_EQ(lon.header.length.value(), 32u);
  EXPECT_FLOAT_EQ(lon.acceleration_lateral.value(), 65.f);

  const auto speed = parse<ars::CharacteristicSpeedPacket>(packets[3]);
  EXPECT_EQ(speed.header.method_id.value(), 328);
  EXPECT_EQ(speed.header.length.value(), 11u);
  EXPECT_EQ(speed.characteristic_speed, 255);

  const auto steering = parse<ars::SteeringAngleFrontAxlePacket>(packets[4]);
  EXPECT_EQ(steering.header.method_id.value(), 327);
  EXPECT_FLOAT_EQ(steering.steering_angle_front_axle.value(), -90.f);

  const auto velocity = parse<ars::VelocityVehiclePacket>(packets[5]);
  EXPECT_EQ(velocity.header.method_id.value(), 323);
  EXPECT_EQ(velocity.header.length.value(), 28u);
  EXPECT_FLOAT_EQ(velocity.velocity_vehicle.value(), 350.f);

  const auto yaw = parse<ars::YawRatePacket>(packets[6]);
  EXPECT_EQ(yaw.header.method_id.value(), 326);
  EXPECT_FLOAT_EQ(yaw.yaw_rate.value(), 163.83f);
}

TEST_F(TestArs548HwInterfacePayloads, DrivingDirectionIsReducedToItsSign)
{
  EXPECT_EQ(hw_interface_->set_driving_direction(0), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_driving_direction(5), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_driving_direction(-7), nebula::Status::OK);

  const auto packets = wait_for(3);
  ASSERT_EQ(packets.size(), 3u);
  const uint8_t expected[3] = {0, 1, 2};  // standstill, forward, backwards
  for (int i = 0; i < 3; ++i) {
    const auto p = parse<ars::DrivingDirectionPacket>(packets[i]);
    EXPECT_EQ(p.header.method_id.value(), 325);
    EXPECT_EQ(p.header.length.value(), 22u);
    EXPECT_EQ(p.driving_direction, expected[i]);
  }
}

int main(int argc, char * argv[])
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
