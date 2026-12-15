// Copyright 2026 TIER IV, Inc.

#include "nebula_hesai_hw_interfaces/hesai_hw_interface.hpp"

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstring>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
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

class MockHesaiSensor
{
public:
  MockHesaiSensor()
  {
    // Start TCP command server (PTC)
    tcp_fd_ = socket(AF_INET, SOCK_STREAM, 0);
    int opt = 1;
    setsockopt(tcp_fd_, SOL_SOCKET, SO_REUSEADDR | SO_REUSEPORT, &opt, sizeof(opt));

    sockaddr_in tcp_addr{};
    tcp_addr.sin_family = AF_INET;
    tcp_addr.sin_addr.s_addr = inet_addr("127.0.0.1");
    tcp_addr.sin_port = 0;  // random port

    bind(tcp_fd_, (struct sockaddr *)&tcp_addr, sizeof(tcp_addr));
    socklen_t tcp_len = sizeof(tcp_addr);
    getsockname(tcp_fd_, (struct sockaddr *)&tcp_addr, &tcp_len);
    tcp_port_ = ntohs(tcp_addr.sin_port);
    listen(tcp_fd_, 3);

    // Start HTTP server
    http_fd_ = socket(AF_INET, SOCK_STREAM, 0);
    setsockopt(http_fd_, SOL_SOCKET, SO_REUSEADDR | SO_REUSEPORT, &opt, sizeof(opt));

    sockaddr_in http_addr{};
    http_addr.sin_family = AF_INET;
    http_addr.sin_addr.s_addr = inet_addr("127.0.0.1");
    http_addr.sin_port = 0;  // random port

    bind(http_fd_, (struct sockaddr *)&http_addr, sizeof(http_addr));
    socklen_t http_len = sizeof(http_addr);
    getsockname(http_fd_, (struct sockaddr *)&http_addr, &http_len);
    http_port_ = ntohs(http_addr.sin_port);
    listen(http_fd_, 3);

    running_ = true;

    tcp_thread_ = std::thread([this]() {
      while (running_) {
        fd_set readfds;
        FD_ZERO(&readfds);
        FD_SET(tcp_fd_, &readfds);

        timeval tv{0, 50000};
        int ret = select(tcp_fd_ + 1, &readfds, nullptr, nullptr, &tv);
        if (ret > 0 && FD_ISSET(tcp_fd_, &readfds)) {
          int client = accept(tcp_fd_, nullptr, nullptr);
          if (client >= 0) {
            handle_tcp_client(client);
            close(client);
          }
        }
      }
    });

    http_thread_ = std::thread([this]() {
      while (running_) {
        fd_set readfds;
        FD_ZERO(&readfds);
        FD_SET(http_fd_, &readfds);

        timeval tv{0, 50000};
        int ret = select(http_fd_ + 1, &readfds, nullptr, nullptr, &tv);
        if (ret > 0 && FD_ISSET(http_fd_, &readfds)) {
          int client = accept(http_fd_, nullptr, nullptr);
          if (client >= 0) {
            handle_http_client(client);
            close(client);
          }
        }
      }
    });
  }

  ~MockHesaiSensor()
  {
    running_ = false;
    if (tcp_thread_.joinable()) tcp_thread_.join();
    if (http_thread_.joinable()) http_thread_.join();
    if (tcp_fd_ != -1) close(tcp_fd_);
    if (http_fd_ != -1) close(http_fd_);
  }

  uint16_t get_tcp_port() const { return tcp_port_; }
  uint16_t get_http_port() const { return http_port_; }

private:
  void handle_tcp_client(int client)
  {
    while (running_) {
      fd_set readfds;
      FD_ZERO(&readfds);
      FD_SET(client, &readfds);
      timeval tv{0, 50000};
      if (select(client + 1, &readfds, nullptr, nullptr, &tv) <= 0) {
        continue;
      }

      std::vector<uint8_t> header(8);
      if (read(client, header.data(), 8) != 8) break;

      uint8_t command_id = header[2];
      uint32_t payload_len = (header[4] << 24) | (header[5] << 16) | (header[6] << 8) | header[7];

      std::vector<uint8_t> payload(payload_len);
      if (payload_len > 0) {
        if (read(client, payload.data(), payload_len) != payload_len) break;
      }

      // Generate Response
      std::vector<uint8_t> response_payload;
      uint8_t ptc_error = nebula::drivers::g_ptc_error_code_no_error;

      if (command_id == nebula::drivers::g_ptc_command_get_lidar_calibration) {
        std::string calib = "mock_calibration_data";
        response_payload.assign(calib.begin(), calib.end());
      } else if (command_id == nebula::drivers::g_ptc_command_set_spin_rate) {
        // Just return OK, no payload
      } else if (command_id == nebula::drivers::g_ptc_command_get_inventory_info) {
        response_payload.resize(2048, 0);
      } else if (command_id == nebula::drivers::g_ptc_command_get_config_info) {
        response_payload.resize(2048, 0);
      } else if (command_id == nebula::drivers::g_ptc_command_get_lidar_status) {
        response_payload.resize(2048, 0);
      } else if (
        command_id == nebula::drivers::g_ptc_command_get_ptp_config ||
        command_id == nebula::drivers::g_ptc_command_ptp_diagnostics ||
        command_id == nebula::drivers::g_ptc_command_lidar_monitor) {
        response_payload.resize(4096, 0);  // Big enough for any struct parsing
      } else if (command_id == nebula::drivers::g_ptc_command_get_lidar_range) {
        response_payload.resize(5, 0);  // 0 method + 4 bytes
      } else if (
        command_id == nebula::drivers::g_ptp_command_get_ptp_lock_offset ||
        command_id == nebula::drivers::g_ptc_command_get_high_resolution_mode ||
        command_id == nebula::drivers::g_ptc_command_get_up_close_blockage_detection) {
        response_payload.resize(1, 0);
      } else if (command_id == nebula::drivers::g_ptc_command_set_ptp_config) {
        // OK
      }

      uint32_t resp_payload_len = response_payload.size();
      std::vector<uint8_t> response(8 + resp_payload_len);
      response[0] = nebula::drivers::g_ptc_command_header_high;
      response[1] = nebula::drivers::g_ptc_command_header_low;
      response[2] = command_id;
      response[3] = ptc_error;
      response[4] = (resp_payload_len >> 24) & 0xff;
      response[5] = (resp_payload_len >> 16) & 0xff;
      response[6] = (resp_payload_len >> 8) & 0xff;
      response[7] = resp_payload_len & 0xff;

      if (resp_payload_len > 0) {
        std::copy(response_payload.begin(), response_payload.end(), response.begin() + 8);
      }

      send(client, response.data(), response.size(), 0);
    }
  }

  void handle_http_client(int client)
  {
    char buf[1024];
    if (read(client, buf, 1024) > 0) {
      std::string req(buf);
      std::string resp = "HTTP/1.1 200 OK\r\nContent-Length: ";
      std::string body = "{}";

      if (req.find("GET") == 0) {
        body = "{\"system\":{\"uptime\":100}, \"ptp\":{\"status\":\"locked\"}}";
      } else if (req.find("POST") == 0) {
        body = "{\"status\": \"success\"}";
      }

      resp += std::to_string(body.length()) + "\r\n\r\n" + body;
      send(client, resp.c_str(), resp.length(), 0);
    }
  }

  int tcp_fd_;
  int http_fd_;
  uint16_t tcp_port_;
  uint16_t http_port_;
  std::atomic_bool running_;
  std::thread tcp_thread_;
  std::thread http_thread_;
};

class MockHesaiCalibration : public nebula::drivers::HesaiCalibrationConfigurationBase
{
public:
  nebula::Status load_from_bytes(const std::vector<uint8_t> &) override
  {
    return nebula::Status::OK;
  }
  nebula::Status load_from_file(const std::string &) override { return nebula::Status::OK; }
  nebula::Status save_to_file_from_bytes(const std::string &, const std::vector<uint8_t> &) override
  {
    return nebula::Status::OK;
  }
  [[nodiscard]] std::tuple<float, float> get_fov_padding() const override { return {0.0f, 360.0f}; }
};

class TestHesaiHwInterface : public ::testing::Test
{
protected:
  void SetUp() override
  {
    logger_ = std::make_shared<DummyLogger>();
    hw_interface_ = std::make_shared<nebula::drivers::HesaiHwInterface>(logger_);
    mock_sensor_ = std::make_unique<MockHesaiSensor>();

    auto config = std::make_shared<nebula::drivers::HesaiSensorConfiguration>();
    config->sensor_model = nebula::drivers::SensorModel::HESAI_PANDARAT128;
    config->sensor_ip = "127.0.0.1";
    config->host_ip = "127.0.0.1";
    config->data_port = 2368;
    config->udp_socket_receive_buffer_size_bytes = 1024 * 1024;
    config->ptp_profile = nebula::drivers::PtpProfile::IEEE_802_1AS_AUTO;

    hw_interface_->set_sensor_configuration(config);
    hw_interface_->set_target_model(config->sensor_model);

    hw_interface_->set_target_ports(mock_sensor_->get_tcp_port(), mock_sensor_->get_http_port());
  }

  void TearDown() override
  {
    hw_interface_->finalize_tcp_socket();
    mock_sensor_.reset();
  }

  std::shared_ptr<DummyLogger> logger_;
  std::unique_ptr<MockHesaiSensor> mock_sensor_;
  std::shared_ptr<nebula::drivers::HesaiHwInterface> hw_interface_;
};

TEST_F(TestHesaiHwInterface, TestInitializeFinalize)
{
  EXPECT_EQ(hw_interface_->initialize_tcp_socket(), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->finalize_tcp_socket(), nebula::Status::OK);
}

TEST_F(TestHesaiHwInterface, TestReceivePTCCommands)
{
  EXPECT_EQ(hw_interface_->initialize_tcp_socket(), nebula::Status::OK);

  // Test set spin rate
  EXPECT_EQ(hw_interface_->set_spin_rate(600), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_sync_angle(10, 20), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_trigger_method(1), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_standby_mode(1), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_return_mode(1), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_destination_ip(192, 168, 1, 100, 2368, 10110), nebula::Status::OK);
  EXPECT_EQ(
    hw_interface_->set_control_port(192, 168, 1, 100, 255, 255, 255, 0, 192, 168, 1, 1, 0, 0),
    nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_high_resolution_mode(true), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_up_close_blockage_detection(true), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_clock_source(1), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_ptp_lock_offset(1), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->send_reset(), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_rot_dir(1), nebula::Status::OK);

  EXPECT_EQ(hw_interface_->get_lidar_calibration_string(), "mock_calibration_data");
  EXPECT_NE(hw_interface_->get_inventory(), nullptr);
  // Wait for transactions
  std::this_thread::sleep_for(200ms);
}

TEST_F(TestHesaiHwInterface, TestXT32Commands)
{
  auto config = std::make_shared<nebula::drivers::HesaiSensorConfiguration>();
  config->sensor_model = nebula::drivers::SensorModel::HESAI_PANDARXT32;  // Not AT128!
  config->sensor_ip = "127.0.0.1";
  config->host_ip = "127.0.0.1";
  config->data_port = 2368;
  config->udp_socket_receive_buffer_size_bytes = 1024 * 1024;

  hw_interface_->set_sensor_configuration(config);
  hw_interface_->set_target_model(config->sensor_model);
  EXPECT_EQ(hw_interface_->initialize_tcp_socket(), nebula::Status::OK);

  EXPECT_EQ(hw_interface_->set_lidar_range(0, {0x00, 0x01, 0x00, 0x01}), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_lidar_range(40, 320), nebula::Status::OK);
  EXPECT_NO_THROW(hw_interface_->get_lidar_range());

  // Also verify XT32 parsing uses different code blocks
  EXPECT_NE(hw_interface_->get_inventory(), nullptr);
  EXPECT_NE(hw_interface_->get_config(), nullptr);
  EXPECT_NE(hw_interface_->get_lidar_status(), nullptr);
  EXPECT_NO_THROW(hw_interface_->get_lidar_monitor());
}

TEST_F(TestHesaiHwInterface, TestAT128PCommands)
{
  auto config = std::make_shared<nebula::drivers::HesaiSensorConfiguration>();
  config->sensor_model = nebula::drivers::SensorModel::HESAI_AT128P;
  config->sensor_ip = "127.0.0.1";
  config->host_ip = "127.0.0.1";
  config->data_port = 2368;
  config->udp_socket_receive_buffer_size_bytes = 1024 * 1024;

  hw_interface_->set_sensor_configuration(config);
  hw_interface_->set_target_model(config->sensor_model);
  EXPECT_EQ(hw_interface_->initialize_tcp_socket(), nebula::Status::OK);

  // The AT128P rejects the lidar range commands, like the AT128
  EXPECT_EQ(hw_interface_->set_lidar_range(40, 320), nebula::Status::SENSOR_CONFIG_ERROR);
  EXPECT_THROW(hw_interface_->get_lidar_range(), std::runtime_error);

  auto inventory = hw_interface_->get_inventory();
  ASSERT_NE(inventory, nullptr);
  EXPECT_EQ(inventory->model_number(), nebula::HesaiInventory_AT128P::g_model_number);
  EXPECT_NE(hw_interface_->get_config(), nullptr);
  EXPECT_NE(hw_interface_->get_lidar_status(), nullptr);

  // Unlike the AT128, the AT128P answers lidar monitor requests via PTC
  EXPECT_FALSE(hw_interface_->use_http_get_lidar_monitor());
  EXPECT_NO_THROW(hw_interface_->get_lidar_monitor());
}

TEST(TestHesaiInventoryAT128P, ParsesPartNumberLayout)
{
  using nebula::HesaiInventory_AT128P;
  // Size of the AT128P inventory response
  static_assert(sizeof(HesaiInventory_AT128P::Internal) == 216);

  HesaiInventory_AT128P::Internal raw{};
  const std::string sn = "AT128P-TEST-SN-01";
  const std::string pn = "AT128P-TEST-PN";
  const std::string date = "2000-01-01";
  const std::string sw_ver = "1.2.3";
  std::copy(sn.begin(), sn.end(), raw.sn);
  std::copy(pn.begin(), pn.end(), raw.pn);
  std::copy(date.begin(), date.end(), raw.date_of_manufacture);
  std::copy(sw_ver.begin(), sw_ver.end(), raw.sw_ver);
  raw.product_model = 0;  // the AT128P reports 0 here
  raw.num_of_lines = 128;

  HesaiInventory_AT128P inventory(raw);
  EXPECT_EQ(inventory.model_number(), HesaiInventory_AT128P::g_model_number);

  auto json = inventory.to_json();
  EXPECT_EQ(json["sn"], sn);
  EXPECT_EQ(json["date_of_manufacture"], date);
  EXPECT_EQ(json["sw_ver"], sw_ver);
  EXPECT_EQ(json["pn"], pn);
  EXPECT_EQ(json["num_of_lines"], 128);
}

TEST_F(TestHesaiHwInterface, TestHTTPMethods)
{
  EXPECT_EQ(hw_interface_->initialize_tcp_socket(), nebula::Status::OK);

  // set_spin_speed_async_http is a Hesai AT128 / new style HTTP command
  EXPECT_EQ(hw_interface_->set_spin_speed_async_http(600), nebula::HesaiStatus::OK);
  EXPECT_EQ(hw_interface_->set_ptp_config_sync_http(1, 0, 0, 1, 1, 0), nebula::HesaiStatus::OK);
  EXPECT_EQ(hw_interface_->set_sync_angle_sync_http(1, 90), nebula::HesaiStatus::OK);

  // get_lidar_monitor_async_http
  std::atomic_bool callback_triggered{false};
  hw_interface_->get_lidar_monitor_async_http([&](const std::string & response) {
    callback_triggered = true;
    EXPECT_TRUE(response.find("uptime") != std::string::npos);
  });

  for (int i = 0; i < 20; ++i) {
    if (callback_triggered) break;
    std::this_thread::sleep_for(50ms);
  }
  EXPECT_TRUE(callback_triggered);
}

TEST_F(TestHesaiHwInterface, TestSetPtpConfig)
{
  EXPECT_EQ(hw_interface_->initialize_tcp_socket(), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_ptp_config(1, 0, 0, 0, 1, 1, 0), nebula::Status::OK);
}

TEST_F(TestHesaiHwInterface, TestAllRemainingCommands)
{
  EXPECT_EQ(hw_interface_->initialize_tcp_socket(), nebula::Status::OK);

  // Test various setters
  EXPECT_NE(hw_interface_->get_lidar_calibration_string(), "");
  EXPECT_EQ(hw_interface_->set_spin_rate(1200), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_return_mode(2), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_up_close_blockage_detection(false), nebula::Status::OK);

  // Read struct diagnostics
  EXPECT_NE(hw_interface_->get_inventory(), nullptr);
  EXPECT_NE(hw_interface_->get_config(), nullptr);
  EXPECT_NE(hw_interface_->get_lidar_status(), nullptr);
  EXPECT_NE(hw_interface_->get_ptp_config(), nullptr);

  hw_interface_->get_ptp_diag_status();
  hw_interface_->get_ptp_diag_port();
  hw_interface_->get_ptp_diag_time();
  hw_interface_->get_ptp_diag_grandmaster();
  EXPECT_THROW(hw_interface_->get_lidar_monitor(), std::runtime_error);

  // Test failure paths (socket closed mid-operation)
  mock_sensor_.reset();
  EXPECT_THROW(hw_interface_->set_spin_rate(600), std::runtime_error);
  EXPECT_THROW(hw_interface_->get_inventory(), std::runtime_error);
  EXPECT_THROW(hw_interface_->get_config(), std::runtime_error);
  EXPECT_THROW(hw_interface_->get_lidar_status(), std::runtime_error);
}

TEST_F(TestHesaiHwInterface, TestCheckAndSetConfig)
{
  auto config = std::make_shared<nebula::drivers::HesaiSensorConfiguration>();
  config->sensor_model = nebula::drivers::SensorModel::HESAI_PANDARXT32;
  config->sensor_ip = "127.0.0.1";
  config->host_ip = "127.0.0.1";
  config->data_port = 2368;
  config->ptp_profile = nebula::drivers::PtpProfile::IEEE_802_1AS_AUTO;
  config->return_mode = nebula::drivers::ReturnMode::DUAL_ONLY;
  config->rotation_speed = 600;
  config->sync_angle = 180;

  hw_interface_->set_sensor_configuration(config);
  hw_interface_->set_target_model(config->sensor_model);
  EXPECT_EQ(hw_interface_->initialize_tcp_socket(), nebula::Status::OK);

  EXPECT_EQ(hw_interface_->check_and_set_config(), nebula::HesaiStatus::OK);
}

TEST_F(TestHesaiHwInterface, TestCheckAndSetConfigHTTP)
{
  // AT128 calls HTTP APIs in check_and_set_config
  auto config = std::make_shared<nebula::drivers::HesaiSensorConfiguration>();
  config->sensor_model = nebula::drivers::SensorModel::HESAI_PANDARAT128;
  config->sensor_ip = "127.0.0.1";
  config->host_ip = "127.0.0.1";
  config->data_port = 2368;
  config->ptp_profile = nebula::drivers::PtpProfile::IEEE_802_1AS_AUTO;
  config->return_mode = nebula::drivers::ReturnMode::DUAL_ONLY;
  config->rotation_speed = 600;
  config->sync_angle = 180;

  hw_interface_->set_sensor_configuration(config);
  hw_interface_->set_target_model(config->sensor_model);
  EXPECT_EQ(hw_interface_->initialize_tcp_socket(), nebula::Status::OK);

  EXPECT_EQ(hw_interface_->check_and_set_config(), nebula::HesaiStatus::OK);
}

TEST_F(TestHesaiHwInterface, TestCheckAndSetLidarRange)
{
  auto config = std::make_shared<nebula::drivers::HesaiSensorConfiguration>();
  config->sensor_model =
    nebula::drivers::SensorModel::HESAI_PANDARXT32;  // XT32 uses set_lidar_range
  config->sensor_ip = "127.0.0.1";
  config->host_ip = "127.0.0.1";
  config->data_port = 2368;
  hw_interface_->set_sensor_configuration(config);
  hw_interface_->set_target_model(config->sensor_model);
  EXPECT_EQ(hw_interface_->initialize_tcp_socket(), nebula::Status::OK);

  MockHesaiCalibration calib;
  // This will call the getter, calculate FoV, and then call set_lidar_range
  EXPECT_EQ(hw_interface_->check_and_set_lidar_range(calib), nebula::Status::OK);
}

// ---------------------------------------------------------------------------------------------
// Scripted sensor: a PTC (TCP) and HTTP server whose responses are controlled by the test, which
// also records all requests. Used to check the exact bytes sent and the handling of faulty
// responses.
// ---------------------------------------------------------------------------------------------

namespace
{
using nebula::HesaiStatus;
using nebula::Status;
using nebula::drivers::HesaiHwInterface;
using nebula::drivers::HesaiSensorConfiguration;
using nebula::drivers::ReturnMode;
using nebula::drivers::SensorModel;
using Bytes = std::vector<uint8_t>;
using namespace nebula::drivers;  // NOLINT(build/namespaces)
using namespace nebula;           // NOLINT(build/namespaces)

struct PtcRequest
{
  Bytes header;
  uint8_t command{};
  Bytes payload;
};

Bytes ptc_reply(uint8_t command, uint8_t error, const Bytes & payload)
{
  const auto len = static_cast<uint32_t>(payload.size());
  Bytes out = {
    g_ptc_command_header_high,
    g_ptc_command_header_low,
    command,
    error,
    static_cast<uint8_t>(len >> 24),
    static_cast<uint8_t>(len >> 16),
    static_cast<uint8_t>(len >> 8),
    static_cast<uint8_t>(len)};
  // Not `insert`: GCC 11 reports an over-read of the empty payload with -Werror
  for (const uint8_t byte : payload) {
    out.push_back(byte);
  }
  return out;
}

template <typename T>
Bytes to_bytes(const T & value)
{
  Bytes out(sizeof(T));
  std::memcpy(out.data(), &value, sizeof(T));
  return out;
}

class RecordingLogger : public nebula::drivers::loggers::Logger
{
public:
  void debug(const std::string & m) override { add("D", m); }
  void info(const std::string & m) override { add("I", m); }
  void warn(const std::string & m) override { add("W", m); }
  void error(const std::string & m) override { add("E", m); }
  std::shared_ptr<nebula::drivers::loggers::Logger> child(const std::string &) override
  {
    return std::make_shared<DummyLogger>();
  }

  bool contains(const std::string & level, const std::string & needle)
  {
    std::lock_guard lock(mutex_);
    for (const auto & [l, m] : messages_) {
      if (l == level && m.find(needle) != std::string::npos) return true;
    }
    return false;
  }

private:
  void add(const std::string & level, const std::string & m)
  {
    std::lock_guard lock(mutex_);
    messages_.emplace_back(level, m);
  }
  std::mutex mutex_;
  std::vector<std::pair<std::string, std::string>> messages_;
};

class ScriptedSensor
{
public:
  /// Returns the raw bytes to send back; an empty vector sends nothing (the client times out);
  /// nullopt closes the connection.
  using PtcHandler = std::function<std::optional<Bytes>(const PtcRequest &)>;
  using HttpHandler = std::function<std::optional<std::string>(const std::string &)>;

  ScriptedSensor()
  {
    tcp_fd_ = listen_on_ephemeral_port(tcp_port_);
    http_fd_ = listen_on_ephemeral_port(http_port_);
    tcp_thread_ = std::thread([this]() { serve(tcp_fd_, true); });
    http_thread_ = std::thread([this]() { serve(http_fd_, false); });
  }

  ~ScriptedSensor()
  {
    running_ = false;
    tcp_thread_.join();
    http_thread_.join();
    close(tcp_fd_);
    close(http_fd_);
  }

  [[nodiscard]] uint16_t tcp_port() const { return tcp_port_; }
  [[nodiscard]] uint16_t http_port() const { return http_port_; }

  /// Fixed response payload per PTC command (default: empty payload, no error)
  void set_payload(uint8_t command, const Bytes & payload)
  {
    std::lock_guard lock(mutex_);
    payloads_[command] = payload;
  }

  /// Handler that replaces the default behaviour of answering with the configured payloads
  void set_ptc_handler(PtcHandler handler)
  {
    std::lock_guard lock(mutex_);
    ptc_handler_ = std::move(handler);
  }

  void set_http_handler(HttpHandler handler)
  {
    std::lock_guard lock(mutex_);
    http_handler_ = std::move(handler);
  }

  [[nodiscard]] std::vector<PtcRequest> ptc_requests()
  {
    std::lock_guard lock(mutex_);
    return ptc_requests_;
  }

  /// All PTC requests of the given command
  [[nodiscard]] std::vector<PtcRequest> ptc_requests(uint8_t command)
  {
    std::vector<PtcRequest> out;
    for (auto & r : ptc_requests()) {
      if (r.command == command) out.push_back(r);
    }
    return out;
  }

  [[nodiscard]] std::vector<std::string> http_requests()
  {
    std::lock_guard lock(mutex_);
    return http_requests_;
  }

  [[nodiscard]] int tcp_connections() const { return tcp_connections_; }

  void clear_requests()
  {
    std::lock_guard lock(mutex_);
    ptc_requests_.clear();
    http_requests_.clear();
  }

private:
  static int listen_on_ephemeral_port(uint16_t & port)
  {
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;
    if (bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
      throw std::runtime_error("bind failed");
    }
    socklen_t len = sizeof(addr);
    getsockname(fd, reinterpret_cast<sockaddr *>(&addr), &len);
    port = ntohs(addr.sin_port);
    listen(fd, 4);
    return fd;
  }

  /// Wait until `fd` is readable; false if the server is shutting down
  bool wait_readable(int fd)
  {
    while (running_) {
      pollfd pfd{fd, POLLIN, 0};
      int n = poll(&pfd, 1, 20);
      if (n > 0) return true;
    }
    return false;
  }

  bool read_exact(int fd, uint8_t * buf, size_t n)
  {
    size_t got = 0;
    while (got < n) {
      if (!wait_readable(fd)) return false;
      ssize_t r = read(fd, buf + got, n - got);
      if (r <= 0) return false;
      got += static_cast<size_t>(r);
    }
    return true;
  }

  void serve(int listen_fd, bool ptc)
  {
    while (running_) {
      if (!wait_readable(listen_fd)) return;
      int client = accept(listen_fd, nullptr, nullptr);
      if (client < 0) continue;
      if (ptc) {
        ++tcp_connections_;
        serve_ptc_client(client);
      } else {
        serve_http_client(client);
      }
      close(client);
    }
  }

  void serve_ptc_client(int client)
  {
    while (running_) {
      PtcRequest req;
      req.header.resize(8);
      if (!read_exact(client, req.header.data(), 8)) return;
      req.command = req.header[2];
      const uint32_t len =
        (req.header[4] << 24) | (req.header[5] << 16) | (req.header[6] << 8) | req.header[7];
      req.payload.resize(len);
      if (len > 0 && !read_exact(client, req.payload.data(), len)) return;

      PtcHandler handler;
      Bytes default_payload;
      {
        std::lock_guard lock(mutex_);
        ptc_requests_.push_back(req);
        handler = ptc_handler_;
        auto it = payloads_.find(req.command);
        if (it != payloads_.end()) default_payload = it->second;
      }

      std::optional<Bytes> reply;
      if (handler) {
        reply = handler(req);
      } else {
        reply = ptc_reply(req.command, 0, default_payload);
      }
      if (!reply) return;
      if (!reply->empty()) send(client, reply->data(), reply->size(), MSG_NOSIGNAL);
    }
  }

  void serve_http_client(int client)
  {
    if (!wait_readable(client)) return;
    char buf[2048];
    ssize_t n = read(client, buf, sizeof(buf));
    if (n <= 0) return;
    const std::string request(buf, static_cast<size_t>(n));

    HttpHandler handler;
    {
      std::lock_guard lock(mutex_);
      http_requests_.push_back(request);
      handler = http_handler_;
    }
    std::optional<std::string> reply =
      handler ? handler(request)
              : std::optional<std::string>("HTTP/1.1 200 OK\r\nContent-Length: 2\r\n\r\n{}");
    if (reply) send(client, reply->data(), reply->size(), MSG_NOSIGNAL);
  }

  int tcp_fd_{-1};
  int http_fd_{-1};
  uint16_t tcp_port_{0};
  uint16_t http_port_{0};
  std::atomic_bool running_{true};
  std::atomic_int tcp_connections_{0};
  std::thread tcp_thread_;
  std::thread http_thread_;

  std::mutex mutex_;
  std::map<uint8_t, Bytes> payloads_;
  PtcHandler ptc_handler_;
  HttpHandler http_handler_;
  std::vector<PtcRequest> ptc_requests_;
  std::vector<std::string> http_requests_;
};

std::shared_ptr<HesaiSensorConfiguration> make_config(SensorModel model)
{
  auto c = std::make_shared<HesaiSensorConfiguration>();
  c->sensor_model = model;
  c->sensor_ip = "127.0.0.1";
  c->host_ip = "192.168.1.10";
  c->multicast_ip = "";
  c->data_port = 2368;
  c->gnss_port = 10110;
  c->return_mode = ReturnMode::DUAL_LAST_STRONGEST;
  c->rotation_speed = 600;
  c->sync_angle = 180;
  c->cloud_min_angle = 0;
  c->cloud_max_angle = 360;
  c->ptp_profile = PtpProfile::IEEE_802_1AS_AUTO;
  c->ptp_domain = 0;
  c->ptp_transport_type = PtpTransportType::L2;
  c->ptp_switch_type = PtpSwitchType::TSN;
  c->ptp_lock_threshold = 50;
  c->hires_mode = false;
  c->udp_socket_receive_buffer_size_bytes = 1 << 20;
  return c;
}

/// Wire the interface to the scripted sensor. TCP is not connected yet.
std::shared_ptr<HesaiHwInterface> make_interface(
  const std::shared_ptr<RecordingLogger> & logger, const ScriptedSensor & sensor,
  const std::shared_ptr<HesaiSensorConfiguration> & config)
{
  auto hw = std::make_shared<HesaiHwInterface>(logger);
  hw->set_sensor_configuration(config);
  hw->set_target_model(config->sensor_model);
  hw->set_target_ports(sensor.tcp_port(), sensor.http_port());
  return hw;
}

/// Message of the std::runtime_error thrown by `f`, or "no exception"
template <typename F>
std::string runtime_error_of(F && f)
{
  try {
    f();
  } catch (const std::runtime_error & e) {
    return e.what();
  }
  return "no exception";
}

/// An unused local port: nothing listens there
uint16_t closed_port()
{
  int fd = socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr));
  socklen_t len = sizeof(addr);
  getsockname(fd, reinterpret_cast<sockaddr *>(&addr), &len);
  close(fd);
  return ntohs(addr.sin_port);
}

class ScriptedHwTest : public ::testing::Test
{
protected:
  void use(SensorModel model)
  {
    config_ = make_config(model);
    hw_ = make_interface(logger_, sensor_, config_);
  }

  void connect(SensorModel model)
  {
    use(model);
    ASSERT_EQ(hw_->initialize_tcp_socket(), Status::OK);
  }

  std::shared_ptr<RecordingLogger> logger_ = std::make_shared<RecordingLogger>();
  ScriptedSensor sensor_;
  std::shared_ptr<HesaiSensorConfiguration> config_;
  std::shared_ptr<HesaiHwInterface> hw_;
};

// ---- static helpers ------------------------------------------------------------------------

TEST(TestHesaiHwInterfaceStatic, ModelNumbers)
{
  EXPECT_EQ(HesaiHwInterface::nebula_model_to_hesai_model_no(SensorModel::HESAI_PANDAR40P), 0);
  EXPECT_EQ(HesaiHwInterface::nebula_model_to_hesai_model_no(SensorModel::HESAI_PANDAR64), 2);
  EXPECT_EQ(HesaiHwInterface::nebula_model_to_hesai_model_no(SensorModel::HESAI_PANDARQT64), 15);
  EXPECT_EQ(HesaiHwInterface::nebula_model_to_hesai_model_no(SensorModel::HESAI_PANDAR40M), 17);
  EXPECT_EQ(HesaiHwInterface::nebula_model_to_hesai_model_no(SensorModel::HESAI_PANDARXT32), 25);
  EXPECT_EQ(HesaiHwInterface::nebula_model_to_hesai_model_no(SensorModel::HESAI_PANDARXT16), 26);
  EXPECT_EQ(HesaiHwInterface::nebula_model_to_hesai_model_no(SensorModel::HESAI_PANDARQT128), 32);
  EXPECT_EQ(HesaiHwInterface::nebula_model_to_hesai_model_no(SensorModel::HESAI_PANDARXT32M), 38);
  EXPECT_EQ(HesaiHwInterface::nebula_model_to_hesai_model_no(SensorModel::HESAI_PANDAR128_E4X), 42);
  EXPECT_EQ(HesaiHwInterface::nebula_model_to_hesai_model_no(SensorModel::HESAI_PANDARAT128), 48);
  EXPECT_EQ(HesaiHwInterface::nebula_model_to_hesai_model_no(SensorModel::HESAI_AT128P), 48);
  EXPECT_EQ(HesaiHwInterface::nebula_model_to_hesai_model_no(SensorModel::UNKNOWN), -1);
  EXPECT_EQ(HesaiHwInterface::nebula_model_to_hesai_model_no(SensorModel::VELODYNE_VLP16), -1);
}

TEST(TestHesaiHwInterfaceStatic, SpinRateAndMonitorTransportPerModelNumber)
{
  // spin rate: via HTTP for the old sensors and unknown models, via PTC for the others
  for (int model : {0, 2, 15, 17, -1, 1, 99}) {
    EXPECT_TRUE(HesaiHwInterface::use_http_set_spin_rate(model)) << model;
  }
  for (int model : {3, 25, 26, 32, 38, 42, 48}) {
    EXPECT_FALSE(HesaiHwInterface::use_http_set_spin_rate(model)) << model;
  }

  // lidar monitor: via HTTP for the old sensors, the QT128 and unknown models
  for (int model : {0, 2, 15, 17, 32, -1, 1, 99}) {
    EXPECT_TRUE(HesaiHwInterface::use_http_get_lidar_monitor(model)) << model;
  }
  for (int model : {3, 25, 26, 38, 42, 48}) {
    EXPECT_FALSE(HesaiHwInterface::use_http_get_lidar_monitor(model)) << model;
  }
}

TEST_F(ScriptedHwTest, TargetModelCanBeSetByNumberOrByModel)
{
  auto hw = std::make_shared<HesaiHwInterface>(logger_);
  // The initial model is unknown, which behaves like the old sensors
  EXPECT_TRUE(hw->use_http_set_spin_rate());
  EXPECT_TRUE(hw->use_http_get_lidar_monitor());

  hw->set_target_model(25);
  EXPECT_FALSE(hw->use_http_set_spin_rate());
  EXPECT_FALSE(hw->use_http_get_lidar_monitor());

  hw->set_target_model(SensorModel::HESAI_PANDARQT128);
  EXPECT_FALSE(hw->use_http_set_spin_rate());
  EXPECT_TRUE(hw->use_http_get_lidar_monitor());

  hw->set_target_model(SensorModel::HESAI_PANDAR40P);
  EXPECT_TRUE(hw->use_http_set_spin_rate());
}

TEST_F(ScriptedHwTest, ConfigurationAccessorsOnlyLog)
{
  use(SensorModel::HESAI_PANDARXT32);
  EXPECT_EQ(hw_->get_sensor_configuration(*config_), Status::ERROR_1);

  CalibrationConfigurationBase calibration;
  calibration.calibration_file = "some_calibration.csv";
  EXPECT_EQ(hw_->get_calibration_configuration(calibration), Status::ERROR_1);
  EXPECT_TRUE(logger_->contains("D", "some_calibration.csv"));
}

TEST_F(ScriptedHwTest, ParseJson)
{
  use(SensorModel::HESAI_PANDARXT32);
  auto tree = hw_->parse_json(R"({"a": {"b": 5}, "c": "text"})");
  EXPECT_EQ(tree.get<int>("a.b"), 5);
  EXPECT_EQ(tree.get<std::string>("c"), "text");

  auto broken = hw_->parse_json("{not json");
  EXPECT_TRUE(broken.empty());
  EXPECT_TRUE(logger_->contains("E", "Could not parse JSON"));
  EXPECT_TRUE(logger_->contains("E", "{not json"));
}

// ---- send_receive: framing and fault handling -----------------------------------------------

TEST_F(ScriptedHwTest, RequestsAreFramedWithHeaderAndBigEndianLength)
{
  connect(SensorModel::HESAI_PANDARXT32);
  EXPECT_EQ(hw_->set_spin_rate(0x0258), Status::OK);

  auto requests = sensor_.ptc_requests();
  ASSERT_EQ(requests.size(), 1U);
  EXPECT_EQ(requests[0].header, (Bytes{0x47, 0x74, 0x17, 0x00, 0x00, 0x00, 0x00, 0x02}));
  EXPECT_EQ(requests[0].payload, (Bytes{0x02, 0x58}));
}

TEST_F(ScriptedHwTest, PayloadLengthUsesAllFourBytes)
{
  connect(SensorModel::HESAI_PANDARXT32);
  // 0x0102 payload bytes: set_lidar_range sends the method followed by the data
  const Bytes data(0x0101, 0x5A);
  EXPECT_EQ(hw_->set_lidar_range(2, data), Status::OK);

  auto requests = sensor_.ptc_requests();
  ASSERT_EQ(requests.size(), 1U);
  EXPECT_EQ(requests[0].header, (Bytes{0x47, 0x74, 0x22, 0x00, 0x00, 0x00, 0x01, 0x02}));
  ASSERT_EQ(requests[0].payload.size(), 0x0102U);
  EXPECT_EQ(requests[0].payload[0], 2);
  EXPECT_EQ(requests[0].payload[0x0101], 0x5A);
}

TEST_F(ScriptedHwTest, CommandsConnectOnDemand)
{
  use(SensorModel::HESAI_PANDARXT32);
  // No initialize_tcp_socket(): the first command opens the connection
  EXPECT_EQ(hw_->set_spin_rate(600), Status::OK);
  EXPECT_EQ(sensor_.tcp_connections(), 1);
  // and the connection is reused
  EXPECT_EQ(hw_->set_spin_rate(1200), Status::OK);
  EXPECT_EQ(sensor_.tcp_connections(), 1);
  // after finalize, a new one is opened
  EXPECT_EQ(hw_->finalize_tcp_socket(), Status::OK);
  EXPECT_EQ(hw_->finalize_tcp_socket(), Status::OK);
  EXPECT_EQ(hw_->set_spin_rate(300), Status::OK);
  EXPECT_EQ(sensor_.tcp_connections(), 2);
}

TEST_F(ScriptedHwTest, ConnectionFailureIsReported)
{
  use(SensorModel::HESAI_PANDARXT32);
  hw_->set_target_ports(closed_port(), closed_port());

  EXPECT_EQ(hw_->initialize_tcp_socket(), Status::ERROR_1);

  // Characterization: the on-demand connection failure fills the first field of the error, which
  // is the flags field, so it is reported as "Unexpected payload" instead of the PTC error code.
  EXPECT_EQ(
    runtime_error_of([&]() { hw_->set_spin_rate(600); }), "PTC Error: Unexpected payload; ");
}

TEST_F(ScriptedHwTest, PtcErrorCodeWithoutPayload)
{
  connect(SensorModel::HESAI_PANDARXT32);
  sensor_.set_ptc_handler([](const PtcRequest & r) -> std::optional<Bytes> {
    return ptc_reply(r.command, g_ptc_error_code_invalid_input_param, {});
  });

  EXPECT_EQ(runtime_error_of([&]() { hw_->set_spin_rate(600); }), "PTC Error: PTC Error Code: 1");
  // An error reported by the sensor is not a protocol failure: the connection stays open
  EXPECT_EQ(runtime_error_of([&]() { hw_->send_reset(); }), "PTC Error: PTC Error Code: 1");
  EXPECT_EQ(sensor_.tcp_connections(), 1);
}

TEST_F(ScriptedHwTest, PtcErrorCodeWithPayloadIsStillAnError)
{
  connect(SensorModel::HESAI_PANDARXT32);
  sensor_.set_ptc_handler([](const PtcRequest & r) -> std::optional<Bytes> {
    return ptc_reply(r.command, g_ptc_error_code_invalid_data, {0xDE, 0xAD});
  });

  EXPECT_EQ(
    runtime_error_of([&]() { hw_->get_lidar_calibration_bytes(); }),
    "PTC Error: PTC Error Code: 3");
  EXPECT_EQ(sensor_.tcp_connections(), 1);
}

TEST_F(ScriptedHwTest, UnrelatedResponseResetsTheConnection)
{
  connect(SensorModel::HESAI_PANDARXT32);
  sensor_.set_ptc_handler(
    [](const PtcRequest & r) -> std::optional<Bytes> { return ptc_reply(r.command + 1, 0, {}); });
  EXPECT_EQ(
    runtime_error_of([&]() { hw_->set_spin_rate(600); }), "PTC Error: Unrelated response; ");

  // The next command reconnects
  sensor_.set_ptc_handler(nullptr);
  EXPECT_EQ(hw_->set_spin_rate(600), Status::OK);
  EXPECT_EQ(sensor_.tcp_connections(), 2);
}

TEST_F(ScriptedHwTest, UnrelatedResponseWithPayloadAndErrorCode)
{
  connect(SensorModel::HESAI_PANDARXT32);
  sensor_.set_ptc_handler([](const PtcRequest & r) -> std::optional<Bytes> {
    return ptc_reply(r.command + 1, g_ptc_error_code_other, {1, 2, 3});
  });
  EXPECT_EQ(
    runtime_error_of([&]() { hw_->get_lidar_calibration_bytes(); }),
    "PTC Error: Unrelated response; PTC Error Code: 7");

  sensor_.set_ptc_handler(nullptr);
  sensor_.set_payload(g_ptc_command_get_lidar_calibration, {9, 8, 7});
  EXPECT_EQ(hw_->get_lidar_calibration_bytes(), (Bytes{9, 8, 7}));
  EXPECT_EQ(sensor_.tcp_connections(), 2);
}

TEST_F(ScriptedHwTest, UnrelatedResponseWithPayloadButNoErrorIsReportedToo)
{
  connect(SensorModel::HESAI_PANDARXT32);
  sensor_.set_ptc_handler([](const PtcRequest & r) -> std::optional<Bytes> {
    return ptc_reply(r.command + 1, 0, {1, 2, 3});
  });
  EXPECT_EQ(
    runtime_error_of([&]() { hw_->get_lidar_calibration_bytes(); }),
    "PTC Error: Unrelated response; ");
}

TEST_F(ScriptedHwTest, SilentSensorTimesOut)
{
  connect(SensorModel::HESAI_PANDARXT32);
  sensor_.set_ptc_handler([](const PtcRequest &) -> std::optional<Bytes> { return Bytes{}; });

  const auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(runtime_error_of([&]() { hw_->set_spin_rate(600); }), "PTC Error: Timeout; ");
  const auto elapsed = std::chrono::steady_clock::now() - start;
  // 100 receive attempts of 10 ms
  EXPECT_GE(elapsed, 900ms);
  EXPECT_LT(elapsed, 5000ms);

  // The connection was dropped and is re-established for the next command
  sensor_.set_ptc_handler(nullptr);
  EXPECT_EQ(hw_->set_spin_rate(600), Status::OK);
  EXPECT_EQ(sensor_.tcp_connections(), 2);
}

TEST_F(ScriptedHwTest, PartialHeaderTimesOut)
{
  connect(SensorModel::HESAI_PANDARXT32);
  sensor_.set_ptc_handler([](const PtcRequest & r) -> std::optional<Bytes> {
    auto reply = ptc_reply(r.command, 0, {});
    reply.resize(5);
    return reply;
  });
  EXPECT_EQ(runtime_error_of([&]() { hw_->set_spin_rate(600); }), "PTC Error: Timeout; ");
}

TEST_F(ScriptedHwTest, IncompletePayloadIsReported)
{
  connect(SensorModel::HESAI_PANDARXT32);
  sensor_.set_ptc_handler([](const PtcRequest & r) -> std::optional<Bytes> {
    auto reply = ptc_reply(r.command, 0, Bytes(10, 1));
    reply.resize(8 + 3);  // announces 10 bytes, delivers 3
    return reply;
  });
  EXPECT_EQ(
    runtime_error_of([&]() { hw_->get_lidar_calibration_bytes(); }),
    "PTC Error: Incomplete response; ");

  sensor_.set_ptc_handler(nullptr);
  EXPECT_EQ(hw_->set_spin_rate(600), Status::OK);
  EXPECT_EQ(sensor_.tcp_connections(), 2);
}

TEST_F(ScriptedHwTest, ClosedConnectionIsReportedAndRecoveredFrom)
{
  connect(SensorModel::HESAI_PANDARXT32);
  sensor_.set_ptc_handler([](const PtcRequest &) -> std::optional<Bytes> { return std::nullopt; });
  EXPECT_EQ(runtime_error_of([&]() { hw_->set_spin_rate(600); }), "PTC Error: PTC Error Code: 2");

  sensor_.set_ptc_handler(nullptr);
  EXPECT_EQ(hw_->set_spin_rate(600), Status::OK);
  EXPECT_EQ(sensor_.tcp_connections(), 2);
}

TEST_F(ScriptedHwTest, PrettyPrintedErrorsListAllFlags)
{
  // Exercised through the public interface: a response that is both unrelated and carries an
  // error code lists both
  connect(SensorModel::HESAI_PANDARXT32);
  sensor_.set_ptc_handler([](const PtcRequest & r) -> std::optional<Bytes> {
    return ptc_reply(r.command ^ 0x40, g_ptc_error_code_unsupported_cmd, {});
  });
  EXPECT_EQ(
    runtime_error_of([&]() { hw_->send_reset(); }),
    "PTC Error: Unrelated response; PTC Error Code: 5");
}

// ---- command payloads -----------------------------------------------------------------------

TEST_F(ScriptedHwTest, SimpleSettersSendTheirPayload)
{
  connect(SensorModel::HESAI_PANDARXT32);

  EXPECT_EQ(hw_->set_trigger_method(0x1ff), Status::OK);
  EXPECT_EQ(hw_->set_standby_mode(1), Status::OK);
  EXPECT_EQ(hw_->set_return_mode(0x105), Status::OK);
  EXPECT_EQ(hw_->set_clock_source(1), Status::OK);
  EXPECT_EQ(hw_->set_rot_dir(0x102), Status::OK);
  EXPECT_EQ(hw_->set_high_resolution_mode(true), Status::OK);
  EXPECT_EQ(hw_->set_high_resolution_mode(false), Status::OK);
  EXPECT_EQ(hw_->set_up_close_blockage_detection(true), Status::OK);
  EXPECT_EQ(hw_->set_up_close_blockage_detection(false), Status::OK);
  EXPECT_EQ(hw_->set_ptp_lock_offset(77), Status::OK);
  EXPECT_EQ(hw_->send_reset(), Status::OK);

  const auto expect_one = [&](uint8_t command, const Bytes & payload) {
    auto requests = sensor_.ptc_requests(command);
    ASSERT_FALSE(requests.empty()) << "command " << static_cast<int>(command);
    EXPECT_EQ(requests.front().payload, payload) << "command " << static_cast<int>(command);
  };
  expect_one(g_ptc_command_set_trigger_method, {0xff});
  expect_one(g_ptc_command_set_standby_mode, {1});
  expect_one(g_ptc_command_set_return_mode, {0x05});
  expect_one(g_ptc_command_set_clock_source, {1});
  expect_one(g_ptc_command_set_rotate_direction, {0x02});
  expect_one(g_ptp_command_set_ptp_lock_offset, {77});
  expect_one(g_ptc_command_reset, {});

  auto hires = sensor_.ptc_requests(g_ptc_command_set_high_resolution_mode);
  ASSERT_EQ(hires.size(), 2U);
  EXPECT_EQ(hires[0].payload, (Bytes{1}));
  EXPECT_EQ(hires[1].payload, (Bytes{0}));

  auto blockage = sensor_.ptc_requests(g_ptc_command_set_up_close_blockage_detection);
  ASSERT_EQ(blockage.size(), 2U);
  EXPECT_EQ(blockage[0].payload, (Bytes{1}));
  EXPECT_EQ(blockage[1].payload, (Bytes{0}));
}

TEST_F(ScriptedHwTest, SetSpinRateSplitsTheValueIntoBytes)
{
  connect(SensorModel::HESAI_PANDARXT32);
  EXPECT_EQ(hw_->set_spin_rate(0xABCD), Status::OK);
  EXPECT_EQ(sensor_.ptc_requests(g_ptc_command_set_spin_rate).front().payload, (Bytes{0xAB, 0xCD}));
}

TEST_F(ScriptedHwTest, SyncAngleIsValidatedAndEncoded)
{
  connect(SensorModel::HESAI_PANDARXT32);

  EXPECT_EQ(hw_->set_sync_angle(-1, 0), Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw_->set_sync_angle(361, 0), Status::SENSOR_CONFIG_ERROR);
  EXPECT_TRUE(sensor_.ptc_requests().empty());

  EXPECT_EQ(hw_->set_sync_angle(1, 0x0102), Status::OK);
  // 360 is sent as 0
  EXPECT_EQ(hw_->set_sync_angle(360, 0x0304), Status::OK);
  // 0 and 359 are valid, 256 does not fit one byte and is truncated
  EXPECT_EQ(hw_->set_sync_angle(0, 0), Status::OK);
  EXPECT_EQ(hw_->set_sync_angle(359, 0), Status::OK);

  auto requests = sensor_.ptc_requests(g_ptc_command_set_sync_angle);
  ASSERT_EQ(requests.size(), 4U);
  EXPECT_EQ(requests[0].payload, (Bytes{1, 0x01, 0x02}));
  EXPECT_EQ(requests[1].payload, (Bytes{0, 0x03, 0x04}));
  EXPECT_EQ(requests[2].payload, (Bytes{0, 0, 0}));
  EXPECT_EQ(requests[3].payload, (Bytes{static_cast<uint8_t>(359 & 0xff), 0, 0}));
}

TEST_F(ScriptedHwTest, DestinationIpAndControlPortPayloads)
{
  connect(SensorModel::HESAI_PANDARXT32);
  EXPECT_EQ(hw_->set_destination_ip(192, 168, 1, 100, 0x0940, 0x276E), Status::OK);
  EXPECT_EQ(
    hw_->set_control_port(10, 20, 30, 40, 255, 254, 253, 0, 1, 2, 3, 4, 1, 0x0123), Status::OK);

  EXPECT_EQ(
    sensor_.ptc_requests(g_ptc_command_set_destination_ip).front().payload,
    (Bytes{192, 168, 1, 100, 0x09, 0x40, 0x27, 0x6E}));
  EXPECT_EQ(
    sensor_.ptc_requests(g_ptc_command_set_control_port).front().payload,
    (Bytes{10, 20, 30, 40, 255, 254, 253, 0, 1, 2, 3, 4, 1, 0x01, 0x23}));
}

TEST_F(ScriptedHwTest, LidarRangeSetters)
{
  connect(SensorModel::HESAI_PANDARXT32);
  EXPECT_EQ(hw_->set_lidar_range(1, {0xAA, 0xBB}), Status::OK);
  EXPECT_EQ(hw_->set_lidar_range(900, 2700), Status::OK);

  auto requests = sensor_.ptc_requests(g_ptc_command_set_lidar_range);
  ASSERT_EQ(requests.size(), 2U);
  EXPECT_EQ(requests[0].payload, (Bytes{1, 0xAA, 0xBB}));
  EXPECT_EQ(requests[1].payload, (Bytes{0, 0x03, 0x84, 0x0A, 0x8C}));
}

TEST_F(ScriptedHwTest, LidarRangeSettersRejectUnsupportedModels)
{
  for (auto model : {SensorModel::HESAI_PANDARAT128, SensorModel::HESAI_AT128P}) {
    connect(model);
    EXPECT_EQ(hw_->set_lidar_range(0, Bytes{1}), Status::SENSOR_CONFIG_ERROR);
    EXPECT_EQ(hw_->set_lidar_range(0, 3600), Status::SENSOR_CONFIG_ERROR);
    EXPECT_THROW(hw_->get_lidar_range(), std::runtime_error);
  }

  // Characterization: the Pandar64 is rejected by the start/end overload and by the getter, but the
  // method/data overload sends the command anyway
  connect(SensorModel::HESAI_PANDAR64);
  EXPECT_EQ(hw_->set_lidar_range(0, 3600), Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(runtime_error_of([&]() { hw_->get_lidar_range(); }), "Not supported on this sensor");
  EXPECT_TRUE(sensor_.ptc_requests().empty());
  EXPECT_EQ(hw_->set_lidar_range(0, {1, 2, 3, 4}), Status::OK);
  EXPECT_EQ(sensor_.ptc_requests().size(), 1U);
}

TEST_F(ScriptedHwTest, GetLidarRangeParsesTheAllChannelsMethod)
{
  connect(SensorModel::HESAI_PANDARXT32);
  sensor_.set_payload(g_ptc_command_get_lidar_range, {0, 0x01, 0x2C, 0x0E, 0x10});
  auto range = hw_->get_lidar_range();
  EXPECT_EQ(range.method, 0);
  EXPECT_EQ(range.start.value(), 300);
  EXPECT_EQ(range.end.value(), 3600);

  sensor_.set_payload(g_ptc_command_get_lidar_range, {1, 9, 9, 9, 9, 9});
  range = hw_->get_lidar_range();
  EXPECT_EQ(range.method, 1);

  sensor_.set_payload(g_ptc_command_get_lidar_range, {2});
  EXPECT_EQ(hw_->get_lidar_range().method, 2);

  // Unknown methods are passed through
  sensor_.set_payload(g_ptc_command_get_lidar_range, {7});
  EXPECT_EQ(hw_->get_lidar_range().method, 7);
}

TEST_F(ScriptedHwTest, GetLidarRangeRejectsMalformedResponses)
{
  connect(SensorModel::HESAI_PANDARXT32);
  sensor_.set_payload(g_ptc_command_get_lidar_range, {});
  EXPECT_EQ(runtime_error_of([&]() { hw_->get_lidar_range(); }), "Response payload too short");

  sensor_.set_payload(g_ptc_command_get_lidar_range, {0, 1, 2, 3});
  EXPECT_EQ(runtime_error_of([&]() { hw_->get_lidar_range(); }), "Unexpected response payload");

  sensor_.set_payload(g_ptc_command_get_lidar_range, {0, 1, 2, 3, 4, 5});
  EXPECT_EQ(runtime_error_of([&]() { hw_->get_lidar_range(); }), "Unexpected response payload");
}

TEST_F(ScriptedHwTest, HighResolutionAndBlockageGetters)
{
  connect(SensorModel::HESAI_PANDAR128_E4X);

  sensor_.set_payload(g_ptc_command_get_high_resolution_mode, {0});
  EXPECT_FALSE(hw_->get_high_resolution_mode());
  sensor_.set_payload(g_ptc_command_get_high_resolution_mode, {1});
  EXPECT_TRUE(hw_->get_high_resolution_mode());
  sensor_.set_payload(g_ptc_command_get_high_resolution_mode, {2});
  EXPECT_TRUE(hw_->get_high_resolution_mode());
  sensor_.set_payload(g_ptc_command_get_high_resolution_mode, {});
  EXPECT_EQ(
    runtime_error_of([&]() { hw_->get_high_resolution_mode(); }), "Unexpected payload size");
  sensor_.set_payload(g_ptc_command_get_high_resolution_mode, {1, 1});
  EXPECT_EQ(
    runtime_error_of([&]() { hw_->get_high_resolution_mode(); }), "Unexpected payload size");

  sensor_.set_payload(g_ptc_command_get_up_close_blockage_detection, {0});
  EXPECT_FALSE(hw_->get_up_close_blockage_detection());
  sensor_.set_payload(g_ptc_command_get_up_close_blockage_detection, {1});
  EXPECT_TRUE(hw_->get_up_close_blockage_detection());
  sensor_.set_payload(g_ptc_command_get_up_close_blockage_detection, {});
  EXPECT_EQ(
    runtime_error_of([&]() { hw_->get_up_close_blockage_detection(); }), "Unexpected payload size");
  sensor_.set_payload(g_ptc_command_get_up_close_blockage_detection, {0, 0});
  EXPECT_EQ(
    runtime_error_of([&]() { hw_->get_up_close_blockage_detection(); }), "Unexpected payload size");
}

// ---- check_and_set_lidar_range --------------------------------------------------------------

class PaddedCalibration : public HesaiCalibrationConfigurationBase
{
public:
  PaddedCalibration(float min_padding, float max_padding)
  : min_padding_(min_padding), max_padding_(max_padding)
  {
  }
  Status load_from_bytes(const std::vector<uint8_t> &) override { return Status::OK; }
  Status load_from_file(const std::string &) override { return Status::OK; }
  Status save_to_file_from_bytes(const std::string &, const std::vector<uint8_t> &) override
  {
    return Status::OK;
  }
  [[nodiscard]] std::tuple<float, float> get_fov_padding() const override
  {
    return {min_padding_, max_padding_};
  }

private:
  float min_padding_;
  float max_padding_;
};

TEST_F(ScriptedHwTest, LidarRangeOfTheFullCircleIsNotPadded)
{
  connect(SensorModel::HESAI_PANDARXT32);
  config_->cloud_min_angle = 0;
  config_->cloud_max_angle = 360;
  PaddedCalibration calibration(-0.55f, 0.55f);
  EXPECT_EQ(hw_->check_and_set_lidar_range(calibration), Status::OK);
  EXPECT_EQ(
    sensor_.ptc_requests(g_ptc_command_set_lidar_range).front().payload,
    (Bytes{0, 0x00, 0x00, 0x0E, 0x10}));
}

TEST_F(ScriptedHwTest, LidarRangeIsPaddedByTheCalibrationFov)
{
  connect(SensorModel::HESAI_PANDARXT32);
  config_->cloud_min_angle = 90;
  config_->cloud_max_angle = 270;
  PaddedCalibration calibration(-0.55f, 0.55f);
  EXPECT_EQ(hw_->check_and_set_lidar_range(calibration), Status::OK);
  // 900 + floor(-5.5) = 894 and 2700 + ceil(5.5) = 2706
  EXPECT_EQ(
    sensor_.ptc_requests(g_ptc_command_set_lidar_range).front().payload,
    (Bytes{0, 0x03, 0x7E, 0x0A, 0x92}));
}

TEST_F(ScriptedHwTest, LidarRangeWrapsAroundZeroAndFullCircle)
{
  connect(SensorModel::HESAI_PANDARXT32);
  PaddedCalibration calibration(-0.55f, 0.55f);

  // 0..180: min is padded below zero and wraps to 3594
  config_->cloud_min_angle = 0;
  config_->cloud_max_angle = 180;
  EXPECT_EQ(hw_->check_and_set_lidar_range(calibration), Status::OK);
  // 10..360: max is padded above 3600 and wraps to 6
  config_->cloud_min_angle = 10;
  config_->cloud_max_angle = 360;
  EXPECT_EQ(hw_->check_and_set_lidar_range(calibration), Status::OK);

  auto requests = sensor_.ptc_requests(g_ptc_command_set_lidar_range);
  ASSERT_EQ(requests.size(), 2U);
  EXPECT_EQ(requests[0].payload, (Bytes{0, 0x0E, 0x0A, 0x07, 0x0E}));  // 3594, 1806
  EXPECT_EQ(requests[1].payload, (Bytes{0, 0x00, 0x5E, 0x00, 0x06}));  // 94, 6
}

TEST_F(ScriptedHwTest, LidarRangeIsNotSetOnAt128AndPandar64)
{
  PaddedCalibration calibration(-1.f, 1.f);
  for (auto model : {SensorModel::HESAI_PANDARAT128, SensorModel::HESAI_AT128P}) {
    connect(model);
    EXPECT_EQ(hw_->check_and_set_lidar_range(calibration), Status::SENSOR_CONFIG_ERROR);
  }
  // The Pandar64 does not support the range command either (rejected by set_lidar_range)
  connect(SensorModel::HESAI_PANDAR64);
  EXPECT_EQ(hw_->check_and_set_lidar_range(calibration), Status::SENSOR_CONFIG_ERROR);
  EXPECT_TRUE(sensor_.ptc_requests().empty());
}

// ---- structured responses -------------------------------------------------------------------

TEST_F(ScriptedHwTest, CalibrationIsReturnedAsBytesAndString)
{
  connect(SensorModel::HESAI_PANDARXT32);
  sensor_.set_payload(g_ptc_command_get_lidar_calibration, {'a', 'b', 0, 'c'});
  EXPECT_EQ(hw_->get_lidar_calibration_bytes(), (Bytes{'a', 'b', 0, 'c'}));
  EXPECT_EQ(hw_->get_lidar_calibration_string(), std::string("ab\0c", 4));

  sensor_.set_payload(g_ptc_command_get_lidar_calibration, {});
  EXPECT_TRUE(hw_->get_lidar_calibration_bytes().empty());
  EXPECT_EQ(hw_->get_lidar_calibration_string(), "");
}

TEST_F(ScriptedHwTest, InventoryTypeDependsOnTheModel)
{
  struct Case
  {
    SensorModel model;
    size_t size;
    std::function<bool(const std::shared_ptr<HesaiInventoryBase> &)> check;
  };
  const std::vector<Case> cases = {
    {SensorModel::HESAI_PANDARXT16, sizeof(HesaiInventory_XT16_32_40P::Internal),
     [](const auto & p) {
       return std::dynamic_pointer_cast<HesaiInventory_XT16_32_40P>(p) != nullptr;
     }},
    {SensorModel::HESAI_PANDARXT32, sizeof(HesaiInventory_XT16_32_40P::Internal),
     [](const auto & p) {
       return std::dynamic_pointer_cast<HesaiInventory_XT16_32_40P>(p) != nullptr;
     }},
    {SensorModel::HESAI_PANDAR40P, sizeof(HesaiInventory_XT16_32_40P::Internal),
     [](const auto & p) {
       return std::dynamic_pointer_cast<HesaiInventory_XT16_32_40P>(p) != nullptr;
     }},
    {SensorModel::UNKNOWN, sizeof(HesaiInventory_XT16_32_40P::Internal),
     [](const auto & p) {
       return std::dynamic_pointer_cast<HesaiInventory_XT16_32_40P>(p) != nullptr;
     }},
    {SensorModel::HESAI_PANDARQT128, sizeof(HesaiInventory_QT128::Internal),
     [](const auto & p) { return std::dynamic_pointer_cast<HesaiInventory_QT128>(p) != nullptr; }},
    {SensorModel::HESAI_PANDARAT128, sizeof(HesaiInventory_AT128::Internal),
     [](const auto & p) { return std::dynamic_pointer_cast<HesaiInventory_AT128>(p) != nullptr; }},
    {SensorModel::HESAI_AT128P, sizeof(HesaiInventory_AT128P::Internal),
     [](const auto & p) { return std::dynamic_pointer_cast<HesaiInventory_AT128P>(p) != nullptr; }},
    {SensorModel::HESAI_PANDAR128_E4X, sizeof(HesaiInventory_OT128::Internal),
     [](const auto & p) { return std::dynamic_pointer_cast<HesaiInventory_OT128>(p) != nullptr; }},
  };

  for (const auto & c : cases) {
    SCOPED_TRACE(static_cast<int>(c.model));
    connect(c.model);
    sensor_.set_payload(g_ptc_command_get_inventory_info, Bytes(c.size, 0));
    auto inventory = hw_->get_inventory();
    ASSERT_NE(inventory, nullptr);
    EXPECT_TRUE(c.check(inventory));

    // A response that is too short is rejected, a longer one is accepted
    sensor_.set_payload(g_ptc_command_get_inventory_info, Bytes(c.size - 1, 0));
    EXPECT_EQ(runtime_error_of([&]() { hw_->get_inventory(); }), "Data size too small for struct");
    sensor_.set_payload(g_ptc_command_get_inventory_info, Bytes(c.size + 10, 0));
    EXPECT_NE(hw_->get_inventory(), nullptr);
  }
}

TEST_F(ScriptedHwTest, InventoryFieldsAreParsed)
{
  connect(SensorModel::HESAI_PANDARQT128);
  HesaiInventory_QT128::Internal raw{};
  const std::string sn = "QT-SN-0001";
  std::copy(sn.begin(), sn.end(), raw.sn);
  sensor_.set_payload(g_ptc_command_get_inventory_info, to_bytes(raw));
  auto inventory = hw_->get_inventory();
  ASSERT_NE(inventory, nullptr);
  EXPECT_EQ(inventory->to_json()["sn"], sn);
}

TEST_F(ScriptedHwTest, ConfigTypeDependsOnTheModel)
{
  const std::vector<SensorModel> xt_like = {
    SensorModel::HESAI_PANDAR40P,  SensorModel::HESAI_PANDAR64,   SensorModel::HESAI_PANDARQT128,
    SensorModel::HESAI_PANDARXT16, SensorModel::HESAI_PANDARXT32, SensorModel::HESAI_PANDARXT32M,
    SensorModel::UNKNOWN};
  const std::vector<SensorModel> ot_like = {
    SensorModel::HESAI_PANDAR128_E4X, SensorModel::HESAI_PANDARAT128, SensorModel::HESAI_AT128P};

  HesaiConfigBase::Internal base{};
  base.spin_rate = 1200;
  base.dest_LiDAR_udp_port = 2369;
  base.dest_ipaddr[3] = 77;

  for (auto model : xt_like) {
    SCOPED_TRACE(static_cast<int>(model));
    connect(model);
    HesaiConfig_XT_40P_64_QT128::Internal raw{};
    static_cast<HesaiConfigBase::Internal &>(raw) = base;
    sensor_.set_payload(g_ptc_command_get_config_info, to_bytes(raw));
    auto config = hw_->get_config();
    ASSERT_NE(std::dynamic_pointer_cast<HesaiConfig_XT_40P_64_QT128>(config), nullptr);
    EXPECT_EQ(config->get().spin_rate.value(), 1200);
    EXPECT_EQ(config->get().dest_LiDAR_udp_port.value(), 2369);
    EXPECT_EQ(config->get().dest_ipaddr[3], 77);

    sensor_.set_payload(
      g_ptc_command_get_config_info, Bytes(sizeof(HesaiConfig_XT_40P_64_QT128::Internal) - 1, 0));
    EXPECT_EQ(runtime_error_of([&]() { hw_->get_config(); }), "Data size too small for struct");
  }
  for (auto model : ot_like) {
    SCOPED_TRACE(static_cast<int>(model));
    connect(model);
    HesaiConfig_OT128_AT128::Internal raw{};
    static_cast<HesaiConfigBase::Internal &>(raw) = base;
    sensor_.set_payload(g_ptc_command_get_config_info, to_bytes(raw));
    auto config = hw_->get_config();
    ASSERT_NE(std::dynamic_pointer_cast<HesaiConfig_OT128_AT128>(config), nullptr);
    EXPECT_EQ(config->get().spin_rate.value(), 1200);
  }
}

TEST_F(ScriptedHwTest, LidarStatusTypeDependsOnTheModel)
{
  struct Case
  {
    SensorModel model;
    size_t size;
    std::function<bool(const std::shared_ptr<HesaiLidarStatusBase> &)> check;
  };
  const auto xt = [](const auto & p) {
    return std::dynamic_pointer_cast<HesaiLidarStatus_XT_40p>(p) != nullptr;
  };
  const size_t xt_size = sizeof(HesaiLidarStatus_XT_40p::Internal);
  const std::vector<Case> cases = {
    {SensorModel::HESAI_PANDAR40P, xt_size, xt},
    {SensorModel::HESAI_PANDAR64, xt_size, xt},
    {SensorModel::HESAI_PANDARXT16, xt_size, xt},
    {SensorModel::HESAI_PANDARXT32, xt_size, xt},
    {SensorModel::UNKNOWN, xt_size, xt},
    {SensorModel::HESAI_PANDAR128_E4X, sizeof(HesaiLidarStatusOT128::Internal),
     [](const auto & p) { return std::dynamic_pointer_cast<HesaiLidarStatusOT128>(p) != nullptr; }},
    {SensorModel::HESAI_PANDARAT128, sizeof(HesaiLidarStatusAT128::Internal),
     [](const auto & p) { return std::dynamic_pointer_cast<HesaiLidarStatusAT128>(p) != nullptr; }},
    {SensorModel::HESAI_AT128P, sizeof(HesaiLidarStatusAT128::Internal),
     [](const auto & p) { return std::dynamic_pointer_cast<HesaiLidarStatusAT128>(p) != nullptr; }},
    {SensorModel::HESAI_PANDARQT128, sizeof(HesaiLidarStatusQT128::Internal),
     [](const auto & p) { return std::dynamic_pointer_cast<HesaiLidarStatusQT128>(p) != nullptr; }},
  };

  for (const auto & c : cases) {
    SCOPED_TRACE(static_cast<int>(c.model));
    connect(c.model);
    sensor_.set_payload(g_ptc_command_get_lidar_status, Bytes(c.size, 0));
    auto status = hw_->get_lidar_status();
    ASSERT_NE(status, nullptr);
    EXPECT_TRUE(c.check(status));

    sensor_.set_payload(g_ptc_command_get_lidar_status, Bytes(c.size - 1, 0));
    EXPECT_EQ(
      runtime_error_of([&]() { hw_->get_lidar_status(); }), "Data size too small for struct");
  }
}

TEST_F(ScriptedHwTest, PtpDiagnosticsSelectTheirTlvAndParseTheResponse)
{
  connect(SensorModel::HESAI_PANDARXT32);

  HesaiPtpDiagStatus status{};
  status.master_offset = -5;
  status.ptp_state = 3;
  status.elapsed_millisec = 1234;
  sensor_.set_payload(g_ptc_command_ptp_diagnostics, to_bytes(status));
  auto parsed_status = hw_->get_ptp_diag_status();
  EXPECT_EQ(parsed_status.master_offset.value(), -5);
  EXPECT_EQ(parsed_status.ptp_state.value(), 3);
  EXPECT_EQ(parsed_status.elapsed_millisec.value(), 1234);

  PtpTlvPortDataSet port{};
  port.portState = 9;
  port.peerMeanPathDelay = 4321;
  sensor_.set_payload(g_ptc_command_ptp_diagnostics, to_bytes(port));
  auto parsed_port = hw_->get_ptp_diag_port();
  EXPECT_EQ(parsed_port.portState, 9);
  EXPECT_EQ(parsed_port.peerMeanPathDelay.value(), 4321);

  PtpTlvTimeStatusNp time_status{};
  time_status.master_offset = 77;
  time_status.gmPresent = 1;
  sensor_.set_payload(g_ptc_command_ptp_diagnostics, to_bytes(time_status));
  auto parsed_time = hw_->get_ptp_diag_time();
  EXPECT_EQ(parsed_time.master_offset.value(), 77);
  EXPECT_EQ(parsed_time.gmPresent.value(), 1);

  HesaiPtpTlvGrandmasterSettingsNp grandmaster{};
  grandmaster.utc_offset = 37;
  grandmaster.time_source = 0x40;
  sensor_.set_payload(g_ptc_command_ptp_diagnostics, to_bytes(grandmaster));
  auto parsed_gm = hw_->get_ptp_diag_grandmaster();
  EXPECT_EQ(parsed_gm.utc_offset.value(), 37);
  EXPECT_EQ(parsed_gm.time_source, 0x40);

  auto requests = sensor_.ptc_requests(g_ptc_command_ptp_diagnostics);
  ASSERT_EQ(requests.size(), 4U);
  EXPECT_EQ(requests[0].payload, (Bytes{g_ptc_command_ptp_status}));
  EXPECT_EQ(requests[1].payload, (Bytes{g_ptc_command_ptp_port_data_set}));
  EXPECT_EQ(requests[2].payload, (Bytes{g_ptc_command_ptp_time_status_np}));
  EXPECT_EQ(requests[3].payload, (Bytes{g_ptc_command_ptp_grandmaster_settings_np}));

  // Too short responses
  sensor_.set_payload(g_ptc_command_ptp_diagnostics, Bytes(3, 0));
  EXPECT_THROW(hw_->get_ptp_diag_status(), std::runtime_error);
  EXPECT_THROW(hw_->get_ptp_diag_port(), std::runtime_error);
  EXPECT_THROW(hw_->get_ptp_diag_time(), std::runtime_error);
  EXPECT_THROW(hw_->get_ptp_diag_grandmaster(), std::runtime_error);
}

TEST_F(ScriptedHwTest, LidarMonitor)
{
  connect(SensorModel::HESAI_PANDARXT32);
  HesaiLidarMonitor monitor{};
  monitor.input_current = 1234;
  monitor.input_voltage = 5678;
  monitor.phase_offset = -9;
  sensor_.set_payload(g_ptc_command_lidar_monitor, to_bytes(monitor));
  auto parsed = hw_->get_lidar_monitor();
  EXPECT_EQ(parsed.input_current.value(), 1234);
  EXPECT_EQ(parsed.input_voltage.value(), 5678);
  EXPECT_EQ(parsed.phase_offset.value(), -9);

  sensor_.set_payload(g_ptc_command_lidar_monitor, Bytes(sizeof(HesaiLidarMonitor) - 1, 0));
  EXPECT_EQ(
    runtime_error_of([&]() { hw_->get_lidar_monitor(); }), "Data size too small for struct");

  // The AT128 does not support the command and is not even asked
  sensor_.clear_requests();
  connect(SensorModel::HESAI_PANDARAT128);
  EXPECT_EQ(runtime_error_of([&]() { hw_->get_lidar_monitor(); }), "Not supported on this sensor");
  EXPECT_TRUE(sensor_.ptc_requests(g_ptc_command_lidar_monitor).empty());
}

TEST_F(ScriptedHwTest, PtpLockOffset)
{
  connect(SensorModel::HESAI_PANDARXT32);
  sensor_.set_payload(g_ptp_command_get_ptp_lock_offset, {42});
  EXPECT_EQ(hw_->get_ptp_lock_offset(), 42);
  // Extra bytes are ignored
  sensor_.set_payload(g_ptp_command_get_ptp_lock_offset, {7, 8});
  EXPECT_EQ(hw_->get_ptp_lock_offset(), 7);
  sensor_.set_payload(g_ptp_command_get_ptp_lock_offset, {});
  EXPECT_EQ(
    runtime_error_of([&]() { hw_->get_ptp_lock_offset(); }), "Data size too small for struct");
}

// ---- PTP configuration ----------------------------------------------------------------------

TEST_F(ScriptedHwTest, SetPtpConfigValidatesTheProfile)
{
  connect(SensorModel::HESAI_PANDARXT32);
  EXPECT_EQ(hw_->set_ptp_config(-1, 0, 0, 0, 1, 1, 0), Status::ERROR_1);
  EXPECT_EQ(hw_->set_ptp_config(4, 0, 0, 0, 1, 1, 0), Status::ERROR_1);
  EXPECT_TRUE(sensor_.ptc_requests().empty());
}

TEST_F(ScriptedHwTest, SetPtpConfigPayloadDependsOnProfileAndModel)
{
  connect(SensorModel::HESAI_PANDARXT32);
  // 1588v2: announce/sync/min delay intervals
  EXPECT_EQ(hw_->set_ptp_config(0, 4, 1, 1, 2, 3, 4), Status::OK);
  // 802.1AS: no further fields
  EXPECT_EQ(hw_->set_ptp_config(1, 5, 1, 1, 2, 3, 4), Status::OK);
  // 802.1AS automotive and the profile numbered 3: the switch type
  EXPECT_EQ(hw_->set_ptp_config(2, 6, 0, 1, 2, 3, 4), Status::OK);
  EXPECT_EQ(hw_->set_ptp_config(3, 7, 1, 0, 2, 3, 4), Status::OK);

  auto requests = sensor_.ptc_requests(g_ptc_command_set_ptp_config);
  ASSERT_EQ(requests.size(), 4U);
  EXPECT_EQ(requests[0].payload, (Bytes{0, 4, 1, 2, 3, 4}));
  EXPECT_EQ(requests[1].payload, (Bytes{1, 5, 1}));
  EXPECT_EQ(requests[2].payload, (Bytes{2, 6, 0, 1}));
  EXPECT_EQ(requests[3].payload, (Bytes{3, 7, 1, 0}));
}

TEST_F(ScriptedHwTest, SetPtpConfigAppendsAReservedByteOnNewerSensors)
{
  for (auto model :
       {SensorModel::HESAI_PANDARQT128, SensorModel::HESAI_PANDARAT128,
        SensorModel::HESAI_AT128P}) {
    SCOPED_TRACE(static_cast<int>(model));
    connect(model);
    EXPECT_EQ(hw_->set_ptp_config(0, 4, 1, 1, 2, 3, 4), Status::OK);
    EXPECT_EQ(
      sensor_.ptc_requests(g_ptc_command_set_ptp_config).back().payload,
      (Bytes{0, 4, 1, 2, 3, 4, 0}));
  }

  // Older sensors do not take it
  connect(SensorModel::HESAI_PANDARXT16);
  EXPECT_EQ(hw_->set_ptp_config(0, 4, 1, 1, 2, 3, 4), Status::OK);
  EXPECT_EQ(
    sensor_.ptc_requests(g_ptc_command_set_ptp_config).back().payload, (Bytes{0, 4, 1, 2, 3, 4}));
}

TEST_F(ScriptedHwTest, Ot128OnlyAcceptsTheAutomotiveProfileAndSendsItAsThree)
{
  connect(SensorModel::HESAI_PANDAR128_E4X);
  EXPECT_EQ(hw_->set_ptp_config(0, 0, 0, 0, 1, 1, 0), Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw_->set_ptp_config(1, 0, 0, 0, 1, 1, 0), Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(hw_->set_ptp_config(3, 0, 0, 0, 1, 1, 0), Status::SENSOR_CONFIG_ERROR);
  EXPECT_TRUE(sensor_.ptc_requests().empty());

  EXPECT_EQ(hw_->set_ptp_config(2, 9, 1, 1, 1, 1, 0), Status::OK);
  EXPECT_EQ(
    sensor_.ptc_requests(g_ptc_command_set_ptp_config).front().payload, (Bytes{3, 9, 1, 1}));
}

TEST_F(ScriptedHwTest, GetPtpConfigParsesTheProfileSpecificLayouts)
{
  connect(SensorModel::HESAI_PANDARXT32);
  const auto get = [&](const Bytes & payload) {
    sensor_.set_payload(g_ptc_command_get_ptp_config, payload);
    return hw_->get_ptp_config();
  };

  // 1588v2, extended layout with the reserved byte
  auto extended = get({1, 0, 3, 1, 10, 11, 12, 13});
  auto * extended_1588 = dynamic_cast<HesaiPtpConfig1588v2Extended *>(extended.get());
  ASSERT_NE(extended_1588, nullptr);
  EXPECT_EQ(extended_1588->status, 1);
  EXPECT_EQ(extended_1588->profile, 0);
  EXPECT_EQ(extended_1588->domain, 3);
  EXPECT_EQ(extended_1588->network, 1);
  EXPECT_EQ(extended_1588->logAnnounceInterval, 10);
  EXPECT_EQ(extended_1588->logSyncInterval, 11);
  EXPECT_EQ(extended_1588->logMinDelayReqInterval, 12);
  EXPECT_EQ(extended_1588->reserved, 13);

  // 1588v2, legacy layout
  auto legacy = get({2, 0, 4, 0, 20, 21, 22});
  auto * legacy_1588 = dynamic_cast<HesaiPtpConfig1588v2 *>(legacy.get());
  ASSERT_NE(legacy_1588, nullptr);
  EXPECT_EQ(dynamic_cast<HesaiPtpConfig1588v2Extended *>(legacy.get()), nullptr);
  EXPECT_EQ(legacy_1588->status, 2);
  EXPECT_EQ(legacy_1588->domain, 4);
  EXPECT_EQ(legacy_1588->network, 0);
  EXPECT_EQ(legacy_1588->logAnnounceInterval, 20);
  EXPECT_EQ(legacy_1588->logSyncInterval, 21);
  EXPECT_EQ(legacy_1588->logMinDelayReqInterval, 22);

  // 802.1AS variants
  for (uint8_t profile : {2, 3}) {
    auto as = get({1, profile, 5, 1, 1});
    auto * config = dynamic_cast<HesaiPtpConfig8021AS *>(as.get());
    ASSERT_NE(config, nullptr);
    EXPECT_EQ(config->profile, profile);
    EXPECT_EQ(config->domain, 5);
    EXPECT_EQ(config->network, 1);
    EXPECT_EQ(config->switch_type, 1);
  }
}

TEST_F(ScriptedHwTest, GetPtpConfigRejectsUnknownLayouts)
{
  connect(SensorModel::HESAI_PANDARXT32);
  const auto error_for = [&](const Bytes & payload) {
    sensor_.set_payload(g_ptc_command_get_ptp_config, payload);
    return runtime_error_of([&]() { hw_->get_ptp_config(); });
  };

  EXPECT_EQ(error_for({}), "HesaiPtpConfig response too short");
  EXPECT_EQ(error_for({1, 2, 3}), "HesaiPtpConfig response too short");
  // 1588v2 needs at least 7 bytes
  EXPECT_EQ(error_for({1, 0, 0, 0}), "Unknown PTP Config format or size mismatch");
  EXPECT_EQ(error_for({1, 0, 0, 0, 1, 1}), "Unknown PTP Config format or size mismatch");
  // 802.1AS needs at least 5 bytes
  EXPECT_EQ(error_for({1, 2, 0, 0}), "Unknown PTP Config format or size mismatch");
  EXPECT_EQ(error_for({1, 3, 0, 0}), "Unknown PTP Config format or size mismatch");
  // Characterization: the plain 802.1AS profile (1) and anything else is not understood, although
  // set_ptp_config() can send profile 1.
  EXPECT_EQ(error_for({1, 1, 0, 0, 1}), "Unknown PTP Config format or size mismatch");
  EXPECT_EQ(error_for({1, 4, 0, 0, 1}), "Unknown PTP Config format or size mismatch");
}

// ---- HTTP commands --------------------------------------------------------------------------

TEST_F(ScriptedHwTest, HttpCommandsNeedAnInitializedInterface)
{
  use(SensorModel::HESAI_PANDARAT128);
  // initialize_tcp_socket() has not run, so there is no HTTP client
  EXPECT_EQ(hw_->set_spin_speed_async_http(600), HesaiStatus::HTTP_CONNECTION_ERROR);
  EXPECT_EQ(hw_->set_ptp_config_sync_http(1, 0, 0, 1, 1, 0), HesaiStatus::HTTP_CONNECTION_ERROR);
  EXPECT_EQ(hw_->set_sync_angle_sync_http(1, 90), HesaiStatus::HTTP_CONNECTION_ERROR);
  bool called = false;
  EXPECT_EQ(
    hw_->get_lidar_monitor_async_http([&](const std::string &) { called = true; }),
    HesaiStatus::HTTP_CONNECTION_ERROR);
  EXPECT_FALSE(called);
  EXPECT_TRUE(sensor_.http_requests().empty());
}

TEST_F(ScriptedHwTest, SpinSpeedIsMappedToTheSensorKey)
{
  connect(SensorModel::HESAI_PANDAR40P);
  EXPECT_EQ(hw_->set_spin_speed_async_http(300), HesaiStatus::OK);
  EXPECT_EQ(hw_->set_spin_speed_async_http(600), HesaiStatus::OK);
  EXPECT_EQ(hw_->set_spin_speed_async_http(1200), HesaiStatus::OK);
  EXPECT_EQ(hw_->set_spin_speed_async_http(900), HesaiStatus::INVALID_RPM_ERROR);
  EXPECT_EQ(hw_->set_spin_speed_async_http(0), HesaiStatus::INVALID_RPM_ERROR);

  auto requests = sensor_.http_requests();
  ASSERT_EQ(requests.size(), 3U);
  const std::string prefix = "GET /pandar.cgi?action=set&object=lidar&key=spin_speed&value=";
  EXPECT_EQ(requests[0].rfind(prefix + "1 HTTP/1.1", 0), 0U) << requests[0];
  EXPECT_EQ(requests[1].rfind(prefix + "2 HTTP/1.1", 0), 0U) << requests[1];
  EXPECT_EQ(requests[2].rfind(prefix + "3 HTTP/1.1", 0), 0U) << requests[2];
}

TEST_F(ScriptedHwTest, HttpCommandsReportFailures)
{
  connect(SensorModel::HESAI_PANDARAT128);

  // Empty body
  sensor_.set_http_handler([](const std::string &) -> std::optional<std::string> {
    return "HTTP/1.1 200 OK\r\nContent-Length: 0\r\n\r\n";
  });
  EXPECT_EQ(hw_->set_spin_speed_async_http(600), HesaiStatus::HTTP_CONNECTION_ERROR);
  EXPECT_EQ(hw_->set_ptp_config_sync_http(1, 0, 0, 1, 1, 0), HesaiStatus::HTTP_CONNECTION_ERROR);
  EXPECT_EQ(hw_->set_sync_angle_sync_http(1, 90), HesaiStatus::HTTP_CONNECTION_ERROR);
  bool called = false;
  EXPECT_EQ(
    hw_->get_lidar_monitor_async_http([&](const std::string &) { called = true; }),
    HesaiStatus::HTTP_CONNECTION_ERROR);
  EXPECT_FALSE(called);

  // Connection closed without a response
  sensor_.set_http_handler(
    [](const std::string &) -> std::optional<std::string> { return std::nullopt; });
  EXPECT_EQ(hw_->set_spin_speed_async_http(600), HesaiStatus::HTTP_CONNECTION_ERROR);
  EXPECT_TRUE(logger_->contains("E", "HTTP set_spin_speed failed"));
  EXPECT_EQ(hw_->set_ptp_config_sync_http(1, 0, 0, 1, 1, 0), HesaiStatus::HTTP_CONNECTION_ERROR);
  EXPECT_TRUE(logger_->contains("E", "HTTP set_ptp_config failed"));
  EXPECT_EQ(hw_->set_sync_angle_sync_http(1, 90), HesaiStatus::HTTP_CONNECTION_ERROR);
  EXPECT_TRUE(logger_->contains("E", "HTTP set_sync_angle failed"));
  EXPECT_EQ(
    hw_->get_lidar_monitor_async_http([&](const std::string &) { called = true; }),
    HesaiStatus::HTTP_CONNECTION_ERROR);
  EXPECT_TRUE(logger_->contains("E", "HTTP get_lidar_monitor failed"));
  EXPECT_FALSE(called);
}

TEST_F(ScriptedHwTest, HttpCommandRequests)
{
  connect(SensorModel::HESAI_PANDARAT128);
  sensor_.set_http_handler([](const std::string &) -> std::optional<std::string> {
    return "HTTP/1.1 200 OK\r\nContent-Length: 7\r\n\r\n{\"a\":1}";
  });

  EXPECT_EQ(hw_->set_ptp_config_sync_http(2, 3, 1, 4, 5, 6), HesaiStatus::OK);
  EXPECT_EQ(hw_->set_sync_angle_sync_http(1, 90), HesaiStatus::OK);
  std::string monitor;
  EXPECT_EQ(
    hw_->get_lidar_monitor_async_http([&](const std::string & s) { monitor = s; }),
    HesaiStatus::OK);
  EXPECT_EQ(monitor, "{\"a\":1}");

  auto requests = sensor_.http_requests();
  ASSERT_EQ(requests.size(), 3U);
  EXPECT_EQ(
    requests[0].substr(0, requests[0].find(" HTTP/1.1")),
    "GET /pandar.cgi?action=set&object=lidar&key=ptp_configuration&value={\"Profile\": "
    "2,\"Domain\": 3,\"Network\": 1,\"LogAnnounceInterval\": 4,\"LogSyncInterval\": "
    "5,\"LogMinDelayReqInterval\": 6,\"tsn_switch\": 0}");
  EXPECT_EQ(
    requests[1].substr(0, requests[1].find(" HTTP/1.1")),
    "GET /pandar.cgi?action=set&object=lidar_sync&key=sync_angle&value={\"sync\": "
    "1,\"syncAngle\": 90}");
  EXPECT_EQ(
    requests[2].substr(0, requests[2].find(" HTTP/1.1")),
    "GET /pandar.cgi?action=get&object=lidar_monitor");
}

// ---- UDP data stream ------------------------------------------------------------------------

uint16_t free_udp_port()
{
  int fd = socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr));
  socklen_t len = sizeof(addr);
  getsockname(fd, reinterpret_cast<sockaddr *>(&addr), &len);
  close(fd);
  return ntohs(addr.sin_port);
}

void send_udp(uint16_t port, const Bytes & data)
{
  int fd = socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = htons(port);
  sendto(fd, data.data(), data.size(), 0, reinterpret_cast<sockaddr *>(&addr), sizeof(addr));
  close(fd);
}

TEST_F(ScriptedHwTest, PacketsAreForwardedToTheCallbackUntilStopped)
{
  use(SensorModel::HESAI_PANDARQT128);
  config_->host_ip = "127.0.0.1";
  config_->data_port = free_udp_port();

  std::mutex mutex;
  std::vector<Bytes> packets;
  EXPECT_EQ(
    hw_->register_scan_callback([&](std::vector<uint8_t> & buffer, const auto &) {
      std::lock_guard lock(mutex);
      packets.push_back(buffer);
    }),
    Status::OK);

  const auto wait_for = [&](size_t n) {
    for (int i = 0; i < 100; ++i) {
      {
        std::lock_guard lock(mutex);
        if (packets.size() >= n) return true;
      }
      std::this_thread::sleep_for(20ms);
    }
    return false;
  };

  EXPECT_EQ(hw_->sensor_interface_start(), Status::OK);
  send_udp(config_->data_port, {1, 2, 3});
  ASSERT_TRUE(wait_for(1));
  EXPECT_EQ(hw_->sensor_interface_stop(), Status::OK);

  // After a restart packets are received again
  EXPECT_EQ(hw_->sensor_interface_start(), Status::OK);
  send_udp(config_->data_port, {4, 5, 6, 7});
  ASSERT_TRUE(wait_for(2));
  EXPECT_EQ(hw_->sensor_interface_stop(), Status::OK);

  std::lock_guard lock(mutex);
  ASSERT_EQ(packets.size(), 2U);
  EXPECT_EQ(packets[0], (Bytes{1, 2, 3}));
  EXPECT_EQ(packets[1], (Bytes{4, 5, 6, 7}));
}

TEST_F(ScriptedHwTest, ReceiveCallbackForwardsBufferAndMetadata)
{
  use(SensorModel::HESAI_PANDARQT128);
  Bytes seen;
  std::optional<uint64_t> seen_timestamp;
  hw_->register_scan_callback([&](std::vector<uint8_t> & buffer, const auto & metadata) {
    seen = buffer;
    seen_timestamp = metadata.timestamp_ns;
  });
  Bytes buffer = {9, 8, 7};
  nebula::drivers::connections::UdpSocket::RxMetadata metadata{};
  metadata.timestamp_ns = 12345;
  hw_->receive_sensor_packet_callback(buffer, metadata);
  EXPECT_EQ(seen, (Bytes{9, 8, 7}));
  EXPECT_EQ(seen_timestamp, std::optional<uint64_t>(12345));
}

TEST_F(ScriptedHwTest, StoppingWithoutStartingIsHarmless)
{
  use(SensorModel::HESAI_PANDARQT128);
  EXPECT_EQ(hw_->sensor_interface_stop(), Status::OK);
}

TEST_F(ScriptedHwTest, StartingNeedsAConfiguration)
{
  HesaiHwInterface hw(logger_);
  EXPECT_EQ(hw.sensor_interface_start(), Status::SENSOR_CONFIG_ERROR);
}

TEST_F(ScriptedHwTest, StartingWithAnExcessiveBufferSizeThrows)
{
  use(SensorModel::HESAI_PANDARQT128);
  config_->host_ip = "127.0.0.1";
  config_->data_port = free_udp_port();
  config_->udp_socket_receive_buffer_size_bytes = static_cast<size_t>(INT32_MAX) + 1;

  // Characterization: the UsageError of the socket builder is not a SocketError, so it is not
  // converted into the std::runtime_error that suggests increasing net.core.rmem_max.
  EXPECT_THROW(hw_->sensor_interface_start(), nebula::drivers::connections::UsageError);
}

TEST_F(ScriptedHwTest, StartingJoinsTheMulticastGroup)
{
  use(SensorModel::HESAI_PANDARQT128);
  config_->host_ip = "127.0.0.1";
  config_->multicast_ip = "239.255.42.99";
  config_->data_port = free_udp_port();
  // Joining the group on the loopback interface can be refused by restricted environments, in
  // which case the failure must be a socket error and not something else
  try {
    EXPECT_EQ(hw_->sensor_interface_start(), Status::OK);
    EXPECT_EQ(hw_->sensor_interface_stop(), Status::OK);
  } catch (const nebula::drivers::connections::SocketError &) {
    SUCCEED();
  }

  config_->multicast_ip = "not-an-ip";
  EXPECT_THROW(hw_->sensor_interface_start(), nebula::drivers::connections::UsageError);
}

// ---- check_and_set_config ---------------------------------------------------------------------

struct DeviceState
{
  uint8_t return_mode = 2;  // dual (last, strongest)
  uint16_t rpm = 600;
  std::array<uint8_t, 4> dest_ip = {192, 168, 1, 10};
  uint16_t data_port = 2368;
  uint16_t gnss_port = 10110;
  uint16_t sync_angle_raw = 18000;
};

template <typename Internal>
Internal make_device_internal(const DeviceState & s)
{
  Internal raw{};
  raw.return_mode = s.return_mode;
  raw.spin_rate = s.rpm;
  std::copy(s.dest_ip.begin(), s.dest_ip.end(), raw.dest_ipaddr);
  raw.dest_LiDAR_udp_port = s.data_port;
  raw.dest_gps_udp_port = s.gnss_port;
  raw.sync_angle = s.sync_angle_raw;
  return raw;
}

std::shared_ptr<HesaiConfigBase> xt_device(const DeviceState & s = {})
{
  return std::make_shared<HesaiConfig_XT_40P_64_QT128>(
    make_device_internal<HesaiConfig_XT_40P_64_QT128::Internal>(s));
}

std::shared_ptr<HesaiConfigBase> ot_device(const DeviceState & s = {})
{
  return std::make_shared<HesaiConfig_OT128_AT128>(
    make_device_internal<HesaiConfig_OT128_AT128::Internal>(s));
}

class CheckAndSetConfigTest : public ScriptedHwTest
{
protected:
  void SetUp() override
  {
    // The sensor state that matches the default configuration
    sensor_.set_payload(g_ptc_command_get_ptp_config, {1, 2, 0, 1, 1});
    sensor_.set_payload(g_ptp_command_get_ptp_lock_offset, {50});
    sensor_.set_payload(g_ptc_command_get_high_resolution_mode, {0});
    sensor_.set_payload(g_ptc_command_get_up_close_blockage_detection, {0});
  }

  HesaiStatus run(const std::shared_ptr<HesaiConfigBase> & device)
  {
    return hw_->check_and_set_config(config_, device);
  }

  /// The commands received, in order
  std::vector<uint8_t> commands()
  {
    std::vector<uint8_t> out;
    for (const auto & r : sensor_.ptc_requests()) out.push_back(r.command);
    return out;
  }

  Bytes payload_of(uint8_t command)
  {
    auto requests = sensor_.ptc_requests(command);
    EXPECT_EQ(requests.size(), 1U) << "command " << static_cast<int>(command);
    return requests.empty() ? Bytes{} : requests.front().payload;
  }

  /// Whether a PTP configuration request is sent for the desired config and the sensor's current
  /// PTP configuration
  bool ptp_update_needed(const Bytes & current_ptp)
  {
    sensor_.clear_requests();
    sensor_.set_payload(g_ptc_command_get_ptp_config, current_ptp);
    EXPECT_EQ(run(xt_device()), Status::OK);
    return !sensor_.ptc_requests(g_ptc_command_set_ptp_config).empty();
  }
};

TEST_F(CheckAndSetConfigTest, NothingIsChangedWhenTheSensorMatches)
{
  connect(SensorModel::HESAI_PANDARXT32);
  EXPECT_EQ(run(xt_device()), Status::OK);

  // Characterization: the sync angle is sent every time for sensors other than the AT128, and the
  // clock source is always set to PTP for the XT32.
  EXPECT_EQ(
    commands(), (std::vector<uint8_t>{
                  g_ptc_command_set_sync_angle, g_ptc_command_set_clock_source,
                  g_ptc_command_get_ptp_config, g_ptp_command_get_ptp_lock_offset}));
  EXPECT_EQ(payload_of(g_ptc_command_set_sync_angle), (Bytes{1, 0, 180}));
  EXPECT_EQ(payload_of(g_ptc_command_set_clock_source), (Bytes{g_hesai_lidar_ptp_clock_source}));
}

TEST_F(CheckAndSetConfigTest, EverythingThatDiffersIsSet)
{
  connect(SensorModel::HESAI_PANDARXT32);
  DeviceState state;
  state.return_mode = 0;
  state.rpm = 300;
  state.dest_ip = {10, 0, 0, 1};
  state.sync_angle_raw = 9000;
  sensor_.set_payload(g_ptc_command_get_ptp_config, {1, 2, 0, 1, 0});
  sensor_.set_payload(g_ptp_command_get_ptp_lock_offset, {10});

  EXPECT_EQ(run(xt_device(state)), Status::OK);

  EXPECT_EQ(
    commands(),
    (std::vector<uint8_t>{
      g_ptc_command_set_return_mode, g_ptc_command_set_spin_rate, g_ptc_command_set_destination_ip,
      g_ptc_command_set_sync_angle, g_ptc_command_set_clock_source, g_ptc_command_get_ptp_config,
      g_ptc_command_set_ptp_config, g_ptp_command_get_ptp_lock_offset,
      g_ptp_command_set_ptp_lock_offset}));
  EXPECT_EQ(payload_of(g_ptc_command_set_return_mode), (Bytes{2}));
  EXPECT_EQ(payload_of(g_ptc_command_set_spin_rate), (Bytes{0x02, 0x58}));
  EXPECT_EQ(
    payload_of(g_ptc_command_set_destination_ip), (Bytes{192, 168, 1, 10, 0x09, 0x40, 0x27, 0x7E}));
  EXPECT_EQ(payload_of(g_ptc_command_set_sync_angle), (Bytes{1, 0, 180}));
  EXPECT_EQ(payload_of(g_ptc_command_set_ptp_config), (Bytes{2, 0, 1, 1}));
  EXPECT_EQ(payload_of(g_ptp_command_set_ptp_lock_offset), (Bytes{50}));

  EXPECT_TRUE(logger_->contains("I", "Current LiDAR return_mode"));
  EXPECT_TRUE(logger_->contains("I", "Current Configuration return_mode"));
  EXPECT_TRUE(logger_->contains("I", "current lidar rotation_speed: 300"));
  EXPECT_TRUE(logger_->contains("I", "current configuration rotation_speed: 600"));
  EXPECT_TRUE(logger_->contains("I", "Setting up spin rate via TCP.600"));
  EXPECT_TRUE(logger_->contains("I", "current lidar dest_ipaddr: 10.0.0.1"));
  EXPECT_TRUE(logger_->contains("I", "current configuration host_ip: 192.168.1.10"));
  EXPECT_TRUE(logger_->contains("I", "current lidar sync_angle: 90"));
  EXPECT_TRUE(logger_->contains("I", "current configuration sync_angle: 180"));
  EXPECT_TRUE(logger_->contains("I", "Trying to set Clock source to PTP"));
  EXPECT_TRUE(logger_->contains("I", "Trying to set PTP Config"));
  EXPECT_TRUE(logger_->contains("I", "changing sensor PTP lock offset from 10 to 50"));
  EXPECT_TRUE(logger_->contains("D", "GetAndCheckConfig(HesaiConfig) finished"));
}

TEST_F(CheckAndSetConfigTest, ReturnModeWithoutHardwareValueFallsBackToDual)
{
  connect(SensorModel::HESAI_PANDARXT32);
  // The XT32 has no hardware value for this mode
  config_->return_mode = ReturnMode::DUAL_FIRST;
  DeviceState state;
  state.return_mode = 0;
  EXPECT_EQ(run(xt_device(state)), Status::OK);

  EXPECT_TRUE(logger_->contains("E", "Invalid Return Mode for this sensor"));
  EXPECT_EQ(payload_of(g_ptc_command_set_return_mode), (Bytes{2}));
}

TEST_F(CheckAndSetConfigTest, ReturnModeIsSetToTheHardwareValueOfTheConfiguration)
{
  connect(SensorModel::HESAI_PANDARXT32);
  config_->return_mode = ReturnMode::FIRST;
  DeviceState state;
  state.return_mode = 2;
  EXPECT_EQ(run(xt_device(state)), Status::OK);
  EXPECT_EQ(payload_of(g_ptc_command_set_return_mode), (Bytes{3}));
}

TEST_F(CheckAndSetConfigTest, ReturnModeWithHardwareValueZeroIsSetAsIs)
{
  connect(SensorModel::HESAI_PANDARXT32);
  config_->return_mode = ReturnMode::LAST;  // hardware value 0
  DeviceState state;
  state.return_mode = 2;
  EXPECT_EQ(run(xt_device(state)), Status::OK);
  EXPECT_EQ(payload_of(g_ptc_command_set_return_mode), (Bytes{0}));
  EXPECT_FALSE(logger_->contains("E", "Invalid Return Mode"));
}

TEST_F(CheckAndSetConfigTest, UnsupportedModelThrowsWhenComparingReturnModes)
{
  connect(SensorModel::HESAI_PANDARXT32);
  config_->sensor_model = SensorModel::UNKNOWN;
  EXPECT_THROW(run(xt_device()), std::runtime_error);
}

TEST_F(CheckAndSetConfigTest, MulticastGroupReplacesTheHostAsDestination)
{
  connect(SensorModel::HESAI_PANDARXT32);
  config_->multicast_ip = "239.1.2.3";

  DeviceState state;
  state.dest_ip = {239, 1, 2, 3};
  EXPECT_EQ(run(xt_device(state)), Status::OK);
  EXPECT_TRUE(sensor_.ptc_requests(g_ptc_command_set_destination_ip).empty());

  // The host address does not match the multicast group the sensor should send to
  EXPECT_EQ(run(xt_device()), Status::OK);
  EXPECT_EQ(
    payload_of(g_ptc_command_set_destination_ip), (Bytes{239, 1, 2, 3, 0x09, 0x40, 0x27, 0x7E}));
}

TEST_F(CheckAndSetConfigTest, PortMismatchesTriggerTheDestinationUpdate)
{
  connect(SensorModel::HESAI_PANDARXT32);

  DeviceState data_port;
  data_port.data_port = 9999;
  EXPECT_EQ(run(xt_device(data_port)), Status::OK);
  EXPECT_EQ(sensor_.ptc_requests(g_ptc_command_set_destination_ip).size(), 1U);
  EXPECT_TRUE(logger_->contains("I", "current lidar dest_LiDAR_udp_port: 9999"));
  EXPECT_TRUE(logger_->contains("I", "current configuration data_port: 2368"));

  sensor_.clear_requests();
  DeviceState gnss_port;
  gnss_port.gnss_port = 1;
  EXPECT_EQ(run(xt_device(gnss_port)), Status::OK);
  EXPECT_EQ(sensor_.ptc_requests(g_ptc_command_set_destination_ip).size(), 1U);
  EXPECT_TRUE(logger_->contains("I", "current lidar dest_gps_udp_port: 1"));
  EXPECT_TRUE(logger_->contains("I", "current configuration gnss_port: 10110"));
}

TEST_F(CheckAndSetConfigTest, OldSensorsSetTheSpinRateViaHttp)
{
  connect(SensorModel::HESAI_PANDAR40P);
  DeviceState state;
  state.rpm = 1200;
  state.return_mode = 2;
  EXPECT_EQ(run(xt_device(state)), Status::OK);

  EXPECT_TRUE(sensor_.ptc_requests(g_ptc_command_set_spin_rate).empty());
  auto http = sensor_.http_requests();
  ASSERT_EQ(http.size(), 1U);
  EXPECT_EQ(
    http[0].substr(0, http[0].find(" HTTP/1.1")),
    "GET /pandar.cgi?action=set&object=lidar&key=spin_speed&value=2");
  // The 40P also gets its clock source switched to PTP, but has no PTP lock offset
  EXPECT_FALSE(sensor_.ptc_requests(g_ptc_command_set_clock_source).empty());
  EXPECT_TRUE(sensor_.ptc_requests(g_ptp_command_get_ptp_lock_offset).empty());
}

TEST_F(CheckAndSetConfigTest, PtpConfigIsUpdatedOnlyWhenItDiffers)
{
  connect(SensorModel::HESAI_PANDARXT32);

  // desired: 802.1AS automotive, domain 0, L2, TSN
  EXPECT_FALSE(ptp_update_needed({1, 2, 0, 1, 1}));
  EXPECT_TRUE(ptp_update_needed({1, 2, 1, 1, 1}));  // domain
  EXPECT_TRUE(ptp_update_needed({1, 2, 0, 0, 1}));  // transport
  EXPECT_TRUE(ptp_update_needed({1, 2, 0, 1, 0}));  // switch type
  EXPECT_TRUE(ptp_update_needed({1, 3, 0, 1, 1}));  // profile

  // desired: 1588v2 over UDP with the default intervals (1, 1, 0)
  config_->ptp_profile = PtpProfile::IEEE_1588v2;
  config_->ptp_transport_type = PtpTransportType::UDP_IP;
  EXPECT_FALSE(ptp_update_needed({1, 0, 0, 0, 1, 1, 0}));
  EXPECT_FALSE(ptp_update_needed({1, 0, 0, 0, 1, 1, 0, 0}));
  EXPECT_TRUE(ptp_update_needed({1, 0, 0, 0, 2, 1, 0}));  // announce interval
  EXPECT_TRUE(ptp_update_needed({1, 0, 0, 0, 1, 2, 0}));  // sync interval
  EXPECT_TRUE(ptp_update_needed({1, 0, 0, 0, 1, 1, 1}));  // min delay interval
  EXPECT_TRUE(ptp_update_needed({1, 2, 0, 0, 1}));        // profile (sensor has automotive)
  EXPECT_EQ(
    sensor_.ptc_requests(g_ptc_command_set_ptp_config).back().payload,
    (Bytes{
      0, 0, 0, g_ptp_log_announce_interval, g_ptp_sync_interval, g_ptp_log_min_delay_interval}));

  // desired: the profile numbered 3, which is handled like 802.1AS automotive
  config_->ptp_profile = PtpProfile::UNKNOWN_PROFILE;
  config_->ptp_transport_type = PtpTransportType::L2;
  EXPECT_FALSE(ptp_update_needed({1, 3, 0, 1, 1}));
  EXPECT_TRUE(ptp_update_needed({1, 3, 0, 1, 0}));
}

TEST_F(CheckAndSetConfigTest, PlainIeee8021asProfileCannotBeVerified)
{
  connect(SensorModel::HESAI_PANDARXT32);
  config_->ptp_profile = PtpProfile::IEEE_802_1AS;

  // A sensor with another profile is reconfigured
  EXPECT_TRUE(ptp_update_needed({1, 2, 0, 1, 1}));

  // Characterization: when the sensor is already on the plain 802.1AS profile (1), its response
  // is not understood by get_ptp_config(), which makes check_and_set_config() throw.
  sensor_.set_payload(g_ptc_command_get_ptp_config, {1, 1, 0, 1, 1});
  EXPECT_THROW(run(xt_device()), std::runtime_error);
}

TEST_F(CheckAndSetConfigTest, Ot128UsesTheAutomotiveProfileNumberAndConfiguresItsModes)
{
  connect(SensorModel::HESAI_PANDAR128_E4X);
  config_->hires_mode = false;

  // The sensor reports profile 3 for the automotive profile
  sensor_.set_payload(g_ptc_command_get_ptp_config, {1, 3, 0, 1, 1});
  sensor_.set_payload(g_ptc_command_get_high_resolution_mode, {1});
  sensor_.set_payload(g_ptc_command_get_up_close_blockage_detection, {0});
  config_->blockage_mask_horizontal_bin_size_mdeg = 100;
  EXPECT_EQ(run(ot_device()), Status::OK);

  // No clock source change for the OT128, no PTP update (profile 3 is the one wanted), lock offset
  // matches
  EXPECT_EQ(
    commands(),
    (std::vector<uint8_t>{
      g_ptc_command_set_sync_angle, g_ptc_command_get_ptp_config, g_ptp_command_get_ptp_lock_offset,
      g_ptc_command_get_high_resolution_mode, g_ptc_command_set_high_resolution_mode,
      g_ptc_command_get_up_close_blockage_detection,
      g_ptc_command_set_up_close_blockage_detection}));
  EXPECT_EQ(payload_of(g_ptc_command_set_high_resolution_mode), (Bytes{0}));
  EXPECT_EQ(payload_of(g_ptc_command_set_up_close_blockage_detection), (Bytes{1}));
  EXPECT_TRUE(logger_->contains("I", "current lidar hires_mode: 1"));
  EXPECT_TRUE(logger_->contains("I", "current configuration hires_mode: 0"));
  EXPECT_TRUE(logger_->contains("I", "Setting hires_mode via TCP."));
  EXPECT_TRUE(logger_->contains("I", "current lidar up_close_blockage_detection: 0"));
  EXPECT_TRUE(logger_->contains("I", "current configuration up_close_blockage_detection: 1"));
}

TEST_F(CheckAndSetConfigTest, Ot128LeavesMatchingModesAndDisablesBlockageDetection)
{
  connect(SensorModel::HESAI_PANDAR128_E4X);
  config_->hires_mode = true;
  sensor_.set_payload(g_ptc_command_get_ptp_config, {1, 3, 0, 1, 1});
  sensor_.set_payload(g_ptc_command_get_high_resolution_mode, {1});
  sensor_.set_payload(g_ptc_command_get_up_close_blockage_detection, {1});
  config_->blockage_mask_horizontal_bin_size_mdeg = 100;
  EXPECT_EQ(run(ot_device()), Status::OK);
  EXPECT_TRUE(sensor_.ptc_requests(g_ptc_command_set_high_resolution_mode).empty());
  EXPECT_TRUE(sensor_.ptc_requests(g_ptc_command_set_up_close_blockage_detection).empty());

  // Blockage detection is on, but the blockage mask is not configured
  config_->blockage_mask_horizontal_bin_size_mdeg.reset();
  EXPECT_EQ(run(ot_device()), Status::OK);
  EXPECT_EQ(payload_of(g_ptc_command_set_up_close_blockage_detection), (Bytes{0}));
  EXPECT_TRUE(sensor_.ptc_requests(g_ptc_command_set_high_resolution_mode).empty());

  // A sensor with the plain automotive number 2 is updated, with the OT128 number 3
  sensor_.set_payload(g_ptc_command_get_ptp_config, {1, 2, 0, 1, 1});
  EXPECT_EQ(run(ot_device()), Status::OK);
  EXPECT_EQ(payload_of(g_ptc_command_set_ptp_config), (Bytes{3, 0, 1, 1}));
}

TEST_F(CheckAndSetConfigTest, At128ConfiguresSyncAndPtpViaHttp)
{
  connect(SensorModel::HESAI_PANDARAT128);
  EXPECT_EQ(run(ot_device()), Status::OK);

  EXPECT_TRUE(sensor_.ptc_requests().empty());
  auto http = sensor_.http_requests();
  ASSERT_EQ(http.size(), 2U);
  EXPECT_EQ(
    http[0].substr(0, http[0].find(" HTTP/1.1")),
    "GET /pandar.cgi?action=set&object=lidar_sync&key=sync_angle&value={\"sync\": "
    "1,\"syncAngle\": 180}");
  EXPECT_EQ(
    http[1].substr(0, http[1].find(" HTTP/1.1")),
    "GET /pandar.cgi?action=set&object=lidar&key=ptp_configuration&value={\"Profile\": "
    "2,\"Domain\": 0,\"Network\": 1,\"LogAnnounceInterval\": 1,\"LogSyncInterval\": "
    "1,\"LogMinDelayReqInterval\": 0,\"tsn_switch\": 0}");
  EXPECT_TRUE(logger_->contains("I", "Trying to set SyncAngle via HTTP"));
  EXPECT_TRUE(logger_->contains("I", "via HTTP"));
}

TEST_F(CheckAndSetConfigTest, At128SetsTheSpinRateViaPtc)
{
  connect(SensorModel::HESAI_PANDARAT128);
  DeviceState state;
  state.rpm = 1200;
  EXPECT_EQ(run(ot_device(state)), Status::OK);
  EXPECT_EQ(payload_of(g_ptc_command_set_spin_rate), (Bytes{0x02, 0x58}));
  EXPECT_TRUE(sensor_.ptc_requests(g_ptc_command_set_sync_angle).empty());
}

TEST_F(CheckAndSetConfigTest, FullCheckConfiguresTheLidarRangeToo)
{
  connect(SensorModel::HESAI_PANDARXT32);
  sensor_.set_payload(
    g_ptc_command_get_config_info, Bytes(sizeof(HesaiConfig_XT_40P_64_QT128::Internal), 0));

  // Range that matches the configuration (0 to 360 degrees)
  sensor_.set_payload(g_ptc_command_get_lidar_range, {0, 0x00, 0x00, 0x0E, 0x10});
  EXPECT_EQ(hw_->check_and_set_config(), Status::OK);
  EXPECT_EQ(sensor_.ptc_requests(g_ptc_command_get_lidar_range).size(), 1U);
  EXPECT_TRUE(sensor_.ptc_requests(g_ptc_command_set_lidar_range).empty());
  // The all-zero sensor configuration differs from the wanted one in many places
  EXPECT_FALSE(sensor_.ptc_requests(g_ptc_command_set_spin_rate).empty());

  // Range that does not match
  sensor_.clear_requests();
  sensor_.set_payload(g_ptc_command_get_lidar_range, {0, 0x00, 0x64, 0x0E, 0x10});
  EXPECT_EQ(hw_->check_and_set_config(), Status::OK);
  EXPECT_EQ(payload_of(g_ptc_command_set_lidar_range), (Bytes{0, 0, 0, 0x0E, 0x10}));
}

TEST_F(CheckAndSetConfigTest, FullCheckSkipsTheLidarRangeOnSensorsWithoutIt)
{
  for (auto model :
       {SensorModel::HESAI_PANDARAT128, SensorModel::HESAI_AT128P, SensorModel::HESAI_PANDAR64}) {
    SCOPED_TRACE(static_cast<int>(model));
    connect(model);
    sensor_.set_payload(
      g_ptc_command_get_config_info, Bytes(sizeof(HesaiConfig_OT128_AT128::Internal), 0));
    EXPECT_EQ(hw_->check_and_set_config(), Status::OK);
    EXPECT_TRUE(sensor_.ptc_requests(g_ptc_command_get_lidar_range).empty());
    EXPECT_FALSE(sensor_.ptc_requests(g_ptc_command_get_config_info).empty());
    sensor_.clear_requests();
  }
}

TEST_F(CheckAndSetConfigTest, LidarRangeIsOnlySetWhenItDiffers)
{
  connect(SensorModel::HESAI_PANDARXT32);
  config_->cloud_min_angle = 30;
  config_->cloud_max_angle = 200;

  const auto range = [](uint8_t method, uint16_t start, uint16_t end) {
    HesaiLidarRangeAll r{};
    r.method = method;
    r.start = start;
    r.end = end;
    return r;
  };

  EXPECT_EQ(
    hw_->check_and_set_config(config_, range(0, 300, 2000)), Status::WAITING_FOR_SENSOR_RESPONSE);
  EXPECT_TRUE(sensor_.ptc_requests().empty());

  // Start differs
  EXPECT_EQ(
    hw_->check_and_set_config(config_, range(0, 0, 2000)), Status::WAITING_FOR_SENSOR_RESPONSE);
  EXPECT_TRUE(logger_->contains("I", "current lidar range.start: 0"));
  EXPECT_TRUE(logger_->contains("I", "current configuration cloud_min_angle: 30"));
  EXPECT_EQ(payload_of(g_ptc_command_set_lidar_range), (Bytes{0, 0x01, 0x2C, 0x07, 0xD0}));

  // End differs
  sensor_.clear_requests();
  EXPECT_EQ(
    hw_->check_and_set_config(config_, range(0, 300, 1999)), Status::WAITING_FOR_SENSOR_RESPONSE);
  EXPECT_TRUE(logger_->contains("I", "current lidar range.end: 1999"));
  EXPECT_TRUE(logger_->contains("I", "current configuration cloud_max_angle: 200"));
  EXPECT_EQ(payload_of(g_ptc_command_set_lidar_range), (Bytes{0, 0x01, 0x2C, 0x07, 0xD0}));

  // A method other than "all channels" is always overwritten
  sensor_.clear_requests();
  EXPECT_EQ(
    hw_->check_and_set_config(config_, range(1, 300, 2000)), Status::WAITING_FOR_SENSOR_RESPONSE);
  EXPECT_EQ(payload_of(g_ptc_command_set_lidar_range), (Bytes{0, 0x01, 0x2C, 0x07, 0xD0}));
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// Parsing and formatting of the PTC command responses (hesai_cmd_response.hpp).
// These structs are overlaid on bytes that arrive from the sensor, so the tests build them from
// raw big-endian fields and check the decoded values and the handling of unknown enum values.
// ---------------------------------------------------------------------------------------------

namespace
{

template <typename T>
std::string stream_to_string(const T & value)
{
  std::ostringstream ss;
  ss << value;
  return ss.str();
}

template <size_t N>
void set_text(char (&dst)[N], const std::string & text)
{
  ASSERT_LT(text.size(), N);
  std::copy(text.begin(), text.end(), dst);
}

template <typename Internal>
void fill_common_inventory(Internal & raw)
{
  set_text(raw.sn, "SN-0001");
  set_text(raw.date_of_manufacture, "2024-05-06");
  const uint8_t mac[6] = {0x00, 0x0a, 0xff, 0x10, 0x02, 0xb3};
  std::copy(std::begin(mac), std::end(mac), raw.mac);
  set_text(raw.sw_ver, "1.2.3");
  set_text(raw.hw_ver, "4.5");
  set_text(raw.control_fw_ver, "ctl-7");
  set_text(raw.sensor_fw_ver, "sns-8");
}

template <typename Raw>
void fill_temperatures(Raw & raw, size_t count)
{
  // Distinct non-zero raw values (0.01 deg units): a zero would hide a wrong scale or index.
  for (size_t i = 0; i < count; ++i) {
    raw.temperature[i] = static_cast<int32_t>((10 + i) * 100);
  }
}

void expect_temperatures_in_order(const nlohmann::ordered_json & temperature, size_t count)
{
  ASSERT_EQ(temperature.size(), count);
  size_t i = 0;
  for (const auto & [name, value] : temperature.items()) {
    EXPECT_EQ(value, std::to_string(10 + i) + ".000000 deg") << name;
    ++i;
  }
}

}  // namespace

TEST(TestHesaiCmdResponsePtp, ClockIdentityIsFormattedAsDottedHex)
{
  nebula::PtpTlvClockIdentity id{{0x00, 0x1b, 0x21, 0xff, 0xfe, 0xaa, 0xbb, 0x0c}};
  EXPECT_EQ(id.to_json(), "001b21.fffe.aabb0c");
}

TEST(TestHesaiCmdResponsePtp, PortIdentityDecodesBigEndianPortNumber)
{
  nebula::PtpTlvPortIdentity port{};
  port.clock_id = nebula::PtpTlvClockIdentity{{1, 2, 3, 4, 5, 6, 7, 8}};
  port.port_number = 0x0102;

  auto json = port.to_json();
  EXPECT_EQ(json["clock_id"], "010203.0405.060708");
  EXPECT_EQ(json["port_number"], 0x0102);
}

TEST(TestHesaiCmdResponsePtp, PortDataSetKeepsSignedIntervals)
{
  nebula::PtpTlvPortDataSet data{};
  data.portState = 9;
  data.logMinDelayReqInterval = -3;
  data.peerMeanPathDelay = -1234567890123LL;
  data.logAnnounceInterval = -128;
  data.announceReceiptTimeout = 255;
  data.logSyncInterval = 127;
  data.delayMechanism = 1;
  data.logMinPdelayReqInterval = -1;
  data.versionNumber = 2;

  auto json = data.to_json();
  EXPECT_EQ(json["portState"], 9);
  EXPECT_EQ(json["logMinDelayReqInterval"], -3);
  EXPECT_EQ(json["peerMeanPathDelay"], -1234567890123LL);
  EXPECT_EQ(json["logAnnounceInterval"], -128);
  EXPECT_EQ(json["announceReceiptTimeout"], 255);
  EXPECT_EQ(json["logSyncInterval"], 127);
  EXPECT_EQ(json["delayMechanism"], 1);
  EXPECT_EQ(json["logMinPdelayReqInterval"], -1);
  EXPECT_EQ(json["versionNumber"], 2);
}

TEST(TestHesaiCmdResponsePtp, GmPhaseChangeIsZeroPaddedHex)
{
  nebula::PtpTlvGmPhaseChange change{};
  change.msb = 0x0001;
  change.lsb = 0x00000000000000ffULL;
  change.frac = 0xabcd;
  EXPECT_EQ(change.to_json(), "0x000100000000000000ff.abcd");
}

TEST(TestHesaiCmdResponsePtp, TimeStatusNpCombinesAllFields)
{
  nebula::PtpTlvTimeStatusNp status{};
  status.master_offset = -42;
  status.ingress_time = 1000000000123LL;
  status.cumulativeScaledRateOffset = -5;
  status.scaledLastGmPhaseChange = 6;
  status.gmTimeBaseIndicator = 7;
  status.gmPresent = 1;
  status.gmIdentity = nebula::PtpTlvClockIdentity{{0, 0, 0, 0, 0, 0, 0, 1}};

  auto json = status.to_json();
  EXPECT_EQ(json["master_offset"], -42);
  EXPECT_EQ(json["ingress_time"], 1000000000123LL);
  EXPECT_EQ(json["cumulativeScaledRateOffset"], -5);
  EXPECT_EQ(json["scaledLastGmPhaseChange"], 6);
  EXPECT_EQ(json["gmTimeBaseIndicator"], 7);
  EXPECT_EQ(json["lastGmPhaseChange"], "0x00000000000000000000.0000");
  EXPECT_EQ(json["gmPresent"], 1);
  EXPECT_EQ(json["gmIdentity"], "000000.0000.000001");
}

TEST(TestHesaiCmdResponsePtp, GrandmasterSettingsPrintSignedFlagsAsNumbers)
{
  nebula::HesaiPtpTlvGrandmasterSettingsNp settings{};
  settings.clockQuality = 0x01020304;
  settings.utc_offset = -37;
  settings.time_flags = -1;
  settings.time_source = 0x20;

  auto json = settings.to_json();
  EXPECT_EQ(json["clockQuality"], 0x01020304);
  EXPECT_EQ(json["utc_offset"], -37);
  EXPECT_EQ(json["time_flags"], -1);
  EXPECT_EQ(json["time_source"], 0x20);
}

TEST(TestHesaiCmdResponsePtp, DiagStatusStreamsDecodedValues)
{
  nebula::HesaiPtpDiagStatus status{};
  status.master_offset = -100;
  status.ptp_state = 3;
  status.elapsed_millisec = 4500;
  EXPECT_EQ(stream_to_string(status), "master_offset: -100, ptp_state: 3, elapsed_millisec: 4500");
}

TEST(TestHesaiCmdResponseInventory, Ot128ReportsAllFields)
{
  nebula::HesaiInventory_OT128::Internal raw{};
  fill_common_inventory(raw);
  set_text(raw.pn, "OT128-PN");
  set_text(raw.customer_pn, "CUSTOM-PN");
  raw.zero_angle_offset = -300;
  raw.product_model = 42;
  raw.motor_type = 1;
  raw.num_of_lines = 128;
  raw.customer_pn_enable = 1;

  nebula::HesaiInventory_OT128 inventory(raw);
  EXPECT_EQ(inventory.model_number(), 42);

  auto json = inventory.to_json();
  EXPECT_EQ(json["sn"], "SN-0001");
  EXPECT_EQ(json["date_of_manufacture"], "2024-05-06");
  EXPECT_EQ(json["mac"], "00:0a:ff:10:02:b3");
  EXPECT_EQ(json["sw_ver"], "1.2.3");
  EXPECT_EQ(json["hw_ver"], "4.5");
  EXPECT_EQ(json["control_fw_ver"], "ctl-7");
  EXPECT_EQ(json["sensor_fw_ver"], "sns-8");
  EXPECT_EQ(json["zero_angle_offset"], -300);
  EXPECT_EQ(json["model"], "OT128");
  EXPECT_EQ(json["motor_type"], "bidirectional");
  EXPECT_EQ(json["num_of_lines"], 128);
  EXPECT_EQ(json["pn"], "OT128-PN");
  EXPECT_EQ(json["customer_pn"], "CUSTOM-PN");

  const auto text = stream_to_string(static_cast<const nebula::HesaiInventoryBase &>(inventory));
  EXPECT_NE(text.find("sn: SN-0001"), std::string::npos);
  EXPECT_NE(text.find("model: OT128"), std::string::npos);
}

TEST(TestHesaiCmdResponseInventory, Ot128OmitsCustomerPnUnlessEnabled)
{
  nebula::HesaiInventory_OT128::Internal raw{};
  fill_common_inventory(raw);
  set_text(raw.customer_pn, "CUSTOM-PN");
  raw.customer_pn_enable = 0;

  EXPECT_FALSE(nebula::HesaiInventory_OT128(raw).to_json().contains("customer_pn"));
}

TEST(TestHesaiCmdResponseInventory, ModelNumbersMapToNamesAndUnknownValuesAreReported)
{
  const std::vector<std::pair<uint8_t, std::string>> expected = {
    {0, "Pandar40P"},    {2, "Pandar64"},          {3, "Pandar128"},      {15, "PandarQT"},
    {17, "Pandar40M"},   {20, "PandarMind(PM64)"}, {25, "PandarXT32"},    {26, "PandarXT16"},
    {32, "QT128C2X"},    {38, "PandarXT32M"},      {40, "PandarAT128"},   {42, "OT128"},
    {48, "PandarAT128"}, {1, "Unknown(1)"},        {255, "Unknown(255)"},
  };

  for (const auto & [model, name] : expected) {
    nebula::HesaiInventory_XT16_32_40P::Internal raw{};
    raw.product_model = model;
    EXPECT_EQ(nebula::HesaiInventory_XT16_32_40P(raw).to_json()["model"], name)
      << "model " << static_cast<int>(model);
  }
}

TEST(TestHesaiCmdResponseInventory, MotorTypeFallsBackToUnknown)
{
  const std::vector<std::pair<uint8_t, std::string>> expected = {
    {0, "unidirectional"}, {1, "bidirectional"}, {2, "unknown"}, {255, "unknown"}};

  for (const auto & [motor_type, name] : expected) {
    nebula::HesaiInventory_XT16_32_40P::Internal raw{};
    raw.motor_type = motor_type;
    EXPECT_EQ(nebula::HesaiInventory_XT16_32_40P(raw).to_json()["motor_type"], name);
  }
}

TEST(TestHesaiCmdResponseInventory, Xt16ReportsZeroAngleOffsetAndLines)
{
  nebula::HesaiInventory_XT16_32_40P::Internal raw{};
  raw.zero_angle_offset = 12;
  raw.product_model = 26;
  raw.num_of_lines = 16;

  nebula::HesaiInventory_XT16_32_40P inventory(raw);
  EXPECT_EQ(inventory.model_number(), 26);
  auto json = inventory.to_json();
  EXPECT_EQ(json["zero_angle_offset"], 12);
  EXPECT_EQ(json["model"], "PandarXT16");
  EXPECT_EQ(json["num_of_lines"], 16);
}

TEST(TestHesaiCmdResponseInventory, Qt128ReportsBothAngleOffsetsAndPartNumber)
{
  nebula::HesaiInventory_QT128::Internal raw{};
  set_text(raw.pn, "QT128-PN");
  raw.zero_angle_offset = 100;
  raw.angle_offset_cc = -100;
  raw.product_model = 32;
  raw.motor_type = 0;
  raw.num_of_lines = 128;

  nebula::HesaiInventory_QT128 inventory(raw);
  EXPECT_EQ(inventory.model_number(), 32);
  auto json = inventory.to_json();
  EXPECT_EQ(json["zero_angle_offset"], 100);
  EXPECT_EQ(json["zero_angle_offset_cc"], -100);
  EXPECT_EQ(json["model"], "QT128C2X");
  EXPECT_EQ(json["motor_type"], "unidirectional");
  EXPECT_EQ(json["pn"], "QT128-PN");
}

TEST(TestHesaiCmdResponseInventory, At128ReportsFpgaInfoAndCorrectionFlags)
{
  nebula::HesaiInventory_AT128::Internal raw{};
  set_text(raw.fpga_para_ver, "para-1");
  set_text(raw.fpga_cfg_ver, "cfg-2");
  set_text(raw.fpga_para_sha, "para-sha");
  set_text(raw.fpga_cfg_sha, "cfg-sha");
  raw.product_model = 40;
  raw.motor_correction_flag = 1;
  raw.encoder_disk_correction_flag = 0;

  nebula::HesaiInventory_AT128 inventory(raw);
  EXPECT_EQ(inventory.model_number(), 40);
  auto json = inventory.to_json();
  EXPECT_EQ(json["fpga_para_ver"], "para-1");
  EXPECT_EQ(json["fpga_cfg_ver"], "cfg-2");
  EXPECT_EQ(json["fpga_para_sha"], "para-sha");
  EXPECT_EQ(json["fpga_cfg_sha"], "cfg-sha");
  EXPECT_EQ(json["model"], "PandarAT128");
  EXPECT_EQ(json["motor_correction_flag"], "finished");
  EXPECT_EQ(json["encoder_disk_correction_flag"], "not finished");
}

TEST(TestHesaiCmdResponseInventory, At128pCopiesCommonFieldsIntoTheBaseView)
{
  nebula::HesaiInventory_AT128P::Internal raw{};
  set_text(raw.sn, "AT-SN");
  set_text(raw.sw_ver, "9.9");
  set_text(raw.hw_ver, "8.8");
  set_text(raw.control_fw_ver, "c");
  set_text(raw.sensor_fw_ver, "s");
  set_text(raw.date_of_manufacture, "2025-01-02");
  const uint8_t mac[6] = {1, 2, 3, 4, 5, 6};
  std::copy(std::begin(mac), std::end(mac), raw.mac);
  set_text(raw.fpga_para_ver, "fp");
  raw.product_model = 0;
  raw.encoder_disk_correction_flag = 1;

  nebula::HesaiInventory_AT128P inventory(raw);
  const auto & base = inventory.get();
  EXPECT_STREQ(base.sn, "AT-SN");
  EXPECT_STREQ(base.sw_ver, "9.9");
  EXPECT_STREQ(base.date_of_manufacture, "2025-01-02");
  EXPECT_EQ(base.mac[5], 6);

  auto json = inventory.to_json();
  EXPECT_EQ(json["mac"], "01:02:03:04:05:06");
  EXPECT_EQ(json["fpga_para_ver"], "fp");
  EXPECT_EQ(json["product_model"], 0);
  EXPECT_EQ(json["motor_correction_flag"], "not finished");
  EXPECT_EQ(json["encoder_disk_correction_flag"], "finished");
}

namespace
{

template <typename Config>
void fill_common_config(typename Config::Internal & raw)
{
  const uint8_t ip[4] = {192, 168, 1, 201};
  const uint8_t mask[4] = {255, 255, 255, 0};
  const uint8_t gateway[4] = {192, 168, 1, 1};
  const uint8_t dest[4] = {192, 168, 1, 100};
  std::copy(std::begin(ip), std::end(ip), raw.ipaddr);
  std::copy(std::begin(mask), std::end(mask), raw.mask);
  std::copy(std::begin(gateway), std::end(gateway), raw.gateway);
  std::copy(std::begin(dest), std::end(dest), raw.dest_ipaddr);
  raw.dest_LiDAR_udp_port = 2368;
  raw.dest_gps_udp_port = 10110;
  raw.spin_rate = 600;
  raw.start_angle = 30;
  raw.stop_angle = 150;
  raw.clock_source = 1;
  raw.udp_seq = 1;
  raw.trigger_method = 0;
  raw.return_mode = 0x39;
  raw.standby_mode = 1;
  raw.motor_status = 2;
  raw.vlan_flag = 1;
  raw.vlan_id = 4094;
}

}  // namespace

TEST(TestHesaiCmdResponseConfig, Ot128ConfigDecodesAddressesPortsAndSensorSpecificFields)
{
  nebula::HesaiConfig_OT128_AT128::Internal raw{};
  fill_common_config<nebula::HesaiConfig_OT128_AT128>(raw);
  raw.gps_nmea_sentence = 1;
  raw.noise_filtering = 1;
  raw.reflectivity_mapping = 2;

  nebula::HesaiConfig_OT128_AT128 config(raw);
  auto json = config.to_json();
  EXPECT_EQ(json["ipaddr"], "192.168.1.201");
  EXPECT_EQ(json["mask"], "255.255.255.0");
  EXPECT_EQ(json["gateway"], "192.168.1.1");
  EXPECT_EQ(json["dest_ipaddr"], "192.168.1.100");
  EXPECT_EQ(json["dest_LiDAR_udp_port"], 2368);
  EXPECT_EQ(json["dest_gps_udp_port"], 10110);
  EXPECT_EQ(json["spin_rate"], "600 RPM");
  EXPECT_EQ(json["start_angle"], 30);
  EXPECT_EQ(json["stop_angle"], 150);
  EXPECT_EQ(json["return_mode"], 0x39);
  EXPECT_EQ(json["vlan_id"], 4094);
  EXPECT_EQ(json["gps_nmea_sentence"], 1);
  EXPECT_EQ(json["noise_filtering"], 1);
  EXPECT_EQ(json["reflectivity_mapping"], 2);
  EXPECT_FALSE(json.contains("clock_data_fmt"));

  const auto text = stream_to_string(static_cast<const nebula::HesaiConfigBase &>(config));
  EXPECT_NE(text.find("ipaddr: 192.168.1.201\n"), std::string::npos);
  EXPECT_NE(text.find("spin_rate: 600 RPM\n"), std::string::npos);
}

TEST(TestHesaiCmdResponseConfig, Qt128ConfigReportsClockDataFormat)
{
  nebula::HesaiConfig_XT_40P_64_QT128::Internal raw{};
  fill_common_config<nebula::HesaiConfig_XT_40P_64_QT128>(raw);
  raw.clock_data_fmt = 3;

  auto json = nebula::HesaiConfig_XT_40P_64_QT128(raw).to_json();
  EXPECT_EQ(json["clock_data_fmt"], 3);
  EXPECT_FALSE(json.contains("gps_nmea_sentence"));
}

TEST(TestHesaiCmdResponseConfig, MaximumByteValuesAreNotTreatedAsSigned)
{
  nebula::HesaiConfig_OT128_AT128::Internal raw{};
  std::fill(std::begin(raw.ipaddr), std::end(raw.ipaddr), 255);
  raw.spin_rate = 0xffff;

  auto json = nebula::HesaiConfig_OT128_AT128(raw).to_json();
  EXPECT_EQ(json["ipaddr"], "255.255.255.255");
  EXPECT_EQ(json["spin_rate"], "65535 RPM");
}

TEST(TestHesaiCmdResponseStatus, Qt128StatusUsesQt128TemperatureNames)
{
  nebula::HesaiLidarStatusQT128::Internal raw{};
  raw.system_uptime = 3600;
  raw.motor_speed = 600;
  fill_temperatures(raw, 9);
  raw.temperature[0] = 2550;
  raw.temperature[2] = -1000;
  raw.temperature[8] = 4000;
  raw.startup_times = 12;
  raw.total_operation_time = 345;
  raw.ptp_status = 2;

  nebula::HesaiLidarStatusQT128 status(raw);
  auto json = status.to_json();
  EXPECT_EQ(json["system_uptime"], "3600 s");
  EXPECT_EQ(json["motor_speed"], "600 RPM");
  EXPECT_EQ(json["temperature"]["Bottom circuit board T1 temperature"], "25.500000 deg");
  EXPECT_EQ(json["temperature"]["Internal temperature"], "-10.000000 deg");
  EXPECT_EQ(json["temperature"]["Top circuit RT2 temperature"], "40.000000 deg");
  EXPECT_EQ(json["temperature"].size(), 9u);
  EXPECT_EQ(json["temperature"]["Laser emitting board RT1 temperature"], "13.000000 deg");
  EXPECT_EQ(json["temperature"]["Top circuit RT1 temperature"], "17.000000 deg");
  EXPECT_EQ(json["startup_times"], 12);
  EXPECT_EQ(json["total_operation_time"], "345 min");
  EXPECT_EQ(json["ptp_status"], "locked");

  const auto text = stream_to_string(static_cast<const nebula::HesaiLidarStatusBase &>(status));
  EXPECT_NE(text.find("system_uptime: 3600 s\n"), std::string::npos);
}

TEST(TestHesaiCmdResponseStatus, At128StatusUsesAt128TemperatureNames)
{
  nebula::HesaiLidarStatusAT128::Internal raw{};
  fill_temperatures(raw, 9);
  raw.temperature[2] = 5000;
  raw.ptp_status = 0;

  auto json = nebula::HesaiLidarStatusAT128(raw).to_json();
  EXPECT_EQ(json["temperature"]["fpga temperature"], "50.000000 deg");
  EXPECT_EQ(json["temperature"]["tx1 temperature"], "10.000000 deg");
  EXPECT_EQ(json["temperature"]["hot temperature"], "18.000000 deg");
  EXPECT_EQ(json["temperature"].size(), 9u);
  EXPECT_EQ(json["ptp_status"], "free run");
}

TEST(TestHesaiCmdResponseStatus, Ot128StatusDecodesLockStateAndHumidity)
{
  nebula::HesaiLidarStatusOT128::Internal raw{};
  raw.temperature[0] = 3000;
  raw.temperature[7] = -500;
  raw.gps_pps_lock = 1;
  raw.gps_gprmc_status = 0;
  raw.ptp_status = 1;
  raw.humidity = 455;
  raw.startup_times = 7;
  raw.total_operation_time = 99;

  auto json = nebula::HesaiLidarStatusOT128(raw).to_json();
  EXPECT_EQ(json["temperature"]["Bottom circuit board T1 temperature"], "30.000000 deg");
  EXPECT_EQ(json["temperature"]["Top circuit RT4 temperature"], "-5.000000 deg");
  EXPECT_EQ(json["gps_pps_lock"], "locked");
  EXPECT_EQ(json["gps_gprmc_status"], "not locked");
  EXPECT_EQ(json["ptp_status"], "tracking");
  EXPECT_EQ(json["humidity"], "45.500000 %");
  EXPECT_EQ(json["startup_times"], 7);
  EXPECT_EQ(json["total_operation_time"], "99 min");
}

TEST(TestHesaiCmdResponseStatus, Xt40pStatusDecodesLockStateAndTemperatures)
{
  nebula::HesaiLidarStatus_XT_40p::Internal raw{};
  raw.temperature[4] = 1234;
  raw.gps_pps_lock = 1;
  raw.gps_gprmc_status = 1;
  raw.ptp_status = 3;
  raw.startup_times = 5;
  raw.total_operation_time = 1234;

  auto json = nebula::HesaiLidarStatus_XT_40p(raw).to_json();
  EXPECT_EQ(json["startup_times"], 5);
  EXPECT_EQ(json["total_operation_time"], "1234 min");
  EXPECT_EQ(json["temperature"]["Laser Receiving board RT2 temperature"], "12.340000 deg");
  EXPECT_EQ(json["temperature"].size(), 8u);
  EXPECT_EQ(json["gps_pps_lock"], "locked");
  EXPECT_EQ(json["gps_gprmc_status"], "locked");
  EXPECT_EQ(json["ptp_status"], "frozen");
}

// One function per sensor, not inlined: with GCC at -O2 the compiler otherwise reuses one stack
// slot for the four differently sized `raw` structs and reports a false array bounds error.
template <typename Status>
__attribute__((noinline)) void check_temperatures_in_wire_order(size_t count)
{
  typename Status::Internal raw{};
  fill_temperatures(raw, count);
  expect_temperatures_in_order(Status(raw).to_json()["temperature"], count);
}

TEST(TestHesaiCmdResponseStatus, EveryTemperatureSlotIsDecodedInWireOrder)
{
  check_temperatures_in_wire_order<nebula::HesaiLidarStatusOT128>(8);
  check_temperatures_in_wire_order<nebula::HesaiLidarStatus_XT_40p>(8);
  check_temperatures_in_wire_order<nebula::HesaiLidarStatusQT128>(9);
  check_temperatures_in_wire_order<nebula::HesaiLidarStatusAT128>(9);
}

TEST(TestHesaiCmdResponseStatus, UnknownEnumValuesAreReportedAsUnknown)
{
  nebula::HesaiLidarStatusOT128::Internal raw{};
  raw.gps_pps_lock = 2;
  raw.gps_gprmc_status = 255;
  raw.ptp_status = 4;

  auto json = nebula::HesaiLidarStatusOT128(raw).to_json();
  EXPECT_EQ(json["gps_pps_lock"], "unknown");
  EXPECT_EQ(json["gps_gprmc_status"], "unknown");
  EXPECT_EQ(json["ptp_status"], "unknown");
}

TEST(TestHesaiCmdResponseStatus, ExtremeCountersDoNotOverflowSignedConversion)
{
  nebula::HesaiLidarStatusOT128::Internal raw{};
  raw.system_uptime = 0xffffffffu;
  raw.motor_speed = 0xffff;
  raw.total_operation_time = 0x7fffffff;

  auto json = nebula::HesaiLidarStatusOT128(raw).to_json();
  EXPECT_EQ(json["system_uptime"], "4294967295 s");
  EXPECT_EQ(json["motor_speed"], "65535 RPM");
  EXPECT_EQ(json["total_operation_time"], "2147483647 min");
}

TEST(TestHesaiCmdResponseRange, StreamsMethodAndBounds)
{
  nebula::HesaiLidarRangeAll range{};
  range.method = 1;
  range.start = 3000;
  range.end = 15000;
  EXPECT_EQ(stream_to_string(range), "method: 1, start: 3000, end: 15000");
}

TEST(TestHesaiCmdResponsePtpConfig, ProfilesAndNetworksMapToNames)
{
  const std::vector<std::pair<uint8_t, std::string>> profiles = {
    {0, "IEEE 1588v2"},          {1, "IEEE 802.1AS"}, {2, "IEEE 802.1AS Automotive"},
    {3, "IEEE 802.1AS AUTOSAR"}, {4, "Unknown(4)"},   {255, "Unknown(255)"}};
  for (const auto & [profile, name] : profiles) {
    nebula::HesaiPtpConfig1588v2 config{};
    config.profile = profile;
    EXPECT_EQ(config.to_json()["profile"], name);
  }

  const std::vector<std::pair<uint8_t, std::string>> networks = {
    {0, "UDP/IP"}, {1, "L2"}, {2, "Unknown(2)"}};
  for (const auto & [network, name] : networks) {
    nebula::HesaiPtpConfig1588v2 config{};
    config.network = network;
    EXPECT_EQ(config.to_json()["network"], name);
  }
}

TEST(TestHesaiCmdResponsePtpConfig, Ieee1588v2ReportsIntervals)
{
  nebula::HesaiPtpConfig1588v2 config{};
  config.status = 1;
  config.domain = 24;
  config.logAnnounceInterval = -3;
  config.logSyncInterval = 1;
  config.logMinDelayReqInterval = -128;

  // get() hands back the config itself, so the accessor and the object agree
  EXPECT_EQ(&config.get(), &config);

  auto json = config.to_json();
  EXPECT_EQ(json["status"], "Enabled");
  EXPECT_EQ(json["domain"], 24);
  EXPECT_EQ(json["logAnnounceInterval"], -3);
  EXPECT_EQ(json["logSyncInterval"], 1);
  EXPECT_EQ(json["logMinDelayReqInterval"], -128);

  config.status = 0;
  EXPECT_EQ(config.to_json()["status"], "Disabled");
  EXPECT_NE(stream_to_string(config).find("domain: 24\n"), std::string::npos);
}

TEST(TestHesaiCmdResponsePtpConfig, Ieee8021asReportsSwitchType)
{
  nebula::HesaiPtpConfig8021AS config{};
  config.profile = 1;
  config.switch_type = 1;
  EXPECT_EQ(&config.get(), &config);
  EXPECT_EQ(config.to_json()["switch_type"], "TSN");

  config.switch_type = 0;
  EXPECT_EQ(config.to_json()["switch_type"], "Non-TSN");

  // Any value other than 1 is treated as non-TSN
  config.switch_type = 2;
  EXPECT_EQ(config.to_json()["switch_type"], "Non-TSN");
}

TEST(TestHesaiCmdResponseMonitor, ScalesRawValuesByOneHundredth)
{
  nebula::HesaiLidarMonitor monitor{};
  monitor.input_current = 1250;
  monitor.input_voltage = 2400;
  monitor.input_power = 3000;
  monitor.phase_offset = -50;

  auto json = monitor.to_json();
  EXPECT_EQ(json["input_current"], "12.500000 mA");
  EXPECT_EQ(json["input_voltage"], "24.000000 V");
  EXPECT_EQ(json["input_power"], "30.000000 W");
  EXPECT_EQ(json["phase_offset"], "-0.500000 deg");
  EXPECT_NE(stream_to_string(monitor).find("input_voltage: 24.000000 V\n"), std::string::npos);
}

TEST(TestHesaiCmdResponseLayout, WireStructSizesMatchTheProtocol)
{
  // These structs are overlaid on received bytes, so a changed size means a changed wire layout.
  static_assert(sizeof(nebula::HesaiPtpDiagStatus) == 16);
  static_assert(sizeof(nebula::PtpTlvClockIdentity) == 8);
  static_assert(sizeof(nebula::PtpTlvPortIdentity) == 10);
  static_assert(sizeof(nebula::HesaiLidarRangeAll) == 5);
  static_assert(sizeof(nebula::HesaiLidarMonitor) == 64);
  static_assert(sizeof(nebula::HesaiInventory_AT128P::Internal) == 216);
  SUCCEED();
}

int main(int argc, char * argv[])
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
