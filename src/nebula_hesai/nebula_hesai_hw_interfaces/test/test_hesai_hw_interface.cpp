// Copyright 2026 TIER IV, Inc.

#include "nebula_hesai_hw_interfaces/hesai_hw_interface.hpp"

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <iterator>
#include <memory>
#include <mutex>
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

TEST(TestHesaiCmdResponseStatus, EveryTemperatureSlotIsDecodedInWireOrder)
{
  {
    nebula::HesaiLidarStatusOT128::Internal raw{};
    fill_temperatures(raw, 8);
    expect_temperatures_in_order(nebula::HesaiLidarStatusOT128(raw).to_json()["temperature"], 8);
  }
  {
    nebula::HesaiLidarStatus_XT_40p::Internal raw{};
    fill_temperatures(raw, 8);
    expect_temperatures_in_order(nebula::HesaiLidarStatus_XT_40p(raw).to_json()["temperature"], 8);
  }
  {
    nebula::HesaiLidarStatusQT128::Internal raw{};
    fill_temperatures(raw, 9);
    expect_temperatures_in_order(nebula::HesaiLidarStatusQT128(raw).to_json()["temperature"], 9);
  }
  {
    nebula::HesaiLidarStatusAT128::Internal raw{};
    fill_temperatures(raw, 9);
    expect_temperatures_in_order(nebula::HesaiLidarStatusAT128(raw).to_json()["temperature"], 9);
  }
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
