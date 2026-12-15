// Copyright 2026 TIER IV, Inc.

#include "nebula_velodyne_hw_interfaces/velodyne_hw_interface.hpp"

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
#include <utility>
#include <vector>

using std::chrono_literals::operator""ms;

class MockVelodyneServer
{
public:
  MockVelodyneServer()
  {
    http_fd_ = socket(AF_INET, SOCK_STREAM, 0);
    int opt = 1;
    setsockopt(http_fd_, SOL_SOCKET, SO_REUSEADDR | SO_REUSEPORT, &opt, sizeof(opt));

    sockaddr_in http_addr{};
    http_addr.sin_family = AF_INET;
    http_addr.sin_port = htons(0);  // Ephemeral port
    inet_pton(AF_INET, "127.0.0.2", &http_addr.sin_addr);

    if (bind(http_fd_, reinterpret_cast<struct sockaddr *>(&http_addr), sizeof(http_addr)) < 0) {
      throw std::runtime_error("bind failed for http mock");
    }

    socklen_t len = sizeof(http_addr);
    if (getsockname(http_fd_, reinterpret_cast<struct sockaddr *>(&http_addr), &len) == 0) {
      http_port_ = ntohs(http_addr.sin_port);
    }

    if (listen(http_fd_, 5) < 0) {
      throw std::runtime_error("listen failed for http mock");
    }

    running_ = true;
    http_thread_ = std::thread([this]() { http_server_loop(); });
  }

  uint16_t get_port() const { return http_port_; }

  ~MockVelodyneServer()
  {
    running_ = false;
    if (http_thread_.joinable()) http_thread_.join();
    if (http_fd_ >= 0) close(http_fd_);
  }

  int get_request_count()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return request_count_;
  }

  /// Replace the JSON served for `GET /cgi/snapshot.hdl`.
  void set_snapshot(const std::string & json)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    snapshot_json_ = json;
  }

  /// Close the connection without answering every request that contains `needle`.
  void drop_requests_containing(const std::string & needle)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    drop_needle_ = needle;
  }

  /// Close the connection without answering the next `n` requests.
  void drop_next_requests(int n)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    drop_count_ = n;
  }

  /// Request lines and bodies of all answered or dropped requests, in arrival order.
  std::vector<std::string> requests()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return requests_;
  }

  /// Bodies (text after the header block) of all requests, in arrival order.
  std::vector<std::string> bodies()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return bodies_;
  }

private:
  void http_server_loop()
  {
    while (running_) {
      fd_set readfds;
      FD_ZERO(&readfds);
      FD_SET(http_fd_, &readfds);

      timeval tv{0, 100000};
      int ret = select(http_fd_ + 1, &readfds, nullptr, nullptr, &tv);

      if (ret > 0 && FD_ISSET(http_fd_, &readfds)) {
        sockaddr_in client_addr{};
        socklen_t client_len = sizeof(client_addr);
        int client_fd =
          accept(http_fd_, reinterpret_cast<struct sockaddr *>(&client_addr), &client_len);

        if (client_fd >= 0) {
          handle_http_client(client_fd);
          close(client_fd);
        }
      }
    }
  }

  void handle_http_client(int client_fd)
  {
    std::vector<char> buffer(4096);
    ssize_t bytes = recv(client_fd, buffer.data(), buffer.size() - 1, 0);
    if (bytes <= 0) return;

    buffer[bytes] = '\0';
    std::string request(buffer.data());

    std::string snapshot_json;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      requests_.push_back(request.substr(0, request.find("\r\n")));
      const auto body_pos = request.find("\r\n\r\n");
      bodies_.push_back(body_pos == std::string::npos ? "" : request.substr(body_pos + 4));
      snapshot_json = snapshot_json_;
      if (drop_count_ > 0) {
        --drop_count_;
        return;
      }
      if (!drop_needle_.empty() && request.find(drop_needle_) != std::string::npos) {
        return;
      }
    }

    std::string response;
    if (request.find("GET /cgi/snapshot.hdl") != std::string::npos) {
      std::string json = snapshot_json;
      response = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: " +
                 std::to_string(json.length()) + "\r\n\r\n" + json;
    } else if (
      request.find("GET /cgi/status.json") != std::string::npos ||
      request.find("GET /cgi/diag.json") != std::string::npos) {
      std::string json = R"({"status":"ok"})";
      response = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: " +
                 std::to_string(json.length()) + "\r\n\r\n" + json;
    } else {
      std::string json = R"({"result":"success"})";
      response =
        "HTTP/1.1 200 OK\r\nContent-Length: " + std::to_string(json.length()) + "\r\n\r\n" + json;
    }

    send(client_fd, response.c_str(), response.length(), 0);

    {
      std::lock_guard<std::mutex> lock(mutex_);
      request_count_++;
    }
  }

  int http_fd_{-1};
  int http_port_;
  std::atomic_bool running_{false};
  std::thread http_thread_;
  std::mutex mutex_;
  int request_count_{0};
  std::string snapshot_json_{R"({
  "config": {
    "returns": "Strongest",
    "rpm": 600,
    "fov": {"start": 0, "end": 359},
    "host": {"addr": "192.168.1.10", "dport": 2368, "tport": 8308}
  }
})"};
  std::string drop_needle_;
  int drop_count_{0};
  std::vector<std::string> requests_;
  std::vector<std::string> bodies_;
};

class DummyLogger : public nebula::drivers::loggers::Logger
{
public:
  void debug(const std::string &) override {}
  void info(const std::string &) override {}
  void warn(const std::string &) override {}
  void error(const std::string & message) override { errors.push_back(message); }
  std::vector<std::string> errors;
  std::shared_ptr<nebula::drivers::loggers::Logger> child(const std::string &) override
  {
    return std::make_shared<DummyLogger>();
  }
};

class TestVelodyneHwInterface : public ::testing::Test
{
protected:
  void SetUp() override
  {
    logger_ = std::make_shared<DummyLogger>();
    hw_interface_ = std::make_shared<nebula::drivers::VelodyneHwInterface>(logger_);

    config_ = std::make_shared<nebula::drivers::VelodyneSensorConfiguration>();
    config_->host_ip = "127.0.0.1";
    config_->data_port = 2368;
    config_->gnss_port = 8308;
    config_->sensor_ip = "127.0.0.2";
    hw_interface_->initialize_sensor_configuration(config_);
  }

  void setup_mock_sender(uint16_t src_port, uint16_t dst_port)
  {
    mock_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    int opt = 1;
    setsockopt(mock_fd_, SOL_SOCKET, SO_REUSEADDR | SO_REUSEPORT, &opt, sizeof(opt));

    sockaddr_in src_addr{};
    src_addr.sin_family = AF_INET;
    src_addr.sin_port = htons(src_port);
    inet_pton(AF_INET, "127.0.0.2", &src_addr.sin_addr);

    if (bind(mock_fd_, reinterpret_cast<struct sockaddr *>(&src_addr), sizeof(src_addr)) < 0) {
      throw std::runtime_error("bind mock fd failed");
    }

    dst_addr_.sin_family = AF_INET;
    dst_addr_.sin_port = htons(dst_port);
    inet_pton(AF_INET, "127.0.0.1", &dst_addr_.sin_addr);
  }

  void send_mock_payload()
  {
    std::vector<uint8_t> dummy_payload(1206, 0xAB);
    sendto(
      mock_fd_, dummy_payload.data(), dummy_payload.size(), 0,
      reinterpret_cast<struct sockaddr *>(&dst_addr_), sizeof(dst_addr_));
  }

  void TearDown() override
  {
    if (hw_interface_) {
      hw_interface_->sensor_interface_stop();
    }
  }

  std::shared_ptr<DummyLogger> logger_;
  std::shared_ptr<nebula::drivers::VelodyneSensorConfiguration> config_;
  std::shared_ptr<nebula::drivers::VelodyneHwInterface> hw_interface_;

  int mock_fd_{-1};
  sockaddr_in dst_addr_{};
};

TEST_F(TestVelodyneHwInterface, TestLifecycle)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->sensor_interface_stop(), nebula::Status::OK);
}

TEST_F(TestVelodyneHwInterface, TestSensorPacketCallback)
{
  EXPECT_EQ(hw_interface_->sensor_interface_start(), nebula::Status::OK);

  std::atomic_bool callback_triggered{false};
  hw_interface_->register_scan_callback([&](const std::vector<uint8_t> & buffer) {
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

TEST_F(TestVelodyneHwInterface, TestHTTPMethods)
{
  MockVelodyneServer mock_server;
  hw_interface_->set_target_port(mock_server.get_port());
  EXPECT_EQ(hw_interface_->init_http_client(), nebula::Status::OK);

  // Test getters
  auto snapshot = hw_interface_->get_snapshot();
  EXPECT_TRUE(snapshot.has_value());
  EXPECT_NE(snapshot.value().find("config"), std::string::npos);  // Should match mock JSON

  auto status = hw_interface_->get_status();
  EXPECT_TRUE(status.has_value());
  EXPECT_NE(status.value().find("ok"), std::string::npos);

  auto diag = hw_interface_->get_diag();
  EXPECT_TRUE(diag.has_value());

  int initial_requests = mock_server.get_request_count();
  EXPECT_GE(initial_requests, 3);

  // Test Setters
  EXPECT_EQ(hw_interface_->set_rpm(600), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_rpm(599), nebula::VelodyneStatus::INVALID_RPM_ERROR);

  EXPECT_EQ(hw_interface_->set_fov_start(100), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_fov_start(360), nebula::VelodyneStatus::INVALID_FOV_ERROR);

  EXPECT_EQ(hw_interface_->set_fov_end(200), nebula::Status::OK);

  EXPECT_EQ(
    hw_interface_->set_return_type(nebula::drivers::ReturnMode::SINGLE_STRONGEST),
    nebula::Status::OK);
  EXPECT_EQ(
    hw_interface_->set_return_type(nebula::drivers::ReturnMode::DUAL_ONLY), nebula::Status::OK);

  EXPECT_EQ(hw_interface_->save_config(), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->reset_system(), nebula::Status::OK);

  EXPECT_EQ(hw_interface_->laser_on(), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->laser_off(), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->laser_on_off(true), nebula::Status::OK);

  EXPECT_EQ(hw_interface_->set_host_addr("192.168.1.11"), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_host_dport(2369), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_host_tport(8309), nebula::Status::OK);

  EXPECT_EQ(hw_interface_->set_net_addr("192.168.1.201"), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_net_mask("255.255.255.0"), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_net_gateway("192.168.1.1"), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_net_dhcp(false), nebula::Status::OK);

  // Verify many requests were made
  EXPECT_GT(mock_server.get_request_count(), initial_requests + 15);
}

TEST_F(TestVelodyneHwInterface, TestSetSensorConfiguration)
{
  MockVelodyneServer mock_server;
  hw_interface_->set_target_port(mock_server.get_port());
  EXPECT_EQ(hw_interface_->init_http_client(), nebula::Status::OK);

  // The mock snapshot returns rpm 600, returns Strongest, fov start 0 end 359
  auto new_config = std::make_shared<nebula::drivers::VelodyneSensorConfiguration>(*config_);
  new_config->rotation_speed = 1200;                                 // triggers set_rpm
  new_config->return_mode = nebula::drivers::ReturnMode::DUAL_ONLY;  // triggers set_return_type
  new_config->cloud_min_angle = 10;
  new_config->cloud_max_angle = 350;

  EXPECT_EQ(hw_interface_->set_sensor_configuration(new_config), nebula::Status::OK);
}

namespace
{
std::string make_snapshot(
  const std::string & returns, int rpm, int fov_start, int fov_end, const std::string & addr,
  int dport, int tport)
{
  return "{\"config\": {\"returns\": \"" + returns + "\", \"rpm\": " + std::to_string(rpm) +
         ", \"fov\": {\"start\": " + std::to_string(fov_start) +
         ", \"end\": " + std::to_string(fov_end) + "}, \"host\": {\"addr\": \"" + addr +
         "\", \"dport\": " + std::to_string(dport) + ", \"tport\": " + std::to_string(tport) +
         "}}}";
}

/// @brief Returns a port on which nothing listens (connections are refused)
uint16_t closed_port()
{
  MockVelodyneServer server;
  return server.get_port();
}
}  // namespace

// Characterization: set_sensor_configuration() returns a `Status` by value, which slices the
// Velodyne-specific error codes (INVALID_*_ERROR) down to `Status::ERROR_1`.
const nebula::Status kSlicedVelodyneError = nebula::Status::ERROR_1;

/// Configuration identical to the sensor snapshot produced by `matching_snapshot()`
class TestVelodyneHwInterfaceConfig : public TestVelodyneHwInterface
{
protected:
  void SetUp() override
  {
    TestVelodyneHwInterface::SetUp();
    config_->return_mode = nebula::drivers::ReturnMode::SINGLE_LAST;
    config_->rotation_speed = 900;
    config_->cloud_min_angle = 10;
    config_->cloud_max_angle = 350;
    config_->host_ip = "10.0.0.1";
    config_->data_port = 2370;
    config_->gnss_port = 8310;
  }

  std::string matching_snapshot() const
  {
    return make_snapshot("Last", 900, 10, 350, "10.0.0.1", 2370, 8310);
  }

  nebula::Status apply(MockVelodyneServer & server)
  {
    hw_interface_->set_target_port(server.get_port());
    EXPECT_EQ(hw_interface_->init_http_client(), nebula::Status::OK);
    return hw_interface_->set_sensor_configuration(config_);
  }
};

TEST_F(TestVelodyneHwInterfaceConfig, SnapshotEqualToConfigurationSendsNoSetting)
{
  MockVelodyneServer server;
  server.set_snapshot(matching_snapshot());
  EXPECT_EQ(apply(server), nebula::Status::OK);

  // only the snapshot was fetched
  ASSERT_EQ(server.requests().size(), 1u);
  EXPECT_EQ(server.requests()[0], "GET /cgi/snapshot.hdl HTTP/1.1");
}

TEST_F(TestVelodyneHwInterfaceConfig, EveryDifferingSettingIsPostedInOrder)
{
  MockVelodyneServer server;
  server.set_snapshot(make_snapshot("Strongest", 600, 20, 340, "10.0.0.9", 2368, 8308));
  EXPECT_EQ(apply(server), nebula::Status::OK);

  const auto requests = server.requests();
  const auto bodies = server.bodies();
  ASSERT_EQ(requests.size(), 8u);
  EXPECT_EQ(requests[1], "POST /cgi/setting HTTP/1.1");
  EXPECT_EQ(bodies[1], "returns=Last");
  EXPECT_EQ(requests[2], "POST /cgi/setting HTTP/1.1");
  EXPECT_EQ(bodies[2], "rpm=900");
  EXPECT_EQ(requests[3], "POST /cgi/setting/fov HTTP/1.1");
  EXPECT_EQ(bodies[3], "start=10");
  EXPECT_EQ(requests[4], "POST /cgi/setting/fov HTTP/1.1");
  EXPECT_EQ(bodies[4], "end=350");
  EXPECT_EQ(requests[5], "POST /cgi/setting/host HTTP/1.1");
  EXPECT_EQ(bodies[5], "addr=10.0.0.1");
  EXPECT_EQ(requests[6], "POST /cgi/setting/host HTTP/1.1");
  EXPECT_EQ(bodies[6], "dport=2370");
  EXPECT_EQ(requests[7], "POST /cgi/setting/host HTTP/1.1");
  EXPECT_EQ(bodies[7], "tport=8310");
}

TEST_F(TestVelodyneHwInterfaceConfig, HostPortsArePostedSeparately)
{
  MockVelodyneServer server;
  server.set_snapshot(make_snapshot("Last", 900, 10, 350, "10.0.0.1", 1111, 2222));
  EXPECT_EQ(apply(server), nebula::Status::OK);

  const auto bodies = server.bodies();
  ASSERT_EQ(bodies.size(), 3u);
  EXPECT_EQ(bodies[1], "dport=2370");
  EXPECT_EQ(bodies[2], "tport=8310");
}

TEST_F(TestVelodyneHwInterfaceConfig, FovOf360IsSentAs359)
{
  MockVelodyneServer server;
  server.set_snapshot(make_snapshot("Last", 900, 0, 0, "10.0.0.1", 2370, 8310));
  config_->cloud_min_angle = 360;
  config_->cloud_max_angle = 360;
  EXPECT_EQ(apply(server), nebula::Status::OK);

  const auto bodies = server.bodies();
  ASSERT_EQ(bodies.size(), 3u);
  EXPECT_EQ(bodies[1], "start=359");
  EXPECT_EQ(bodies[2], "end=359");
}

TEST_F(TestVelodyneHwInterfaceConfig, FovOf360MatchesSnapshotOf359)
{
  MockVelodyneServer server;
  server.set_snapshot(make_snapshot("Last", 900, 359, 359, "10.0.0.1", 2370, 8310));
  config_->cloud_min_angle = 360;
  config_->cloud_max_angle = 360;
  EXPECT_EQ(apply(server), nebula::Status::OK);
  EXPECT_EQ(server.requests().size(), 1u);
}

TEST_F(TestVelodyneHwInterfaceConfig, InvalidValuesAbortWithTheirErrorAndSendNothing)
{
  {
    MockVelodyneServer server;
    server.set_snapshot(make_snapshot("Strongest", 900, 10, 350, "10.0.0.1", 2370, 8310));
    config_->return_mode = nebula::drivers::ReturnMode::UNKNOWN;
    EXPECT_EQ(apply(server), kSlicedVelodyneError);
    EXPECT_EQ(server.requests().size(), 1u);
  }
  config_->return_mode = nebula::drivers::ReturnMode::SINGLE_LAST;
  {
    MockVelodyneServer server;
    server.set_snapshot(matching_snapshot());
    config_->rotation_speed = 901;  // not a multiple of 60
    EXPECT_EQ(apply(server), kSlicedVelodyneError);
    EXPECT_EQ(server.requests().size(), 1u);
  }
  config_->rotation_speed = 900;
  {
    MockVelodyneServer server;
    server.set_snapshot(matching_snapshot());
    config_->cloud_min_angle = 361;
    EXPECT_EQ(apply(server), kSlicedVelodyneError);
    EXPECT_EQ(server.requests().size(), 1u);
  }
  config_->cloud_min_angle = 10;
  {
    MockVelodyneServer server;
    server.set_snapshot(matching_snapshot());
    config_->cloud_max_angle = 361;
    EXPECT_EQ(apply(server), kSlicedVelodyneError);
    EXPECT_EQ(server.requests().size(), 1u);
  }
}

TEST_F(TestVelodyneHwInterfaceConfig, FailedPostAbortsTheSequenceWithConnectionError)
{
  struct Case
  {
    std::string snapshot;
    std::string failing_body;
    size_t posts_before_failure;
  };
  const std::vector<Case> cases = {
    {make_snapshot("Strongest", 900, 10, 350, "10.0.0.1", 2370, 8310), "returns=", 0},
    {make_snapshot("Last", 600, 10, 350, "10.0.0.1", 2370, 8310), "rpm=", 0},
    {make_snapshot("Last", 900, 20, 350, "10.0.0.1", 2370, 8310), "start=", 0},
    {make_snapshot("Last", 900, 10, 340, "10.0.0.1", 2370, 8310), "end=", 0},
    {make_snapshot("Last", 900, 10, 350, "10.0.0.9", 2370, 8310), "addr=", 0},
    {make_snapshot("Last", 900, 10, 350, "10.0.0.1", 1, 8310), "dport=", 0},
    {make_snapshot("Last", 900, 10, 350, "10.0.0.1", 2370, 1), "tport=", 0},
  };
  for (const auto & c : cases) {
    MockVelodyneServer server;
    server.set_snapshot(c.snapshot);
    server.drop_requests_containing(c.failing_body);
    EXPECT_EQ(apply(server), nebula::Status::HTTP_CONNECTION_ERROR) << c.failing_body;
    // snapshot + three attempts of the failing POST
    EXPECT_EQ(server.requests().size(), 4u) << c.failing_body;
  }
}

TEST_F(TestVelodyneHwInterfaceConfig, MalformedSnapshotThrowsMissingKey)
{
  // Characterization: a snapshot without the expected keys is not handled, the property tree
  // exception propagates out of set_sensor_configuration().
  MockVelodyneServer server;
  server.set_snapshot("{\"config\": {}}");
  EXPECT_THROW(apply(server), boost::property_tree::ptree_bad_path);
}

TEST_F(TestVelodyneHwInterface, SnapshotFailureIsReturnedBySetSensorConfiguration)
{
  hw_interface_->set_target_port(closed_port());
  EXPECT_EQ(hw_interface_->init_http_client(), nebula::Status::OK);
  EXPECT_EQ(
    hw_interface_->set_sensor_configuration(config_),
    nebula::VelodyneStatus::HTTP_CONNECTION_ERROR);
}

TEST_F(TestVelodyneHwInterface, AllRequestsReportConnectionErrorWhenSensorIsUnreachable)
{
  hw_interface_->set_target_port(closed_port());
  EXPECT_EQ(hw_interface_->init_http_client(), nebula::Status::OK);
  const auto error = nebula::VelodyneStatus::HTTP_CONNECTION_ERROR;

  EXPECT_EQ(hw_interface_->get_status().error(), error);
  EXPECT_EQ(hw_interface_->get_diag().error(), error);
  EXPECT_EQ(hw_interface_->get_snapshot().error(), error);
  EXPECT_EQ(hw_interface_->set_rpm(600), error);
  EXPECT_EQ(hw_interface_->set_fov_start(1), error);
  EXPECT_EQ(hw_interface_->set_fov_end(1), error);
  EXPECT_EQ(hw_interface_->set_return_type(nebula::drivers::ReturnMode::SINGLE_LAST), error);
  EXPECT_EQ(hw_interface_->save_config(), error);
  EXPECT_EQ(hw_interface_->reset_system(), error);
  EXPECT_EQ(hw_interface_->laser_on(), error);
  EXPECT_EQ(hw_interface_->laser_off(), error);
  EXPECT_EQ(hw_interface_->laser_on_off(false), error);
  EXPECT_EQ(hw_interface_->set_host_addr("1.2.3.4"), error);
  EXPECT_EQ(hw_interface_->set_host_dport(1), error);
  EXPECT_EQ(hw_interface_->set_host_tport(1), error);
  EXPECT_EQ(hw_interface_->set_net_addr("1.2.3.4"), error);
  EXPECT_EQ(hw_interface_->set_net_mask("255.0.0.0"), error);
  EXPECT_EQ(hw_interface_->set_net_gateway("1.2.3.1"), error);
  EXPECT_EQ(hw_interface_->set_net_dhcp(true), error);
}

TEST_F(TestVelodyneHwInterface, RequestIsRetriedAfterTransientFailure)
{
  MockVelodyneServer server;
  server.drop_next_requests(2);
  hw_interface_->set_target_port(server.get_port());
  EXPECT_EQ(hw_interface_->init_http_client(), nebula::Status::OK);

  auto status = hw_interface_->get_status();
  ASSERT_TRUE(status.has_value());
  EXPECT_NE(status.value().find("ok"), std::string::npos);
  EXPECT_EQ(server.requests().size(), 3u);
}

TEST_F(TestVelodyneHwInterface, RequestsCarryDocumentedEndpointsAndBodies)
{
  MockVelodyneServer server;
  hw_interface_->set_target_port(server.get_port());
  EXPECT_EQ(hw_interface_->init_http_client(), nebula::Status::OK);

  EXPECT_EQ(hw_interface_->set_rpm(1200), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_rpm(300), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_rpm(1260), nebula::VelodyneStatus::INVALID_RPM_ERROR);
  EXPECT_EQ(hw_interface_->set_rpm(240), nebula::VelodyneStatus::INVALID_RPM_ERROR);
  EXPECT_EQ(hw_interface_->set_fov_start(359), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_fov_end(359), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_fov_end(360), nebula::VelodyneStatus::INVALID_FOV_ERROR);
  EXPECT_EQ(
    hw_interface_->set_return_type(nebula::drivers::ReturnMode::SINGLE_STRONGEST),
    nebula::Status::OK);
  EXPECT_EQ(
    hw_interface_->set_return_type(nebula::drivers::ReturnMode::SINGLE_LAST), nebula::Status::OK);
  EXPECT_EQ(
    hw_interface_->set_return_type(nebula::drivers::ReturnMode::DUAL_ONLY), nebula::Status::OK);
  EXPECT_EQ(
    hw_interface_->set_return_type(nebula::drivers::ReturnMode::UNKNOWN),
    nebula::VelodyneStatus::INVALID_RETURN_MODE_ERROR);
  EXPECT_EQ(hw_interface_->save_config(), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->reset_system(), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->laser_on(), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->laser_off(), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->laser_on_off(true), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->laser_on_off(false), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_net_dhcp(true), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_net_dhcp(false), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_net_addr("192.168.1.201"), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_net_mask("255.255.255.0"), nebula::Status::OK);
  EXPECT_EQ(hw_interface_->set_net_gateway("192.168.1.1"), nebula::Status::OK);

  const std::vector<std::pair<std::string, std::string>> expected = {
    {"POST /cgi/setting HTTP/1.1", "rpm=1200"},
    {"POST /cgi/setting HTTP/1.1", "rpm=300"},
    {"POST /cgi/setting/fov HTTP/1.1", "start=359"},
    {"POST /cgi/setting/fov HTTP/1.1", "end=359"},
    {"POST /cgi/setting HTTP/1.1", "returns=Strongest"},
    {"POST /cgi/setting HTTP/1.1", "returns=Last"},
    {"POST /cgi/setting HTTP/1.1", "returns=Dual"},
    {"POST /cgi/save HTTP/1.1", "submit"},
    {"POST /cgi/reset HTTP/1.1", "reset_system"},
    {"POST /cgi/setting HTTP/1.1", "laser=on"},
    {"POST /cgi/setting HTTP/1.1", "laser=off"},
    {"POST /cgi/setting HTTP/1.1", "laser=on"},
    {"POST /cgi/setting HTTP/1.1", "laser=off"},
    {"POST /cgi/setting/net HTTP/1.1", "dhcp=on"},
    {"POST /cgi/setting/net HTTP/1.1", "dhcp=off"},
    {"POST /cgi/setting/net HTTP/1.1", "addr=192.168.1.201"},
    {"POST /cgi/setting/net HTTP/1.1", "mask=255.255.255.0"},
    {"POST /cgi/setting/net HTTP/1.1", "gateway=192.168.1.1"},
  };
  const auto requests = server.requests();
  const auto bodies = server.bodies();
  ASSERT_EQ(requests.size(), expected.size());
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_EQ(requests[i], expected[i].first) << i;
    EXPECT_EQ(bodies[i], expected[i].second) << i;
  }
}

TEST_F(TestVelodyneHwInterface, InitHttpClientFailsForUnparsableSensorIp)
{
  config_->sensor_ip = "not-an-ip";
  hw_interface_->initialize_sensor_configuration(config_);
  EXPECT_EQ(hw_interface_->init_http_client(), nebula::VelodyneStatus::HTTP_CONNECTION_ERROR);
}

TEST_F(TestVelodyneHwInterface, ParseJson)
{
  const auto tree = hw_interface_->parse_json("{\"a\": {\"b\": 5}}");
  EXPECT_EQ(tree.get<int>("a.b"), 5);
  EXPECT_TRUE(logger_->errors.empty());

  const auto broken = hw_interface_->parse_json("{\"a\": ");
  EXPECT_TRUE(broken.empty());
  ASSERT_EQ(logger_->errors.size(), 1u);
  EXPECT_EQ(logger_->errors[0].rfind("Error on ParseJson: ", 0), 0u);
}

TEST_F(TestVelodyneHwInterface, GetSensorConfigurationIsNotSupported)
{
  EXPECT_EQ(hw_interface_->get_sensor_configuration(*config_), nebula::Status::ERROR_1);
}

TEST_F(TestVelodyneHwInterface, PacketCallbackForwardsBufferAndToleratesNoCallback)
{
  const std::vector<uint8_t> buffer{1, 2, 3};
  hw_interface_->receive_sensor_packet_callback(buffer);  // no callback registered: no effect

  std::vector<uint8_t> received;
  EXPECT_EQ(
    hw_interface_->register_scan_callback([&](const std::vector<uint8_t> & b) { received = b; }),
    nebula::Status::OK);
  hw_interface_->receive_sensor_packet_callback(buffer);
  EXPECT_EQ(received, buffer);
}

TEST_F(TestVelodyneHwInterface, StopWithoutStartIsOk)
{
  EXPECT_EQ(hw_interface_->sensor_interface_stop(), nebula::Status::OK);
}

int main(int argc, char * argv[])
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
