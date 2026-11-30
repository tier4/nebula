// Copyright 2026 TIER IV, Inc.
// SPDX-License-Identifier: Apache-2.0

#include <nebula_seyond_hw_interfaces/seyond_hw_interface.hpp>

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace nebula::drivers
{
namespace
{
// Real loopback sockets exercise the production TCP/HTTP parsers, without a physical sensor.
class SensorServer
{
public:
  using Handler = std::function<std::string(const std::string &)>;
  SensorServer(
    bool http, Handler handler,
    std::chrono::milliseconds fragment_delay = std::chrono::milliseconds(0))
  : http_(http), handler_(std::move(handler)), fragment_delay_(fragment_delay)
  {
    socket_ = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (socket_ < 0) throw std::runtime_error("socket failed");
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (
      bind(socket_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0 ||
      listen(socket_, 8) < 0) {
      close(socket_);
      throw std::runtime_error("bind/listen failed");
    }
    socklen_t size = sizeof(address);
    if (getsockname(socket_, reinterpret_cast<sockaddr *>(&address), &size) < 0) {
      close(socket_);
      throw std::runtime_error("getsockname failed");
    }
    port_ = ntohs(address.sin_port);
    worker_ = std::thread([this] { serve(); });
  }
  ~SensorServer()
  {
    stopped_ = true;
    worker_.join();
    close(socket_);
  }
  uint16_t port() const { return port_; }
  std::vector<std::string> requests() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return requests_;
  }

private:
  bool readable(int fd) const
  {
    pollfd descriptor{fd, POLLIN, 0};
    return poll(&descriptor, 1, 20) > 0;
  }
  void serve()
  {
    while (!stopped_) {
      if (!readable(socket_)) continue;
      const int client = accept4(socket_, nullptr, nullptr, SOCK_CLOEXEC);
      if (client < 0) continue;
      std::string pending;
      bool done = false;
      while (!stopped_ && !done) {
        if (!readable(client)) continue;
        char buffer[4096];
        const auto count = recv(client, buffer, sizeof(buffer), 0);
        if (count <= 0) break;
        pending.append(buffer, static_cast<size_t>(count));
        size_t end;
        while ((end = pending.find('\n')) != std::string::npos) {
          std::string command = pending.substr(0, end);
          pending.erase(0, end + 1);
          if (http_) {
            const auto begin = command.find(' ');
            const auto last = command.find(' ', begin + 1);
            command = command.substr(begin + 1, last - begin - 1);
          }
          {
            std::lock_guard<std::mutex> lock(mutex_);
            requests_.push_back(command);
          }
          std::string response = handler_(command);
          if (http_) {
            response = "HTTP/1.1 200 OK\r\nContent-Length: " + std::to_string(response.size()) +
                       "\r\nConnection: close\r\n\r\n" + response;
            done = true;
          }
          if (!response.empty()) {
            size_t offset = 0;
            while (offset < response.size() && !stopped_) {
              const auto length = fragment_delay_.count() ? 1U : response.size() - offset;
              const auto sent = send(client, response.data() + offset, length, MSG_NOSIGNAL);
              if (sent <= 0) {
                done = true;
                break;
              }
              offset += static_cast<size_t>(sent);
              if (fragment_delay_.count()) std::this_thread::sleep_for(fragment_delay_);
            }
          }
          if (done) break;
        }
      }
      close(client);
    }
  }
  bool http_;
  Handler handler_;
  std::chrono::milliseconds fragment_delay_;
  int socket_;
  uint16_t port_;
  std::atomic<bool> stopped_{false};
  std::thread worker_;
  mutable std::mutex mutex_;
  std::vector<std::string> requests_;
};

SeyondSensorConfiguration configuration()
{
  SeyondSensorConfiguration config{};
  config.sensor_model = SeyondSensorModel::ROBIN_W;
  config.connection.sensor_ip = "127.0.0.1";
  config.connection.host_ip = "127.0.0.1";
  config.connection.netmask = "255.0.0.0";
  config.connection.gateway = "127.0.0.1";
  config.connection.udp_port = 0;
  config.connection.udp_message_port = 2372;
  config.connection.udp_status_port = 2373;
  return config;
}

TEST(SeyondTransport, SetupEncodesAllReturnReflectanceAndClockModes)
{
  SensorServer http(true, [](const auto &) { return "OK"; });
  SensorServer tcp(false, [](const auto &) { return "OK\n\n"; });
  for (auto mode : {ReturnMode::STRONGEST, ReturnMode::DUAL, ReturnMode::DUAL_LAST_STRONGEST}) {
    for (auto sync :
         {SeyondSyncMode::HOST, SeyondSyncMode::PTP, SeyondSyncMode::GPS,
          SeyondSyncMode::EXTERNAL_FILE, SeyondSyncMode::NTP}) {
      auto config = configuration();
      config.return_mode = mode;
      config.sync_mode = sync;
      config.frame_rate = 20;
      config.horizontal_roi = 1.5;
      config.vertical_roi = -2.5;
      SeyondHwInterface hw(config, {http.port(), tcp.port()});
      ASSERT_EQ(hw.setup_sensor(config), Status::OK);
    }
  }
  const auto commands = tcp.requests();
  for (const auto & command :
       {"set_network 127 0 0 1 255 0 0 0 127 0 0 1", "set_i_config motor galvo_framerate 20.000000",
        "save_config"}) {
    EXPECT_NE(std::find(commands.begin(), commands.end(), command), commands.end());
  }
  for (int mode = 0; mode <= 4; ++mode) {
    EXPECT_NE(
      std::find(
        commands.begin(), commands.end(),
        "set_i_config time time_stamping " + std::to_string(mode)),
      commands.end());
  }
  const auto attributes = http.requests();
  for (const auto & attribute :
       {"/command/?set_return_mode=1", "/command/?set_return_mode=2", "/command/?set_return_mode=3",
        "/command/?set_roi=1.500000,-2.500000", "/command/?set_mode=3", "/command/?set_enabled=1",
        "/command/?set_save_network=1", "/command/?set_udp_ports_ip=0,2372,2373"}) {
    EXPECT_NE(std::find(attributes.begin(), attributes.end(), attribute), attributes.end());
  }
  std::string response;
  SeyondHwInterface hw(configuration(), {http.port(), tcp.port()});
  EXPECT_EQ(hw.get_time_sync_configuration(response), Status::OK);
  EXPECT_EQ(response, "OK");
}

TEST(SeyondTransport, RejectsInvalidNetworkBeforeSendingCommands)
{
  SensorServer http(true, [](const auto &) { return "OK"; });
  SensorServer tcp(false, [](const auto &) { return "OK\n\n"; });
  auto config = configuration();
  config.connection.netmask = "invalid";
  SeyondHwInterface hw(config, {http.port(), tcp.port()});
  EXPECT_EQ(hw.setup_sensor(config), Status::SENSOR_CONFIG_ERROR);
  EXPECT_TRUE(http.requests().empty());
  EXPECT_TRUE(tcp.requests().empty());
}

TEST(SeyondTransport, EncodesQueryComponentsWithoutInjectingRequests)
{
  SensorServer http(true, [](const auto &) { return "OK"; });
  SeyondHwInterface hw(configuration(), {http.port(), 0});
  ASSERT_EQ(hw.set_attribute("a,&b", "x,=#\r\n y/%+&"), Status::OK);
  std::string response;
  ASSERT_EQ(hw.get_attribute("a&b#", response), Status::OK);
  const auto requests = http.requests();
  ASSERT_EQ(requests.size(), 2U);
  EXPECT_EQ(requests[0], "/command/?set_a%2C%26b=x,%3D%23%0D%0A%20y%2F%25%2B%26");
  EXPECT_EQ(requests[1], "/command/?get_a%26b%23");
}

TEST(SeyondTransport, CallbackCannotChangeWhileReceiverIsRunning)
{
  auto config = configuration();
  config.setup_sensor = false;
  SeyondHwInterface hw(config);
  ASSERT_EQ(hw.register_scan_callback([](auto &, const auto &) {}), Status::OK);
  ASSERT_EQ(hw.sensor_interface_start(), Status::OK);
  EXPECT_EQ(hw.register_scan_callback([](auto &, const auto &) {}), Status::SENSOR_CONFIG_ERROR);
  ASSERT_EQ(hw.sensor_interface_stop(), Status::OK);
  EXPECT_EQ(hw.register_scan_callback([](auto &, const auto &) {}), Status::OK);
}

TEST(SeyondTransport, CalibrationDownloadHasAnOverallDeadline)
{
  SensorServer http(true, [](const auto &) { return "0"; });
  // Each receive makes progress before its timeout, but the whole response takes
  // longer than the download budget. A per-receive timeout alone would accept it.
  SensorServer tcp(
    false, [](const auto &) { return std::string("\0\0\0\3abc", 7); },
    std::chrono::milliseconds(20));
  auto config = configuration();
  config.sensor_model = SeyondSensorModel::HUMMINGBIRD_D1;
  SeyondHwInterface hw(config, {http.port(), tcp.port(), std::chrono::milliseconds(50)});
  const auto start = std::chrono::steady_clock::now();
  const auto calibration = hw.get_calibration();
  ASSERT_TRUE(calibration.has_value());
  EXPECT_TRUE(calibration.value().geo_yaml.empty());
  EXPECT_TRUE(calibration.value().sn_yaml.empty());
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(2));
}

TEST(SeyondTransport, RequiresCallbackAndReportsUnavailableControlServices)
{
  SensorServer malformed(true, [](const auto &) { return "bad"; });
  auto config = configuration();
  SeyondHwInterface hw(config, {malformed.port(), 0});
  EXPECT_EQ(hw.sensor_interface_start(), Status::NOT_INITIALIZED);
  EXPECT_EQ(hw.register_scan_callback({}), Status::SENSOR_CONFIG_ERROR);
  ASSERT_EQ(hw.register_scan_callback([](auto &, const auto &) {}), Status::OK);
  EXPECT_EQ(hw.sensor_interface_start(), Status::ERROR_1);
  EXPECT_EQ(hw.sensor_interface_stop(), Status::OK);
  SeyondHwInterface offline(config, {0, 0});
  std::string response;
  EXPECT_EQ(offline.get_attribute("model", response), Status::HTTP_CONNECTION_ERROR);
  EXPECT_EQ(offline.set_attribute("mode", "3"), Status::HTTP_CONNECTION_ERROR);
  EXPECT_EQ(offline.get_time_sync_configuration(response), Status::ERROR_1);
}

void expect_udp_lifecycle(bool passive)
{
  SensorServer http(true, [](const auto &) { return "2371,2372,2373,127.0.0.1"; });
  SensorServer tcp(false, [](const auto &) { return std::string{}; });
  for (auto model :
       {SeyondSensorModel::FALCON_K, SeyondSensorModel::ROBIN_W, SeyondSensorModel::ROBIN_E1X,
        SeyondSensorModel::HUMMINGBIRD_D1}) {
    auto config = configuration();
    config.sensor_model = model;
    config.setup_sensor = !passive;
    // Keep the ephemeral port reserved through startup and restart; the receiver also uses reuse.
    connections::SockFd reservation{socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0)};
    ASSERT_GE(reservation.get(), 0);
    ASSERT_TRUE(reservation.setsockopt(SOL_SOCKET, SO_REUSEADDR, 1).has_value());
    sockaddr_in endpoint{};
    endpoint.sin_family = AF_INET;
    endpoint.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    ASSERT_EQ(
      bind(reservation.get(), reinterpret_cast<sockaddr *>(&endpoint), sizeof(endpoint)), 0);
    socklen_t size = sizeof(endpoint);
    ASSERT_EQ(getsockname(reservation.get(), reinterpret_cast<sockaddr *>(&endpoint), &size), 0);
    config.connection.udp_port = ntohs(endpoint.sin_port);
    std::mutex mutex;
    std::condition_variable ready;
    std::vector<uint8_t> received;
    // Stop the receiver before its callback state is destroyed, including on assertion failure.
    SeyondHwInterface hw(config, {http.port(), tcp.port()});
    ASSERT_EQ(
      hw.register_scan_callback([&](auto & data, const auto &) {
        std::lock_guard<std::mutex> lock(mutex);
        received = data;
        ready.notify_one();
      }),
      Status::OK);
    for (int restart = 0; restart < 2; ++restart) {
      ASSERT_EQ(hw.sensor_interface_start(), Status::OK);
      ASSERT_EQ(hw.sensor_interface_start(), Status::OK);
      const auto state = hw.receive_state();
      EXPECT_EQ(state.passive, passive);
      EXPECT_EQ(state.destination_from_sensor, !passive);
      EXPECT_EQ(state.destination_ip, "127.0.0.1");
      const int source = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
      ASSERT_GE(source, 0);
      const std::string payload = "sensor packet";
      EXPECT_EQ(
        sendto(
          source, payload.data(), payload.size(), 0, reinterpret_cast<sockaddr *>(&endpoint),
          sizeof(endpoint)),
        static_cast<ssize_t>(payload.size()));
      close(source);
      {
        std::unique_lock<std::mutex> lock(mutex);
        ASSERT_TRUE(
          ready.wait_for(lock, std::chrono::seconds(2), [&] { return !received.empty(); }));
        EXPECT_EQ(std::string(received.begin(), received.end()), payload);
        received.clear();
      }
      EXPECT_EQ(hw.sensor_interface_stop(), Status::OK);
      EXPECT_EQ(hw.sensor_interface_stop(), Status::OK);
    }
  }
  if (passive) {
    EXPECT_TRUE(http.requests().empty());
    EXPECT_TRUE(tcp.requests().empty());
  }
}

TEST(SeyondTransport, StartReceivesUdpAndCanStopAndRestartForEveryModel)
{
  expect_udp_lifecycle(false);
}

TEST(SeyondTransport, PassiveUdpNeverContactsHttpOrTcpForAnyModel)
{
  expect_udp_lifecycle(true);
}

TEST(SeyondTransport, UnavailableDestinationQueryFallsBackWithDiagnosticState)
{
  auto config = configuration();
  config.sensor_model = SeyondSensorModel::HUMMINGBIRD_D1;
  SeyondHwInterface hw(config, {0, 0});
  ASSERT_EQ(hw.register_scan_callback([](auto &, const auto &) {}), Status::OK);
  ASSERT_EQ(hw.sensor_interface_start(), Status::OK);
  const auto state = hw.receive_state();
  EXPECT_EQ(state.destination_ip, config.connection.host_ip);
  EXPECT_FALSE(state.destination_from_sensor);
  EXPECT_FALSE(state.control_plane_message.empty());
  EXPECT_EQ(hw.sensor_interface_stop(), Status::OK);
}

TEST(SeyondTransport, MalformedDestinationQueryFallsBackWithDiagnosticState)
{
  SensorServer http(true, [](const auto &) { return "bad"; });
  auto config = configuration();
  config.sensor_model = SeyondSensorModel::HUMMINGBIRD_D1;
  SeyondHwInterface hw(config, {http.port(), 0});
  ASSERT_EQ(hw.register_scan_callback([](auto &, const auto &) {}), Status::OK);
  ASSERT_EQ(hw.sensor_interface_start(), Status::OK);
  const auto state = hw.receive_state();
  EXPECT_EQ(state.destination_ip, config.connection.host_ip);
  EXPECT_FALSE(state.destination_from_sensor);
  EXPECT_FALSE(state.control_plane_message.empty());
  EXPECT_EQ(hw.sensor_interface_stop(), Status::OK);
}

TEST(SeyondTransport, RejectsNonMulticastGroupWithoutContactingControlServices)
{
  SensorServer http(true, [](const auto &) { return "OK"; });
  SensorServer tcp(false, [](const auto &) { return "OK\n\n"; });
  auto config = configuration();
  config.connection.multicast_ip = "127.0.0.1";
  SeyondHwInterface hw(config, {http.port(), tcp.port()});
  ASSERT_EQ(hw.register_scan_callback([](auto &, const auto &) {}), Status::OK);
  EXPECT_EQ(hw.sensor_interface_start(), Status::SENSOR_CONFIG_ERROR);
  EXPECT_TRUE(http.requests().empty());
  EXPECT_TRUE(tcp.requests().empty());
}

TEST(SeyondTransport, DownloadsCalibrationWithBinaryLengthPrefix)
{
  SensorServer http(true, [](const auto & command) {
    return command == "/command/?get_v_angle_offset" ? "1.25" : std::string(100, '\0');
  });
  SensorServer tcp(false, [](const auto &) { return std::string("\0\0\0\3abc", 7); });
  auto config = configuration();
  config.sensor_model = SeyondSensorModel::HUMMINGBIRD_D1;
  SeyondHwInterface hw(config, {http.port(), tcp.port()});
  const auto calibration = hw.get_calibration();
  ASSERT_TRUE(calibration.has_value());
  EXPECT_DOUBLE_EQ(calibration.value().v_angle_offset, 1.25);
  EXPECT_EQ(calibration.value().angle_hv_table.size(), 100U);
  EXPECT_EQ(calibration.value().geo_yaml, (std::vector<uint8_t>{'a', 'b', 'c'}));
  EXPECT_EQ(calibration.value().sn_yaml, (std::vector<uint8_t>{'a', 'b', 'c'}));
}
}  // namespace
}  // namespace nebula::drivers
