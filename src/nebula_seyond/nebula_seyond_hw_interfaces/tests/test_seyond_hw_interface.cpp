// Copyright 2026 TIER IV, Inc.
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

#include "receiver_lifecycle.hpp"
#include "sensor_state.hpp"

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
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace nebula::drivers
{
namespace
{
TEST(SeyondTransport, FailedJoinRetainsReceiverUntilAControlThreadRetries)
{
  int unsubscribes = 0;
  struct Receiver
  {
    int * count;
    bool fail{true};
    void unsubscribe()
    {
      ++*count;
      if (fail) throw std::runtime_error("join failed");
    }
  };
  std::optional<Receiver> receiver{Receiver{&unsubscribes}};
  EXPECT_THROW(detail::stop_receiver(receiver), std::runtime_error);
  // Destroying a still-joinable thread calls std::terminate, so a failed join
  // has to leave the receiver owned: a control-thread caller can retry, and
  // destruction reports the failure rather than killing the process. Resetting
  // inside a try instead would swallow it and leave the thread running.
  ASSERT_TRUE(receiver.has_value());
  EXPECT_EQ(unsubscribes, 1);
  receiver->fail = false;
  EXPECT_NO_THROW(detail::stop_receiver(receiver));
  EXPECT_FALSE(receiver.has_value());
  EXPECT_EQ(unsubscribes, 2);
  // Stopping what is already stopped asks nothing of the socket.
  EXPECT_NO_THROW(detail::stop_receiver(receiver));
  EXPECT_EQ(unsubscribes, 2);
}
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

SeyondSensorConfiguration configuration(SeyondSensorModel model = SeyondSensorModel::ROBIN_W)
{
  SeyondSensorConfiguration config{};
  config.sensor_model = model;
  config.connection.sensor_ip = "127.0.0.1";
  config.connection.host_ip = "127.0.0.1";
  config.connection.netmask = "255.0.0.0";
  config.connection.gateway = "127.0.0.1";
  config.connection.udp_port = 0;
  config.connection.udp_message_port = 2372;
  config.connection.udp_status_port = 2373;
  return config;
}

TEST(SeyondTransport, FrameSyncIsWrittenPerModelAndOnlyWhenItDiffers)
{
  // HummingbirdD1 keeps frame sync in "frame_sync" and answers in INI; RobinE1X
  // keeps it in "frame_sync_w" under different key names and answers in JSON.
  // Both are the replies Seyond and the sensors produced in December 2026.
  struct ModelCase
  {
    SeyondSensorModel model;
    std::string section;
    std::string matching_reply;
  };
  const std::vector<ModelCase> cases = {
    {SeyondSensorModel::HUMMINGBIRD_D1, "frame_sync",
     "[frame_sync]\nenable = 1\ntarget_time = 0\nh_angle = -60\nv_angle = 0\nprecision = 0.5\n\n"},
    {SeyondSensorModel::ROBIN_E1X, "frame_sync_w",
     R"({"response":{"enable":"1","time_stamp":"0","hangle":"-60.0","vangle":"0.0",)"
     R"("precision":"0.5"},"status":"Success"})"
     "\n\n"}};

  for (const auto & model_case : cases) {
    const std::string read_command = "get_i_config " + model_case.section;

    // A sensor that does not have the setting yet must be written to, and the
    // value must reach it as literal JSON rather than percent-encoded.
    {
      SensorServer http(true, [](const auto &) { return "OK"; });
      SensorServer tcp(false, [&](const std::string & command) -> std::string {
        if (command == "get_network")
          return "IP = 127.0.0.1\nmask = 255.0.0.0\ngateway = 127.0.0.1\n\n";
        if (command == read_command) return "[" + model_case.section + "]\nenable = 0\n\n";
        return "OK\n\n";
      });
      auto config = configuration(model_case.model);
      config.frame_sync.target_time = 0;
      config.frame_sync.h_angle = -60.0;
      config.frame_sync.v_angle = 0.0;
      config.frame_sync.precision = 0.5;
      SeyondHwInterface hw(config, {http.port(), tcp.port()});
      ASSERT_EQ(hw.setup_sensor(config), Status::OK) << model_case.model;

      const auto attributes = http.requests();
      const auto written =
        std::find_if(attributes.begin(), attributes.end(), [](const std::string & request) {
          return request.find("set_target_sync") != std::string::npos;
        });
      ASSERT_NE(written, attributes.end()) << model_case.model;
      // Seyond's own command is unescaped JSON in the query string.
      EXPECT_EQ(
        *written, R"(/command/?set_target_sync={"h_angle":-60.0,"precision":0.5,"save":1,)"
                  R"("target_time":0,"v_angle":0.0})")
        << model_case.model;
      EXPECT_EQ(written->find('%'), std::string::npos) << *written;

      // The section is read before anything is written, and only that section.
      const auto commands = tcp.requests();
      EXPECT_NE(std::find(commands.begin(), commands.end(), read_command), commands.end());
      for (const auto & command : commands) {
        if (command.find("frame_sync") == std::string::npos) continue;
        EXPECT_EQ(command, read_command) << "unexpected frame-sync command";
      }
    }

    // A sensor already reporting those values is left alone.
    {
      SensorServer http(true, [](const auto &) { return "OK"; });
      SensorServer tcp(false, [&](const std::string & command) -> std::string {
        if (command == "get_network")
          return "IP = 127.0.0.1\nmask = 255.0.0.0\ngateway = 127.0.0.1\n\n";
        if (command == read_command) return model_case.matching_reply;
        return "OK\n\n";
      });
      auto config = configuration(model_case.model);
      config.frame_sync.target_time = 0;
      config.frame_sync.h_angle = -60.0;
      config.frame_sync.v_angle = 0.0;
      config.frame_sync.precision = 0.5;
      SeyondHwInterface hw(config, {http.port(), tcp.port()});
      ASSERT_EQ(hw.setup_sensor(config), Status::OK) << model_case.model;
      for (const auto & request : http.requests()) {
        EXPECT_EQ(request.find("set_target_sync"), std::string::npos) << request;
      }
    }
  }

  // Left unset, frame sync is persistent device state the driver must not touch.
  {
    SensorServer http(true, [](const auto &) { return "OK"; });
    SensorServer tcp(false, [](const std::string & command) -> std::string {
      if (command == "get_network")
        return "IP = 127.0.0.1\nmask = 255.0.0.0\ngateway = 127.0.0.1\n\n";
      return "OK\n\n";
    });
    auto config = configuration(SeyondSensorModel::HUMMINGBIRD_D1);
    ASSERT_EQ(config.frame_sync.target_time, k_seyond_frame_sync_unchanged);
    SeyondHwInterface hw(config, {http.port(), tcp.port()});
    ASSERT_EQ(hw.setup_sensor(config), Status::OK);
    for (const auto & request : http.requests()) {
      EXPECT_EQ(request.find("target_sync"), std::string::npos) << request;
    }
    for (const auto & command : tcp.requests()) {
      EXPECT_EQ(command.find("frame_sync"), std::string::npos) << command;
    }
  }

  // No source describes frame sync for FalconK, so asking for it is refused
  // before any command is sent rather than acknowledged and ignored.
  {
    SensorServer http(true, [](const auto &) { return "OK"; });
    SensorServer tcp(false, [](const auto &) { return "OK\n\n"; });
    auto config = configuration(SeyondSensorModel::FALCON_K);
    config.frame_sync.target_time = 0;
    SeyondHwInterface hw(config, {http.port(), tcp.port()});
    EXPECT_EQ(hw.setup_sensor(config), Status::SENSOR_CONFIG_ERROR);
    for (const auto & request : http.requests()) {
      EXPECT_EQ(request.find("target_sync"), std::string::npos) << request;
    }
  }
}

TEST(SeyondTransport, SetupSendsOnlyTheModesEachModelPublishes)
{
  SensorServer http(true, [](const auto &) { return "OK"; });
  // The sensor reports a different netmask and gateway, so setup must write them.
  SensorServer tcp(false, [](const std::string & command) -> std::string {
    if (command == "get_network")
      return "IP = 127.0.0.1\nmask = 255.255.255.0\ngateway = 10.0.0.1\n\n";
    return "OK\n\n";
  });

  // Each model with a rate its documentation allows, and whether it has a second
  // return or an NTP clock. Every model's rate goes to the one key the vendor
  // SDK uses for all of them, "motor galvo_framerate".
  struct ModelCase
  {
    SeyondSensorModel model;
    double frame_rate;
    bool dual_return;
    bool ntp;
  };
  const std::vector<ModelCase> cases = {
    {SeyondSensorModel::FALCON_K, 10.0, true, true},
    {SeyondSensorModel::ROBIN_W, 20.0, true, false},
    {SeyondSensorModel::ROBIN_E1X, 10.0, true, false},
    {SeyondSensorModel::HUMMINGBIRD_D1, 10.0, false, false}};

  for (const auto & model_case : cases) {
    for (auto mode : {ReturnMode::STRONGEST, ReturnMode::DUAL, ReturnMode::DUAL_LAST_STRONGEST}) {
      for (auto sync :
           {SeyondSyncMode::HOST, SeyondSyncMode::PTP, SeyondSyncMode::GPS,
            SeyondSyncMode::EXTERNAL_FILE, SeyondSyncMode::NTP}) {
        auto config = configuration(model_case.model);
        config.return_mode = mode;
        config.sync_mode = sync;
        config.frame_rate = model_case.frame_rate;
        config.horizontal_roi = 1.5;
        config.vertical_roi = -2.5;
        const bool supported = (mode == ReturnMode::STRONGEST || model_case.dual_return) &&
                               (sync == SeyondSyncMode::HOST || sync == SeyondSyncMode::PTP ||
                                (model_case.ntp && sync == SeyondSyncMode::NTP));
        SeyondHwInterface hw(config, {http.port(), tcp.port()});
        EXPECT_EQ(hw.setup_sensor(config), supported ? Status::OK : Status::SENSOR_CONFIG_ERROR)
          << model_case.model << ' ' << static_cast<int>(mode) << ' ' << static_cast<int>(sync);
      }
    }
  }

  const auto commands = tcp.requests();
  const auto sent = [&commands](const std::string & command) {
    return std::find(commands.begin(), commands.end(), command) != commands.end();
  };
  EXPECT_TRUE(sent("set_network 127 0 0 1 255 0 0 0 127 0 0 1"));
  // save_config and set_save_network appear in no SDK source and in no manual.
  // Sending a command the firmware does not have earns an error reply, which a
  // setup that treats it as a step would then fail on.
  EXPECT_FALSE(sent("save_config"));
  EXPECT_TRUE(sent("set_i_config motor galvo_framerate 10.000000"));
  EXPECT_TRUE(sent("set_i_config motor galvo_framerate 20.000000"));
  // Every model's rate goes to the key the vendor SDK uses for all of them.
  // No other config key may carry a frame rate, whichever model is configured.
  for (const auto & command : commands) {
    if (command.rfind("set_i_config", 0) == 0 && command.find("rate") != std::string::npos) {
      EXPECT_EQ(command.rfind("set_i_config motor galvo_framerate ", 0), 0u) << command;
    }
  }
  // Only FalconK may be told to use NTP, and no model may be told to use GPS or
  // a time file, so those clock settings never reach a sensor.
  EXPECT_TRUE(sent("set_i_config time time_stamping 0"));
  EXPECT_TRUE(sent("set_i_config time time_stamping 1"));
  EXPECT_TRUE(sent("set_i_config time time_stamping 4"));
  EXPECT_FALSE(sent("set_i_config time time_stamping 2"));
  EXPECT_FALSE(sent("set_i_config time time_stamping 3"));

  const auto attributes = http.requests();
  for (const auto & attribute :
       {"/command/?set_return_mode=1", "/command/?set_return_mode=2", "/command/?set_return_mode=3",
        "/command/?set_roi=1.500000,-2.500000", "/command/?set_mode=3", "/command/?set_enabled=1",
        "/command/?set_udp_ports_ip=0,2372,2373"}) {
    EXPECT_NE(std::find(attributes.begin(), attributes.end(), attribute), attributes.end())
      << attribute;
  }
  EXPECT_EQ(
    std::find(attributes.begin(), attributes.end(), "/command/?set_save_network=1"),
    attributes.end());
  std::string response;
  SeyondHwInterface hw(configuration(), {http.port(), tcp.port()});
  EXPECT_EQ(hw.get_time_sync_configuration(response), Status::OK);
  EXPECT_EQ(response, "OK");
}

TEST(SeyondSensorState, ParsesEveryNetworkReplyFormat)
{
  for (const std::string reply :
       {R"({"response":{"IPv4":{"IP":"10.0.0.2","NETWORK":"255.255.0.0","GATEWAY":"10.0.0.1"}}})",
        "IP=10.0.0.2 netmask=255.255.0.0 gateway=10.0.0.1",
        "[network]\nIP = 10.0.0.2\nmask = 255.255.0.0\ngateway = 10.0.0.1\n"}) {
    const auto state = detail::parse_network_reply(reply);
    ASSERT_TRUE(state) << reply;
    EXPECT_EQ(state->netmask, "255.255.0.0");
    EXPECT_EQ(state->gateway, "10.0.0.1");
  }
  EXPECT_FALSE(detail::parse_network_reply("OK"));
  EXPECT_FALSE(detail::parse_network_reply(""));
}

TEST(SeyondSensorState, ComparesOnlyTheFieldsBeingWritten)
{
  EXPECT_TRUE(detail::setting_matches("2", "2"));
  EXPECT_TRUE(detail::setting_matches(" 10.000\n", "10.000000"));
  EXPECT_TRUE(detail::setting_matches("1.5,-2.5", "1.500000,-2.500000"));
  // Ports match even when the sensor also reports its destination address.
  EXPECT_TRUE(detail::setting_matches("2371,2372,2373,10.0.0.5,0,0", "2371,2372,2373"));
  EXPECT_FALSE(detail::setting_matches("2371,2372", "2371,2372,2373"));
  EXPECT_FALSE(detail::setting_matches("3", "2"));
  EXPECT_FALSE(detail::setting_matches("OK", "1"));
  EXPECT_EQ(
    detail::parse_i_config_value(
      "[time]\ntime_stamping = 1\n[motor]\nx = 2\n", "time", "time_stamping"),
    "1");
  EXPECT_EQ(
    detail::parse_i_config_value(
      R"({"response":{"galvo_framerate":10}})", "motor", "galvo_framerate"),
    "10");
  EXPECT_FALSE(detail::parse_i_config_value("OK", "time", "time_stamping"));
}

TEST(SeyondTransport, SetupLeavesSettingsThatAlreadyMatchAlone)
{
  auto config = configuration();
  config.return_mode = ReturnMode::STRONGEST;
  config.reflectance_mode = SeyondReflectanceMode::REFLECTIVITY;
  config.sync_mode = SeyondSyncMode::PTP;
  config.frame_rate = 10.0;
  config.horizontal_roi = 1.5;
  config.vertical_roi = -2.5;
  SensorServer http(true, [](const std::string & request) -> std::string {
    if (request == "/command/?get_udp_ports_ip") return "0,2372,2373,127.0.0.1";
    if (request == "/command/?get_reflectance_mode") return "2";
    if (request == "/command/?get_return_mode") return "1";
    if (request == "/command/?get_roi") return "1.5,-2.5";
    if (request == "/command/?get_enabled") return "1";
    if (request == "/command/?get_mode") return "3";
    return "OK";
  });
  SensorServer tcp(false, [](const std::string & command) -> std::string {
    if (command == "get_network")
      return "IP = 127.0.0.1\nmask = 255.0.0.0\ngateway = 127.0.0.1\n\n";
    if (command == "get_i_config time time_stamping") return "[time]\ntime_stamping = 1\n\n";
    if (command == "get_i_config motor galvo_framerate") {
      return R"({"response":{"galvo_framerate":10}})"
             "\n\n";
    }
    return "OK\n\n";
  });
  SeyondHwInterface hw(config, {http.port(), tcp.port()});
  ASSERT_EQ(hw.setup_sensor(config), Status::OK);
  for (const auto & request : http.requests()) {
    EXPECT_EQ(request.find("set_"), std::string::npos) << request;
  }
  for (const auto & command : tcp.requests()) {
    EXPECT_EQ(command.rfind("set_", 0), std::string::npos) << command;
  }
}

TEST(SeyondTransport, SetupNeverWritesTheNetworkBlindOrClearsAGateway)
{
  const auto network_writes = [](const std::string & reply, const std::string & gateway) {
    SensorServer http(true, [](const auto &) { return "OK"; });
    SensorServer tcp(false, [reply](const std::string & command) -> std::string {
      return command == "get_network" ? reply : "OK\n\n";
    });
    auto config = configuration();
    config.connection.gateway = gateway;
    SeyondHwInterface hw(config, {http.port(), tcp.port()});
    EXPECT_EQ(hw.setup_sensor(config), Status::OK);
    std::vector<std::string> writes;
    for (const auto & command : tcp.requests()) {
      if (command.rfind("set_network", 0) == 0) writes.push_back(command);
    }
    return writes;
  };
  // Unreadable: leave the persistent network block alone.
  EXPECT_TRUE(network_writes("OK\n\n", "127.0.0.1").empty());
  // Unset gateway: keep the sensor's own while correcting the netmask.
  EXPECT_EQ(
    network_writes("IP = 127.0.0.1\nmask = 255.255.255.0\ngateway = 10.1.2.3\n\n", ""),
    (std::vector<std::string>{"set_network 127 0 0 1 255 0 0 0 10 1 2 3"}));
  // Already right, including a kept gateway: nothing to write.
  EXPECT_TRUE(
    network_writes("IP = 127.0.0.1\nmask = 255.0.0.0\ngateway = 10.1.2.3\n\n", "").empty());
}

TEST(SeyondTransport, AFalconRoiBeyondItsPublishedTravelNeverReachesTheSensor)
{
  SensorServer http(true, [](const auto &) { return "OK"; });
  SensorServer tcp(false, [](const auto &) { return "OK\n\n"; });
  auto config = configuration(SeyondSensorModel::FALCON_K);
  config.frame_rate = 10.0;
  config.horizontal_roi = 20.0;
  config.vertical_roi = 6.0;
  {
    SeyondHwInterface hw(config, {http.port(), tcp.port()});
    EXPECT_EQ(hw.setup_sensor(config), Status::OK);
  }
  EXPECT_NE(
    std::find(
      http.requests().begin(), http.requests().end(), "/command/?set_roi=20.000000,6.000000"),
    http.requests().end());

  // Falcon Kinetic manual 3.3.5 stops at 20 degrees horizontally and 6 vertically.
  const auto before = http.requests().size();
  config.vertical_roi = 6.5;
  SeyondHwInterface rejected(config, {http.port(), tcp.port()});
  EXPECT_EQ(rejected.setup_sensor(config), Status::SENSOR_CONFIG_ERROR);
  EXPECT_EQ(http.requests().size(), before);
}

TEST(SeyondTransport, LiveMeasurementChangesDoNotRestartUdpOrRewriteNetwork)
{
  SensorServer http(true, [](const auto &) { return "OK"; });
  SensorServer tcp(false, [](const auto &) { return "OK\n\n"; });
  auto config = configuration();
  config.setup_sensor = false;
  SeyondHwInterface hw(config, {http.port(), tcp.port()});
  ASSERT_EQ(hw.register_scan_callback([](auto &, const auto &) {}), Status::OK);
  ASSERT_EQ(hw.sensor_interface_start(), Status::OK);
  config.return_mode = ReturnMode::DUAL;
  config.reflectance_mode = SeyondReflectanceMode::INTENSITY;
  config.sync_mode = SeyondSyncMode::PTP;
  config.frame_rate = 10;
  config.horizontal_roi = 1.5;
  config.vertical_roi = -2.5;
  ASSERT_EQ(hw.apply_measurement_settings(config), Status::OK);
  const auto requests = http.requests();
  EXPECT_EQ(
    requests, (std::vector<std::string>{
                "/command/?set_return_mode=2", "/command/?set_reflectance_mode=1",
                "/command/?set_roi=1.500000,-2.500000"}));
  EXPECT_EQ(
    tcp.requests(),
    (std::vector<std::string>{
      "set_i_config time time_stamping 1", "set_i_config motor galvo_framerate 10.000000"}));
  EXPECT_FALSE(hw.receive_state().destination_ip.empty());
  EXPECT_EQ(hw.apply_measurement_settings(config), Status::OK);
  EXPECT_EQ(http.requests(), requests);
  for (double rejected : {4.0, 9.0, 20.5}) {
    // 9 Hz is inside the SDK tool's 5-20 band and under Robin-W's published floor.
    config.frame_rate = rejected;
    EXPECT_EQ(hw.apply_measurement_settings(config), Status::SENSOR_CONFIG_ERROR) << rejected;
    EXPECT_EQ(http.requests(), requests);
  }
}

TEST(SeyondTransport, MeasurementFailureDoesNotCommitTheCandidate)
{
  auto config = configuration();
  SeyondHwInterface hw(config, {0, 0});
  config.return_mode = ReturnMode::DUAL;
  EXPECT_EQ(hw.apply_measurement_settings(config), Status::HTTP_CONNECTION_ERROR);
  EXPECT_EQ(hw.apply_measurement_settings(config), Status::HTTP_CONNECTION_ERROR);
  config = configuration();
  config.connection.sensor_ip = "127.0.0.2";
  EXPECT_EQ(hw.apply_measurement_settings(config), Status::SENSOR_CONFIG_ERROR);
}

TEST(SeyondTransport, MeasurementWritesRejectExplicitDeviceErrorReplies)
{
  SensorServer http(true, [](const auto &) { return "Error: unsupported"; });
  SensorServer tcp(false, [](const auto &) { return "FAIL rejected\n\n"; });
  auto config = configuration();
  SeyondHwInterface hw(config, {http.port(), tcp.port()});
  config.return_mode = ReturnMode::DUAL;
  EXPECT_EQ(hw.apply_measurement_settings(config), Status::SENSOR_CONFIG_ERROR);
  config = configuration();
  config.sync_mode = SeyondSyncMode::PTP;
  EXPECT_EQ(hw.apply_measurement_settings(config), Status::SENSOR_CONFIG_ERROR);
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
  EXPECT_EQ(hw.setup_sensor(config), Status::SENSOR_CONFIG_ERROR);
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

TEST(SeyondTransport, DiagnosticsCanReadWhileStoppedConfigurationIsRebuilt)
{
  SensorServer http(true, [](const auto &) { return "OK"; });
  SensorServer tcp(false, [](const auto &) { return "OK\n\n"; });
  const auto config = configuration();
  SeyondHwInterface hw(config, {http.port(), tcp.port()});
  std::atomic<int> failures{0};
  std::thread monitor([&] {
    for (int i = 0; i < 10; ++i) {
      std::string response;
      if (hw.get_attribute("return_mode", response) != Status::OK || response != "OK") ++failures;
    }
  });
  for (int i = 0; i < 3; ++i) EXPECT_EQ(hw.setup_sensor(config), Status::OK);
  monitor.join();
  EXPECT_EQ(failures.load(), 0);
}

TEST(SeyondTransport, InvalidControlsDoNotPartiallyConfigureTheDevice)
{
  SensorServer http(true, [](const auto &) { return "OK"; });
  SensorServer tcp(false, [](const auto &) { return "OK\n\n"; });
  auto config = configuration();
  SeyondHwInterface hw(config, {http.port(), tcp.port()});
  config.horizontal_roi = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(hw.setup_sensor(config), Status::SENSOR_CONFIG_ERROR);
  config.horizontal_roi = 0;
  for (double invalid : {-1.0, 4.99, 20.01, std::numeric_limits<double>::infinity()}) {
    config.frame_rate = invalid;
    EXPECT_EQ(hw.setup_sensor(config), Status::SENSOR_CONFIG_ERROR);
  }
  config.frame_rate = 0;
  config.reflectance_mode = static_cast<SeyondReflectanceMode>(255);
  EXPECT_EQ(hw.setup_sensor(config), Status::SENSOR_CONFIG_ERROR);
  config.reflectance_mode = SeyondReflectanceMode::REFLECTIVITY;
  config.sync_mode = static_cast<SeyondSyncMode>(255);
  EXPECT_EQ(hw.setup_sensor(config), Status::SENSOR_CONFIG_ERROR);
  config.sync_mode = SeyondSyncMode::HOST;
  const auto model = config.sensor_model;
  for (auto invalid : {SeyondSensorModel::UNKNOWN, static_cast<SeyondSensorModel>(255)}) {
    config.sensor_model = invalid;
    EXPECT_EQ(hw.setup_sensor(config), Status::SENSOR_CONFIG_ERROR);
  }
  config.sensor_model = model;
  config.connection.netmask = "255.0.255.0";
  EXPECT_EQ(hw.setup_sensor(config), Status::SENSOR_CONFIG_ERROR);
  config.connection.netmask = "255.0.0.0";
  config.connection.sensor_ip = "invalid";
  EXPECT_EQ(hw.setup_sensor(config), Status::SENSOR_CONFIG_ERROR);
  EXPECT_TRUE(http.requests().empty());
  EXPECT_TRUE(tcp.requests().empty());
}

TEST(SeyondTransport, NonfiniteNetworkCalibrationDoesNotPoisonGeometry)
{
  SensorServer http(true, [](const auto &) { return "nan"; });
  auto config = configuration();
  config.sensor_model = SeyondSensorModel::FALCON_K;
  SeyondHwInterface hw(config, {http.port(), 0});
  const auto calibration = hw.get_calibration();
  ASSERT_TRUE(calibration.has_value());
  EXPECT_DOUBLE_EQ(calibration.value().v_angle_offset, 0.0);
}

TEST(SeyondTransport, DestructionJoinsTheCallbackBeforeDestroyingReceiveState)
{
  auto config = configuration();
  config.setup_sensor = false;
  connections::SockFd reservation{socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0)};
  ASSERT_GE(reservation.get(), 0);
  ASSERT_TRUE(reservation.setsockopt(SOL_SOCKET, SO_REUSEADDR, 1).has_value());
  sockaddr_in endpoint{};
  endpoint.sin_family = AF_INET;
  endpoint.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  ASSERT_EQ(bind(reservation.get(), reinterpret_cast<sockaddr *>(&endpoint), sizeof(endpoint)), 0);
  socklen_t size = sizeof(endpoint);
  ASSERT_EQ(getsockname(reservation.get(), reinterpret_cast<sockaddr *>(&endpoint), &size), 0);
  config.connection.udp_port = ntohs(endpoint.sin_port);
  std::atomic<bool> entered{false};
  std::atomic<bool> finished{false};
  auto hw = std::make_unique<SeyondHwInterface>(config);
  auto * interface = hw.get();
  ASSERT_EQ(
    hw->register_scan_callback([&](auto &, const auto &) {
      entered = true;
      EXPECT_EQ(interface->sensor_interface_stop(), Status::SENSOR_CONFIG_ERROR);
      EXPECT_EQ(interface->sensor_interface_start(), Status::SENSOR_CONFIG_ERROR);
      EXPECT_EQ(interface->setup_sensor(config), Status::SENSOR_CONFIG_ERROR);
      EXPECT_EQ(
        interface->register_scan_callback([](auto &, const auto &) {}),
        Status::SENSOR_CONFIG_ERROR);
      EXPECT_FALSE(interface->get_calibration().has_value());
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      EXPECT_TRUE(interface->receive_state().passive);
      finished = true;
    }),
    Status::OK);
  ASSERT_EQ(hw->sensor_interface_start(), Status::OK);
  reservation = connections::SockFd{};
  connections::SockFd sender{socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0)};
  ASSERT_GE(sender.get(), 0);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (!entered && std::chrono::steady_clock::now() < deadline) {
    EXPECT_EQ(
      sendto(sender.get(), "x", 1, 0, reinterpret_cast<sockaddr *>(&endpoint), sizeof(endpoint)),
      1);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_TRUE(entered);
  hw.reset();
  EXPECT_TRUE(finished);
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
  std::vector<std::string> expected_control;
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
      // HummingbirdD1 streams on its own and is never sent a direct start, so
      // it has no streaming control connection to be told to stop either.
      if (!passive && model != SeyondSensorModel::HUMMINGBIRD_D1) {
        expected_control.push_back("start");
        expected_control.push_back("start direct " + std::to_string(config.connection.udp_port));
        expected_control.push_back("stop");
      }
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
      EXPECT_TRUE(hw.receive_state().destination_ip.empty());
    }
  }
  if (passive) {
    EXPECT_TRUE(http.requests().empty());
    EXPECT_TRUE(tcp.requests().empty());
  } else {
    // A stop has to reach the sensor on the same control connection the start
    // opened. Without it the sensor keeps streaming into a socket nobody is
    // reading, and only the exact sequence shows that each stop followed its
    // own start rather than being sent once at teardown.
    EXPECT_EQ(tcp.requests(), expected_control);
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

TEST(SeyondTransport, PassiveUnicastFiltersSourcePortWithoutRestrictingSenderIp)
{
  for (auto model :
       {SeyondSensorModel::FALCON_K, SeyondSensorModel::ROBIN_W, SeyondSensorModel::ROBIN_E1X,
        SeyondSensorModel::HUMMINGBIRD_D1}) {
    SCOPED_TRACE(static_cast<int>(model));
    connections::SockFd sender{socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0)};
    connections::SockFd wrong_sender{socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0)};
    connections::SockFd reservation{socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0)};
    ASSERT_GE(sender.get(), 0);
    ASSERT_GE(wrong_sender.get(), 0);
    ASSERT_GE(reservation.get(), 0);
    ASSERT_TRUE(reservation.setsockopt(SOL_SOCKET, SO_REUSEADDR, 1).has_value());
    sockaddr_in source{};
    source.sin_family = AF_INET;
    ASSERT_EQ(inet_pton(AF_INET, "127.0.0.2", &source.sin_addr), 1);
    ASSERT_EQ(bind(sender.get(), reinterpret_cast<sockaddr *>(&source), sizeof(source)), 0);
    ASSERT_EQ(bind(wrong_sender.get(), reinterpret_cast<sockaddr *>(&source), sizeof(source)), 0);
    socklen_t size = sizeof(source);
    ASSERT_EQ(getsockname(sender.get(), reinterpret_cast<sockaddr *>(&source), &size), 0);
    sockaddr_in destination{};
    destination.sin_family = AF_INET;
    destination.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    ASSERT_EQ(
      bind(reservation.get(), reinterpret_cast<sockaddr *>(&destination), sizeof(destination)), 0);
    ASSERT_EQ(getsockname(reservation.get(), reinterpret_cast<sockaddr *>(&destination), &size), 0);

    auto config = configuration();
    config.sensor_model = model;
    config.setup_sensor = false;
    config.connection.udp_port = ntohs(destination.sin_port);
    config.connection.udp_source_port = ntohs(source.sin_port);
    std::mutex mutex;
    std::condition_variable ready;
    std::vector<uint8_t> received;
    SeyondHwInterface hw(config, {0, 0});
    ASSERT_EQ(
      hw.register_scan_callback([&](auto & data, const auto &) {
        std::lock_guard lock(mutex);
        received = data;
        ready.notify_one();
      }),
      Status::OK);
    ASSERT_EQ(hw.sensor_interface_start(), Status::OK);
    ASSERT_EQ(
      sendto(
        wrong_sender.get(), "bad", 3, 0, reinterpret_cast<sockaddr *>(&destination),
        sizeof(destination)),
      3);
    {
      std::unique_lock lock(mutex);
      EXPECT_FALSE(
        ready.wait_for(lock, std::chrono::milliseconds(100), [&] { return !received.empty(); }));
    }
    ASSERT_EQ(
      sendto(
        sender.get(), "good", 4, 0, reinterpret_cast<sockaddr *>(&destination),
        sizeof(destination)),
      4);
    {
      std::unique_lock lock(mutex);
      ASSERT_TRUE(ready.wait_for(lock, std::chrono::seconds(2), [&] { return !received.empty(); }));
      EXPECT_EQ(std::string(received.begin(), received.end()), "good");
    }
    EXPECT_EQ(hw.sensor_interface_stop(), Status::OK);
  }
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

TEST(SeyondTransport, ReportsASensorStreamingToAnotherHost)
{
  SensorServer http(true, [](const auto &) { return "2371,2372,2373,10.9.8.7"; });
  auto config = configuration();
  config.sensor_model = SeyondSensorModel::HUMMINGBIRD_D1;
  SeyondHwInterface hw(config, {http.port(), 0});
  ASSERT_EQ(hw.register_scan_callback([](auto &, const auto &) {}), Status::OK);
  ASSERT_EQ(hw.sensor_interface_start(), Status::OK);
  const auto state = hw.receive_state();
  EXPECT_TRUE(state.destination_from_sensor);
  EXPECT_NE(state.control_plane_message.find("10.9.8.7"), std::string::npos)
    << state.control_plane_message;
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
  EXPECT_TRUE(hw.receive_state().destination_ip.empty());
  EXPECT_TRUE(http.requests().empty());
  EXPECT_TRUE(tcp.requests().empty());
}

TEST(SeyondTransport, FailedBindDoesNotPublishReceiveState)
{
  auto config = configuration();
  config.setup_sensor = false;
  config.connection.host_ip = "invalid";
  SeyondHwInterface hw(config);
  ASSERT_EQ(hw.register_scan_callback([](auto &, const auto &) {}), Status::OK);
  for (int attempt = 0; attempt < 2; ++attempt) {
    EXPECT_EQ(hw.sensor_interface_start(), Status::UDP_CONNECTION_ERROR);
    EXPECT_TRUE(hw.receive_state().destination_ip.empty());
    EXPECT_FALSE(hw.receive_state().passive);
  }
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
