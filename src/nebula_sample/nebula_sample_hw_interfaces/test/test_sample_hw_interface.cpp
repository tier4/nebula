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

#include "nebula_sample_hw_interfaces/sample_hw_interface.hpp"

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace nebula::drivers
{
namespace
{

using namespace std::chrono_literals;  // NOLINT(build/namespaces)
using Code = SampleHwInterface::Error::Code;

constexpr uint16_t kPort = 28368;

ConnectionConfiguration make_connection()
{
  return ConnectionConfiguration{"127.0.0.1", "127.0.0.2", kPort};
}

/// Sends UDP packets to the interface from the configured sensor address
class MockSensor
{
public:
  MockSensor()
  {
    fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    int opt = 1;
    setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR | SO_REUSEPORT, &opt, sizeof(opt));
    sockaddr_in src{};
    src.sin_family = AF_INET;
    src.sin_port = htons(kPort);
    inet_pton(AF_INET, "127.0.0.2", &src.sin_addr);
    if (bind(fd_, reinterpret_cast<sockaddr *>(&src), sizeof(src)) < 0) {
      throw std::runtime_error("bind failed");
    }
    dst_.sin_family = AF_INET;
    dst_.sin_port = htons(kPort);
    inet_pton(AF_INET, "127.0.0.1", &dst_.sin_addr);
  }
  ~MockSensor() { close(fd_); }

  void send(const std::vector<uint8_t> & payload)
  {
    sendto(
      fd_, payload.data(), payload.size(), 0, reinterpret_cast<const sockaddr *>(&dst_),
      sizeof(dst_));
  }

private:
  int fd_{-1};
  sockaddr_in dst_{};
};

TEST(SampleHwInterfaceTest, ErrorCodesHaveDescriptiveMessages)
{
  EXPECT_STREQ(
    SampleHwInterface::to_cstr(Code::CALLBACK_NOT_REGISTERED), "callback not registered");
  EXPECT_STREQ(SampleHwInterface::to_cstr(Code::INVALID_CALLBACK), "invalid callback");
  EXPECT_STREQ(SampleHwInterface::to_cstr(Code::INVALID_OPERATION), "invalid operation");
  EXPECT_STREQ(SampleHwInterface::to_cstr(Code::SOCKET_OPEN_FAILED), "failed to open UDP socket");
  EXPECT_STREQ(SampleHwInterface::to_cstr(Code::SOCKET_CLOSE_FAILED), "failed to close UDP socket");
  EXPECT_STREQ(SampleHwInterface::to_cstr(static_cast<Code>(99)), "unknown hardware error");
}

TEST(SampleHwInterfaceTest, StartRequiresARegisteredCallback)
{
  SampleHwInterface interface(make_connection());

  const auto result = interface.sensor_interface_start();
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().code, Code::CALLBACK_NOT_REGISTERED);
  EXPECT_EQ(
    result.error().message, "Cannot start sensor interface before registering a packet callback");
}

TEST(SampleHwInterfaceTest, RegisteringAnEmptyCallbackIsRejected)
{
  SampleHwInterface interface(make_connection());

  const auto result = interface.register_scan_callback(nullptr);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().code, Code::INVALID_CALLBACK);
  EXPECT_EQ(result.error().message, "Cannot register an empty packet callback");
  // The failed registration did not register anything
  EXPECT_EQ(interface.sensor_interface_start().error().code, Code::CALLBACK_NOT_REGISTERED);
}

TEST(SampleHwInterfaceTest, DeliversPacketsAndSupportsRestartAndStop)
{
  SampleHwInterface interface(make_connection());

  std::mutex mutex;
  std::vector<std::vector<uint8_t>> received;
  ASSERT_TRUE(interface
                .register_scan_callback(
                  [&](std::vector<uint8_t> & packet, const connections::UdpSocket::RxMetadata &) {
                    std::lock_guard<std::mutex> lock(mutex);
                    received.push_back(packet);
                  })
                .has_value());

  ASSERT_TRUE(interface.sensor_interface_start().has_value());
  // Starting an active interface is a no-op
  ASSERT_TRUE(interface.sensor_interface_start().has_value());

  // The callback cannot be replaced while the interface is active
  const auto replace = interface.register_scan_callback(
    [](std::vector<uint8_t> &, const connections::UdpSocket::RxMetadata &) {});
  ASSERT_FALSE(replace.has_value());
  EXPECT_EQ(replace.error().code, Code::INVALID_OPERATION);
  EXPECT_EQ(
    replace.error().message, "Cannot replace packet callback while sensor interface is active");

  MockSensor sensor;
  const std::vector<uint8_t> payload{9, 8, 7, 6, 5};
  for (int i = 0; i < 100; ++i) {
    sensor.send(payload);
    std::this_thread::sleep_for(10ms);
    std::lock_guard<std::mutex> lock(mutex);
    if (!received.empty()) break;
  }
  {
    std::lock_guard<std::mutex> lock(mutex);
    ASSERT_FALSE(received.empty());
    EXPECT_EQ(received.front(), payload);
  }

  ASSERT_TRUE(interface.sensor_interface_stop().has_value());
  // Stopping twice is fine
  ASSERT_TRUE(interface.sensor_interface_stop().has_value());

  // After stopping, packets are no longer delivered
  std::this_thread::sleep_for(50ms);
  size_t count_after_stop;
  {
    std::lock_guard<std::mutex> lock(mutex);
    count_after_stop = received.size();
  }
  sensor.send(payload);
  std::this_thread::sleep_for(100ms);
  {
    std::lock_guard<std::mutex> lock(mutex);
    EXPECT_EQ(received.size(), count_after_stop);
  }

  // ... and it can be restarted
  ASSERT_TRUE(interface.sensor_interface_start().has_value());
  const auto before_restart = [&] {
    std::lock_guard<std::mutex> lock(mutex);
    return received.size();
  }();
  for (int i = 0; i < 100; ++i) {
    sensor.send(payload);
    std::this_thread::sleep_for(10ms);
    std::lock_guard<std::mutex> lock(mutex);
    if (received.size() > before_restart) break;
  }
  {
    std::lock_guard<std::mutex> lock(mutex);
    EXPECT_GT(received.size(), before_restart);
  }
  EXPECT_TRUE(interface.sensor_interface_stop().has_value());
}

TEST(SampleHwInterfaceTest, StoppingANeverStartedInterfaceSucceeds)
{
  SampleHwInterface interface(make_connection());
  EXPECT_TRUE(interface.sensor_interface_stop().has_value());
}

TEST(SampleHwInterfaceTest, StartFailuresAreReportedAsSocketErrors)
{
  const auto noop = [](std::vector<uint8_t> &, const connections::UdpSocket::RxMetadata &) {};

  // 192.0.2.1 (TEST-NET-1) is not a local address, so binding to it fails
  SampleHwInterface unbindable(ConnectionConfiguration{"192.0.2.1", "127.0.0.2", kPort});
  ASSERT_TRUE(unbindable.register_scan_callback(noop).has_value());
  const auto bind_result = unbindable.sensor_interface_start();
  ASSERT_FALSE(bind_result.has_value());
  EXPECT_EQ(bind_result.error().code, Code::SOCKET_OPEN_FAILED);
  EXPECT_EQ(bind_result.error().message.rfind("Failed to open UDP socket: ", 0), 0u)
    << bind_result.error().message;

  // A malformed address is a configuration error
  SampleHwInterface malformed(ConnectionConfiguration{"not an ip", "127.0.0.2", kPort});
  ASSERT_TRUE(malformed.register_scan_callback(noop).has_value());
  const auto malformed_result = malformed.sensor_interface_start();
  ASSERT_FALSE(malformed_result.has_value());
  EXPECT_EQ(malformed_result.error().code, Code::SOCKET_OPEN_FAILED);
  EXPECT_FALSE(malformed_result.error().message.empty());
  EXPECT_EQ(malformed.sensor_interface_stop().has_value(), true);
  EXPECT_EQ(
    malformed_result.error().message, "Invalid UDP socket configuration: Invalid IP address given");

  // Binding to the broadcast address is refused
  SampleHwInterface broadcast(ConnectionConfiguration{"255.255.255.255", "127.0.0.2", kPort});
  ASSERT_TRUE(broadcast.register_scan_callback(noop).has_value());
  const auto broadcast_result = broadcast.sensor_interface_start();
  ASSERT_FALSE(broadcast_result.has_value());
  EXPECT_EQ(broadcast_result.error().code, Code::SOCKET_OPEN_FAILED);
  EXPECT_EQ(
    broadcast_result.error().message,
    "Invalid UDP socket configuration: Do not bind to broadcast IP. Bind to 0.0.0.0 or a specific "
    "IP instead.");

  // The sensor address is validated too
  SampleHwInterface bad_sensor(ConnectionConfiguration{"127.0.0.1", "garbage", kPort});
  ASSERT_TRUE(bad_sensor.register_scan_callback(noop).has_value());
  const auto bad_sensor_result = bad_sensor.sensor_interface_start();
  ASSERT_FALSE(bad_sensor_result.has_value());
  EXPECT_EQ(bad_sensor_result.error().code, Code::SOCKET_OPEN_FAILED);
  EXPECT_EQ(
    bad_sensor_result.error().message,
    "Invalid UDP socket configuration: Invalid IP address given");
}

TEST(SampleHwInterfaceTest, ExceptionsOutsideTheSocketErrorHierarchyAreReported)
{
  // Starting the receiver thread fails with a std::system_error when the process limit is
  // exhausted. This only works for unprivileged users, so skip otherwise.
  rlimit original{};
  ASSERT_EQ(getrlimit(RLIMIT_NPROC, &original), 0);
  rlimit exhausted{1, original.rlim_max};
  if (setrlimit(RLIMIT_NPROC, &exhausted) != 0) {
    GTEST_SKIP() << "Cannot lower RLIMIT_NPROC";
  }

  SampleHwInterface interface(make_connection());
  ASSERT_TRUE(interface
                .register_scan_callback(
                  [](std::vector<uint8_t> &, const connections::UdpSocket::RxMetadata &) {})
                .has_value());
  const auto result = interface.sensor_interface_start();
  ASSERT_EQ(setrlimit(RLIMIT_NPROC, &original), 0);

  if (result.has_value()) {
    GTEST_SKIP() << "Thread creation was not limited (running as privileged user?)";
  }
  EXPECT_EQ(result.error().code, Code::SOCKET_OPEN_FAILED);
  EXPECT_EQ(
    result.error().message.rfind("Failed to open UDP socket due to unexpected error: ", 0), 0u)
    << result.error().message;
}

TEST(SampleHwInterfaceTest, StoppingFromWithinTheReceiveThreadIsReportedAsCloseFailure)
{
  SampleHwInterface interface(make_connection());

  std::mutex mutex;
  std::optional<util::expected<std::monostate, SampleHwInterface::Error>> stop_result;
  ASSERT_TRUE(interface
                .register_scan_callback(
                  [&](std::vector<uint8_t> &, const connections::UdpSocket::RxMetadata &) {
                    std::lock_guard<std::mutex> lock(mutex);
                    if (!stop_result) {
                      // Joining the receive thread from itself throws std::system_error
                      stop_result.emplace(interface.sensor_interface_stop());
                    }
                  })
                .has_value());
  ASSERT_TRUE(interface.sensor_interface_start().has_value());

  MockSensor sensor;
  for (int i = 0; i < 100; ++i) {
    sensor.send({1});
    std::this_thread::sleep_for(10ms);
    std::lock_guard<std::mutex> lock(mutex);
    if (stop_result) break;
  }

  {
    std::lock_guard<std::mutex> lock(mutex);
    ASSERT_TRUE(stop_result.has_value());
    ASSERT_FALSE(stop_result->has_value());
    EXPECT_EQ(stop_result->error().code, Code::SOCKET_CLOSE_FAILED);
    EXPECT_EQ(
      stop_result->error().message.rfind("Failed to close UDP socket due to unexpected error: ", 0),
      0u)
      << stop_result->error().message;
  }

  // The interface is still usable from the outside
  EXPECT_TRUE(interface.sensor_interface_stop().has_value());
}

}  // namespace
}  // namespace nebula::drivers
