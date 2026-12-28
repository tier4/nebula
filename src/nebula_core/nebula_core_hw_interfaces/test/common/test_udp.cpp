// Copyright 2025 TIER IV, Inc.

#include "common/test_udp/utils.hpp"
#include "nebula_core_common/util/expected.hpp"
#include "nebula_core_hw_interfaces/connections/udp.hpp"

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <gtest/internal/gtest-internal.h>
#include <sys/socket.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <future>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace nebula::drivers::connections
{

using std::chrono_literals::operator""ms;

static const char * const g_localhost_ip = "127.0.0.1";
static const char * const g_broadcast_ip = "255.255.255.255";
static const char * const g_any_ip = "0.0.0.0";
static const char * const g_multicast_group = "230.1.2.3";
static const char * const g_multicast_group2 = "230.4.5.6";

static const char * const g_sender_ip = "192.168.201.100";
static const uint16_t g_sender_port = 7373;
static const uint16_t g_host_port = 6262;

static const std::chrono::duration g_send_receive_timeout = 100ms;

UdpSocket::callback_t empty_cb()
{
  return [](const auto &, const auto &) {};
}

util::expected<uint64_t, std::string> read_sys_param(const std::string & param_fqn)
{
  std::string path = "/proc/sys/" + param_fqn;
  std::replace(path.begin(), path.end(), '.', '/');
  std::ifstream ifs{path};
  if (!ifs) return "could not read " + param_fqn;

  size_t param{};
  if (!(ifs >> param)) return param_fqn + " has unrecognized format";
  return param;
}

TEST(TestUdp, TestBasicLifecycle)
{
  ASSERT_NO_THROW(
    UdpSocket::Builder(g_localhost_ip, g_host_port).bind().subscribe(empty_cb()).unsubscribe());
}

TEST(TestUdp, TestSpecialAddressesBind)
{
  ASSERT_THROW(UdpSocket::Builder(g_broadcast_ip, g_host_port), UsageError);
  ASSERT_NO_THROW(UdpSocket::Builder(g_any_ip, g_host_port).bind());
}

TEST(TestUdp, TestBuilderInvalidIp)
{
  ASSERT_THROW(UdpSocket::Builder("invalid_ip", g_host_port), UsageError);
  ASSERT_THROW(UdpSocket::Builder("999.999.999.999", g_host_port), UsageError);
}

TEST(TestUdp, TestJoiningInvalidMulticastGroup)
{
  ASSERT_THROW(
    UdpSocket::Builder(g_localhost_ip, g_host_port).join_multicast_group(g_broadcast_ip).bind(),
    SocketError);
}

TEST(TestUdp, TestBufferResize)
{
  auto rmem_max_maybe = read_sys_param("net.core.rmem_max");
  if (!rmem_max_maybe.has_value()) GTEST_SKIP() << rmem_max_maybe.error();
  size_t rmem_max = rmem_max_maybe.value();

  // Setting buffer sizes up to and including rmem_max shall succeed
  ASSERT_NO_THROW(
    UdpSocket::Builder(g_localhost_ip, g_host_port).set_socket_buffer_size(rmem_max).bind());

  // Linux only supports sizes up to INT32_MAX
  ASSERT_THROW(
    UdpSocket::Builder(g_localhost_ip, g_host_port)
      .set_socket_buffer_size(static_cast<size_t>(INT32_MAX) + 1)
      .bind(),
    UsageError);
}

TEST(TestUdp, TestCorrectUsageIsEnforced)
{
  // The following functions can be called in any order, any number of times
  ASSERT_NO_THROW(
    UdpSocket::Builder(g_localhost_ip, g_host_port)
      .set_polling_interval(20)
      .set_socket_buffer_size(3000)
      .set_mtu(1600)
      .limit_to_sender(g_sender_ip, g_sender_port)
      .set_polling_interval(20)
      .set_socket_buffer_size(3000)
      .set_mtu(1600)
      .set_send_destination(g_sender_ip, g_sender_port)
      .limit_to_sender(g_sender_ip, g_sender_port)
      .bind());

  // Only one multicast group can be joined
  ASSERT_THROW(
    UdpSocket::Builder(g_localhost_ip, g_host_port)
      .join_multicast_group(g_multicast_group)
      .join_multicast_group(g_multicast_group2),
    UsageError);

  // Pre-existing subscriptions shall be gracefully unsubscribed when a new subscription is created
  ASSERT_NO_THROW(
    UdpSocket::Builder(g_localhost_ip, g_host_port)
      .bind()
      .subscribe(empty_cb())
      .subscribe(empty_cb()));

  // Explicitly unsubscribing shall be supported
  ASSERT_NO_THROW(
    UdpSocket::Builder(g_localhost_ip, g_host_port)
      .bind()
      .subscribe(empty_cb())
      .unsubscribe()
      .subscribe(empty_cb()));

  // Unsubscribing on a non-subscribed socket shall also be supported
  ASSERT_NO_THROW(UdpSocket::Builder(g_localhost_ip, g_host_port).bind().unsubscribe());

  // Null thread factories shall be rejected
  ASSERT_THROW(
    UdpSocket::Builder(g_localhost_ip, g_host_port).bind().subscribe(empty_cb(), nullptr),
    UsageError);
}

TEST(TestUdp, TestReceiving)
{
  const std::vector<uint8_t> payload{1, 2, 3};
  auto sock = UdpSocket::Builder(g_localhost_ip, g_host_port).bind();

  auto err_no_opt = udp_send(g_localhost_ip, g_host_port, payload);
  if (err_no_opt.has_value()) GTEST_SKIP() << strerror(err_no_opt.value());

  auto result_opt = receive_once(sock, g_send_receive_timeout);

  ASSERT_TRUE(result_opt.has_value());
  auto const & [recv_payload, metadata] = result_opt.value();
  ASSERT_EQ(recv_payload, payload);
  ASSERT_FALSE(metadata.truncated);

  // TODO(mojomex): currently cannot test timestamping on loopback interface (no timestamp produced)
}

TEST(TestUdp, TestReceivingOversized)
{
  const size_t mtu = 1500;
  std::vector<uint8_t> payload;
  payload.resize(mtu + 1, 0x42);
  auto sock = UdpSocket::Builder(g_localhost_ip, g_host_port).set_mtu(mtu).bind();

  auto err_no_opt = udp_send(g_localhost_ip, g_host_port, payload);
  if (err_no_opt.has_value()) GTEST_SKIP() << strerror(err_no_opt.value());

  auto result_opt = receive_once(sock, g_send_receive_timeout);

  ASSERT_TRUE(result_opt.has_value());
  auto const & [recv_payload, metadata] = result_opt.value();
  ASSERT_EQ(recv_payload.size(), mtu);
  ASSERT_TRUE(std::equal(recv_payload.begin(), recv_payload.end(), payload.begin()));
  ASSERT_TRUE(metadata.truncated);
}

TEST(TestUdp, TestFilteringSender)
{
  std::vector<uint8_t> payload{1, 2, 3};
  auto sock = UdpSocket::Builder(g_localhost_ip, g_host_port)
                .limit_to_sender(g_sender_ip, g_sender_port)
                .bind();

  auto err_no_opt = udp_send(g_localhost_ip, g_host_port, payload);
  if (err_no_opt.has_value()) GTEST_SKIP() << strerror(err_no_opt.value());

  auto result_opt = receive_once(sock, g_send_receive_timeout);
  ASSERT_FALSE(result_opt.has_value());
}

TEST(TestUdp, SourcePortFilteringIsExplicitAndSupportsWildcard)
{
  SockFd sender{socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0)};
  ASSERT_GE(sender.get(), 0);
  sockaddr_in source{};
  source.sin_family = AF_INET;
  source.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  ASSERT_EQ(bind(sender.get(), reinterpret_cast<sockaddr *>(&source), sizeof(source)), 0);
  socklen_t size = sizeof(source);
  ASSERT_EQ(getsockname(sender.get(), reinterpret_cast<sockaddr *>(&source), &size), 0);
  const auto source_port = ntohs(source.sin_port);
  const uint16_t other_port = source_port == 65535 ? 1 : source_port + 1;
  sockaddr_in destination{};
  destination.sin_family = AF_INET;
  destination.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  destination.sin_port = htons(g_host_port);
  const std::vector<uint8_t> payload{1, 2, 3};
  for (int mode = 0; mode < 7; ++mode) {
    SCOPED_TRACE(mode);
    UdpSocket::Builder builder(g_localhost_ip, g_host_port);
    if (mode < 4) builder.limit_to_sender(g_localhost_ip, other_port);
    if (mode > 0 && mode < 4) {
      builder.limit_to_sender_endpoint(
        g_localhost_ip, mode == 1   ? source_port
                        : mode == 2 ? other_port
                                    : 0);
    } else if (mode >= 4) {
      builder.limit_to_sender_port(mode == 4 ? source_port : mode == 5 ? other_port : 0);
    }
    auto receiver = std::move(builder).bind();
    ASSERT_EQ(
      sendto(
        sender.get(), payload.data(), payload.size(), 0,
        reinterpret_cast<const sockaddr *>(&destination), sizeof(destination)),
      static_cast<ssize_t>(payload.size()));
    const auto received = receive_once(receiver, g_send_receive_timeout);
    ASSERT_EQ(received.has_value(), mode != 2 && mode != 5);
    if (received) {
      EXPECT_EQ(received->first, payload);
    }
  }
}

TEST(TestUdp, TestMoveable)
{
  std::vector<uint8_t> payload{1, 2, 3};

  size_t n_received = 0;

  auto sock = UdpSocket::Builder(g_localhost_ip, g_host_port).bind();
  sock.subscribe([&n_received](const auto &, const auto &) { n_received++; });

  auto err_no_opt = udp_send(g_localhost_ip, g_host_port, payload);
  if (err_no_opt.has_value()) GTEST_SKIP() << strerror(err_no_opt.value());

  // The subscription moves to the new socket object
  UdpSocket sock2{std::move(sock)};
  ASSERT_TRUE(sock2.is_subscribed());

  err_no_opt = udp_send(g_localhost_ip, g_host_port, payload);
  if (err_no_opt.has_value()) GTEST_SKIP() << strerror(err_no_opt.value());

  std::this_thread::sleep_for(100ms);
  ASSERT_EQ(n_received, 2);
}

TEST(TestUdp, TestThreadFactoryCreatesReceiverThread)
{
  const std::vector<uint8_t> payload{1, 2, 3};

  std::promise<void> received_promise;
  auto received_future = received_promise.get_future();
  size_t n_factory_calls = 0;

  auto sock = UdpSocket::Builder(g_localhost_ip, g_host_port).bind();
  sock.subscribe(
    [&received_promise](const auto &, const auto &) { received_promise.set_value(); },
    [&n_factory_calls](std::function<void()> && thread_body) {
      n_factory_calls++;
      return std::thread(std::move(thread_body));
    });

  ASSERT_EQ(n_factory_calls, 1);

  auto err_no_opt = udp_send(g_localhost_ip, g_host_port, payload);
  if (err_no_opt.has_value()) GTEST_SKIP() << strerror(err_no_opt.value());

  ASSERT_EQ(received_future.wait_for(g_send_receive_timeout), std::future_status::ready);

  // Unsubscribing joins the factory-created thread without further factory calls
  sock.unsubscribe();
  ASSERT_EQ(n_factory_calls, 1);
}

TEST(TestUdp, TestThreadFactoryPersistsAcrossResubscribe)
{
  size_t n_factory_calls = 0;
  UdpSocket::thread_factory_t factory = [&n_factory_calls](std::function<void()> && thread_body) {
    n_factory_calls++;
    return std::thread(std::move(thread_body));
  };

  auto sock = UdpSocket::Builder(g_localhost_ip, g_host_port).bind();
  sock.subscribe(empty_cb(), factory);
  ASSERT_EQ(n_factory_calls, 1);

  // Unsubscribing keeps the socket usable; re-subscribing launches through the factory again
  sock.unsubscribe();
  sock.subscribe(empty_cb(), factory);
  ASSERT_EQ(n_factory_calls, 2);

  // The socket stores the factory as a member: moving a subscribed socket relaunches the
  // receiver thread through the stored factory, without the caller re-passing it
  UdpSocket sock2{std::move(sock)};
  ASSERT_TRUE(sock2.is_subscribed());
  ASSERT_EQ(n_factory_calls, 3);
}

TEST(TestUdp, TestSending)
{
  const std::vector<uint8_t> payload{1, 2, 3};

  // A socket without a send destination shall not be able to send
  auto sock = UdpSocket::Builder(g_localhost_ip, g_host_port).bind();
  ASSERT_THROW(sock.send(payload), UsageError);

  // A socket with a send destination shall be able to send
  auto sock2 = UdpSocket::Builder(g_localhost_ip, g_host_port)
                 .set_send_destination(g_localhost_ip, g_host_port)
                 .bind();
  ASSERT_NO_THROW(sock2.send(payload));

  // The sent payload shall be received by the destination
  auto result3 = receive_once(sock2, g_send_receive_timeout);
  ASSERT_TRUE(result3.has_value());
  auto const & [recv_payload, metadata] = result3.value();
  ASSERT_EQ(recv_payload, payload);
}

TEST(TestUdp, TestSetPollingInterval)
{
  ASSERT_NO_THROW(UdpSocket::Builder(g_localhost_ip, g_host_port).set_polling_interval(50).bind());
}

}  // namespace nebula::drivers::connections

int main(int argc, char * argv[])
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
};
