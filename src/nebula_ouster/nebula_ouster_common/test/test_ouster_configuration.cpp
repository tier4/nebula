// Copyright 2026 TIER IV, Inc.

#include "nebula_ouster_common/ouster_configuration.hpp"

#include <nlohmann/json.hpp>

#include <gtest/gtest.h>

namespace nebula::drivers
{

TEST(TestOusterConfiguration, DefaultUdpSocketReceiveBufferSize)
{
  ConnectionConfiguration config;
  EXPECT_EQ(config.udp_socket_receive_buffer_size_bytes, 5'400'000U);
}

TEST(TestOusterConfiguration, ConnectionJsonRoundTrip)
{
  ConnectionConfiguration config;
  config.host_ip = "192.168.1.10";
  config.sensor_ip = "192.168.1.201";
  config.data_port = 7502;
  config.udp_socket_receive_buffer_size_bytes = 12'345'678;

  nlohmann::json j = config;
  EXPECT_EQ(j.at("udp_socket_receive_buffer_size_bytes").get<uint32_t>(), 12'345'678U);

  const auto parsed = j.get<ConnectionConfiguration>();
  EXPECT_EQ(parsed.udp_socket_receive_buffer_size_bytes, 12'345'678U);
}

TEST(TestOusterConfiguration, ConnectionJsonWithoutBufferSizeUsesDefault)
{
  const nlohmann::json j = {
    {"host_ip", "192.168.1.10"}, {"sensor_ip", "192.168.1.201"}, {"data_port", 7502}};

  const auto parsed = j.get<ConnectionConfiguration>();
  EXPECT_EQ(parsed.udp_socket_receive_buffer_size_bytes, 5'400'000U);
}

}  // namespace nebula::drivers
