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

#include <nebula_core_hw_interfaces/connections/socket_utils.hpp>
#include <nebula_seyond/seyond_ros_wrapper.hpp>
#include <rclcpp/rclcpp.hpp>

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
class SeyondRosWrapperTest : public ::testing::TestWithParam<std::string>
{
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }

  rclcpp::NodeOptions options() const
  {
    rclcpp::NodeOptions result;
    result.arguments(
      {"--ros-args", "-r",
       "__ns:=/seyond_construct_" + std::to_string(getpid()) + "_" + GetParam()});
    result.append_parameter_override("launch_hw", false);
    result.append_parameter_override("setup_sensor", false);
    result.append_parameter_override("sensor_model", GetParam());
    return result;
  }

  /// A rate this model publishes, and one just outside it on either side.
  /// Robin-W is the only model its documentation gives a range; every other
  /// model takes the one rate on its datasheet.
  double supported_rate() const { return GetParam() == "RobinW" ? 15.0 : 10.0; }
  double rate_below() const { return 9.99; }
  double rate_above() const { return GetParam() == "RobinW" ? 20.01 : 10.01; }

  /// HummingbirdD1 reports a single echo only; the rest offer both duals.
  const char * supported_return_mode() const
  {
    return GetParam() == "HummingbirdD1" ? "Single" : "Dual";
  }
};

TEST_P(SeyondRosWrapperTest, ConstructsWithoutHardwareAndDeclaresReplayParameters)
{
  std::shared_ptr<nebula::ros::SeyondRosWrapper> node;
  ASSERT_NO_THROW(node = std::make_shared<nebula::ros::SeyondRosWrapper>(options()));
  EXPECT_FALSE(node->get_parameter("launch_hw").as_bool());
  EXPECT_EQ(node->get_parameter("udp_source_port").as_int(), 0);
  EXPECT_EQ(node->get_parameter("diag_span").as_int(), 1000);
  EXPECT_DOUBLE_EQ(node->get_parameter("recovery_timeout").as_double(), 10.0);
  EXPECT_TRUE(node->get_parameter("calibration_file").as_string().empty());
}

TEST_P(SeyondRosWrapperTest, RejectsInvalidDiagnosticIntervalsEvenWithoutHardware)
{
  for (const int span : {-1, 0, 65536}) {
    auto settings = options();
    settings.append_parameter_override("diag_span", span);
    EXPECT_THROW(std::make_shared<nebula::ros::SeyondRosWrapper>(settings), std::invalid_argument);
  }
}

TEST_P(SeyondRosWrapperTest, RejectsInvalidWireSettingsAtStartup)
{
  for (const auto & parameter :
       {rclcpp::Parameter("sensor_model", "not_a_sensor"),
        rclcpp::Parameter("return_mode", "not_a_return_mode"), rclcpp::Parameter("udp_port", 0),
        rclcpp::Parameter("udp_port", 65536), rclcpp::Parameter("udp_source_port", -1),
        rclcpp::Parameter("udp_status_port", 65536), rclcpp::Parameter("udp_message_port", -1),
        rclcpp::Parameter("calibration_file", "/does/not/exist/seyond-calibration.bin")}) {
    auto settings = options();
    settings.append_parameter_override(parameter.get_name(), parameter.get_parameter_value());
    EXPECT_THROW(std::make_shared<nebula::ros::SeyondRosWrapper>(settings), std::exception)
      << parameter.get_name();
  }
}

TEST_P(SeyondRosWrapperTest, ReportsUdpBindFailureAtStartup)
{
  nebula::drivers::connections::SockFd reservation{socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0)};
  ASSERT_GE(reservation.get(), 0);
  sockaddr_in endpoint{};
  endpoint.sin_family = AF_INET;
  endpoint.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  ASSERT_EQ(bind(reservation.get(), reinterpret_cast<sockaddr *>(&endpoint), sizeof(endpoint)), 0);
  socklen_t size = sizeof(endpoint);
  ASSERT_EQ(getsockname(reservation.get(), reinterpret_cast<sockaddr *>(&endpoint), &size), 0);
  auto settings = options();
  settings.append_parameter_override("launch_hw", true);
  settings.append_parameter_override("host_ip", "127.0.0.1");
  settings.append_parameter_override("sensor_ip", "127.0.0.1");
  settings.append_parameter_override("udp_port", static_cast<int>(ntohs(endpoint.sin_port)));
  try {
    auto node = std::make_shared<nebula::ros::SeyondRosWrapper>(settings);
    FAIL() << "An exclusively bound UDP port must reject the receiver";
  } catch (const std::runtime_error & error) {
    EXPECT_NE(
      std::string(error.what()).find("Failed to start Seyond hardware interface"),
      std::string::npos);
  }
}

TEST_P(SeyondRosWrapperTest, ConnectionAndCalibrationSettingsRemainReadOnly)
{
  auto node = std::make_shared<nebula::ros::SeyondRosWrapper>(options());
  for (const auto & parameter :
       {rclcpp::Parameter("launch_hw", true), rclcpp::Parameter("host_ip", "127.0.0.2"),
        rclcpp::Parameter("calibration_file", "/tmp/changed"), rclcpp::Parameter("diag_span", 50),
        rclcpp::Parameter("recovery_timeout", 2.0)}) {
    const auto original = node->get_parameter(parameter.get_name());
    const auto result = node->set_parameters_atomically({parameter});
    EXPECT_FALSE(result.successful);
    EXPECT_FALSE(result.reason.empty());
    EXPECT_EQ(node->get_parameter(parameter.get_name()), original);
  }
}

TEST_P(SeyondRosWrapperTest, RecoveryDeadlineMustBeFinitePositiveAndBounded)
{
  for (double timeout :
       {-1.0, 0.0, 120.01, std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::quiet_NaN()}) {
    auto settings = options();
    settings.append_parameter_override("recovery_timeout", timeout);
    EXPECT_THROW(std::make_shared<nebula::ros::SeyondRosWrapper>(settings), std::invalid_argument);
  }
}

TEST_P(SeyondRosWrapperTest, RecoveryRejectsTopicReplayWithoutChangingParameters)
{
  auto node = std::make_shared<nebula::ros::SeyondRosWrapper>(options());
  auto client = node->create_client<std_srvs::srv::Trigger>("~/recover");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(2)));
  auto future = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  ASSERT_EQ(
    rclcpp::spin_until_future_complete(node, future, std::chrono::seconds(2)),
    rclcpp::FutureReturnCode::SUCCESS);
  const auto response = future.get();
  EXPECT_FALSE(response->success);
  EXPECT_NE(response->message.find("topic replay"), std::string::npos);
  EXPECT_FALSE(node->get_parameter("launch_hw").as_bool());
  EXPECT_TRUE(
    node->set_parameters_atomically({rclcpp::Parameter("frame_id", "still_live")}).successful);
}

TEST_P(SeyondRosWrapperTest, MeasurementAndDecoderSettingsAreRuntimeWritable)
{
  auto node = std::make_shared<nebula::ros::SeyondRosWrapper>(options());
  const std::vector<rclcpp::Parameter> settings{
    rclcpp::Parameter("return_mode", supported_return_mode()),
    rclcpp::Parameter("reflectance_mode", "Intensity"),
    rclcpp::Parameter("time_sync", "PTP"),
    rclcpp::Parameter("frame_rate", supported_rate()),
    rclcpp::Parameter("horizontal_roi", 1.5),
    rclcpp::Parameter("vertical_roi", -2.5),
    rclcpp::Parameter("frame_id", "updated"),
    rclcpp::Parameter("use_sensor_time", true)};
  const auto result = node->set_parameters_atomically(settings);
  ASSERT_TRUE(result.successful) << result.reason;
  for (const auto & parameter : settings) {
    EXPECT_FALSE(node->describe_parameter(parameter.get_name()).read_only);
    EXPECT_EQ(node->get_parameter(parameter.get_name()), parameter);
  }
  EXPECT_TRUE(node->set_parameters_atomically(settings).successful);
}

TEST_P(SeyondRosWrapperTest, InvalidRuntimeBatchesLeaveAllParametersUnchanged)
{
  auto node = std::make_shared<nebula::ros::SeyondRosWrapper>(options());
  for (const auto & invalid :
       {rclcpp::Parameter("return_mode", ""), rclcpp::Parameter("reflectance_mode", "bad"),
        rclcpp::Parameter("time_sync", "bad"), rclcpp::Parameter("frame_rate", rate_below()),
        rclcpp::Parameter("horizontal_roi", std::numeric_limits<double>::infinity())}) {
    const auto original = node->get_parameter(invalid.get_name());
    const auto result =
      node->set_parameters_atomically({rclcpp::Parameter("frame_id", "not_committed"), invalid});
    EXPECT_FALSE(result.successful);
    EXPECT_FALSE(result.reason.empty());
    EXPECT_EQ(node->get_parameter("frame_id").as_string(), "seyond");
    EXPECT_EQ(node->get_parameter(invalid.get_name()), original);
  }
  EXPECT_FALSE(node->set_parameters_atomically({rclcpp::Parameter("frame_id", "")}).successful);
  EXPECT_FALSE(
    node
      ->set_parameters_atomically(
        {rclcpp::Parameter("frame_id", "first"), rclcpp::Parameter("frame_id", "second")})
      .successful);
}

TEST_P(SeyondRosWrapperTest, FrameSyncIsRefusedOutsideItsWindowAndOffUnsupportedModels)
{
  const bool supported = GetParam() != "FalconK";

  // Nothing is asked for by default, which is what leaves a configured sensor
  // as it is, so every model accepts the default.
  EXPECT_NO_THROW(std::make_shared<nebula::ros::SeyondRosWrapper>(options()));

  // One 100 ms window, and nothing outside it. -1 means "leave it alone" and is
  // accepted everywhere; anything else needs a model the vendor describes.
  for (auto [target_time, in_window] :
       {std::pair{-1, true}, std::pair{0, true}, std::pair{50, true}, std::pair{99, true},
        std::pair{100, false}, std::pair{-2, false}}) {
    auto settings = options();
    settings.append_parameter_override("frame_sync_target_time", target_time);
    const bool accepted = in_window && (supported || target_time == -1);
    if (accepted) {
      EXPECT_NO_THROW(std::make_shared<nebula::ros::SeyondRosWrapper>(settings)) << target_time;
    } else {
      EXPECT_THROW(std::make_shared<nebula::ros::SeyondRosWrapper>(settings), std::invalid_argument)
        << target_time;
    }
  }

  if (!supported) return;

  // Seyond gives 3 ms as the maximum tolerance and recommends 0.5.
  for (auto [precision, accepted] :
       {std::pair{0.5, true}, std::pair{3.0, true}, std::pair{3.5, false}, std::pair{0.0, false}}) {
    auto settings = options();
    settings.append_parameter_override("frame_sync_target_time", 0);
    settings.append_parameter_override("frame_sync_precision", precision);
    if (accepted) {
      EXPECT_NO_THROW(std::make_shared<nebula::ros::SeyondRosWrapper>(settings)) << precision;
    } else {
      EXPECT_THROW(std::make_shared<nebula::ros::SeyondRosWrapper>(settings), std::invalid_argument)
        << precision;
    }
  }

  // The lock angles have no published travel, so a real angle is accepted and
  // only a value that names no direction is refused.
  for (auto [angle, accepted] :
       {std::pair{-90.0, true}, std::pair{-60.0, true}, std::pair{181.0, false}}) {
    auto settings = options();
    settings.append_parameter_override("frame_sync_target_time", 0);
    settings.append_parameter_override("frame_sync_h_angle", angle);
    if (accepted) {
      EXPECT_NO_THROW(std::make_shared<nebula::ros::SeyondRosWrapper>(settings)) << angle;
    } else {
      EXPECT_THROW(std::make_shared<nebula::ros::SeyondRosWrapper>(settings), std::invalid_argument)
        << angle;
    }
  }
}

TEST_P(SeyondRosWrapperTest, ControlSettingsFollowThisModelsPublishedLimits)
{
  // A rate this model publishes is accepted; one just outside it is not, even
  // where another Seyond model would accept the same number.
  auto accepted = options();
  accepted.append_parameter_override("frame_rate", supported_rate());
  EXPECT_NO_THROW(std::make_shared<nebula::ros::SeyondRosWrapper>(accepted));

  for (double rate : {-1.0, rate_below(), rate_above()}) {
    auto settings = options();
    settings.append_parameter_override("frame_rate", rate);
    EXPECT_THROW(std::make_shared<nebula::ros::SeyondRosWrapper>(settings), std::invalid_argument)
      << rate;
  }

  // Only FalconK documents NTP, and no model documents GPS or a time file.
  for (const char * sync : {"NTP", "GPS", "File"}) {
    auto settings = options();
    settings.append_parameter_override("time_sync", sync);
    const bool supported = GetParam() == "FalconK" && std::string(sync) == "NTP";
    if (supported) {
      EXPECT_NO_THROW(std::make_shared<nebula::ros::SeyondRosWrapper>(settings)) << sync;
    } else {
      EXPECT_THROW(std::make_shared<nebula::ros::SeyondRosWrapper>(settings), std::invalid_argument)
        << sync;
    }
  }

  // HummingbirdD1's manual gives it a single echo; asking it for a dual fails.
  for (const char * mode : {"Dual", "StrongestFurthest"}) {
    auto settings = options();
    settings.append_parameter_override("return_mode", mode);
    if (GetParam() == "HummingbirdD1") {
      EXPECT_THROW(std::make_shared<nebula::ros::SeyondRosWrapper>(settings), std::invalid_argument)
        << mode;
    } else {
      EXPECT_NO_THROW(std::make_shared<nebula::ros::SeyondRosWrapper>(settings)) << mode;
    }
  }
}

INSTANTIATE_TEST_SUITE_P(
  AllModels, SeyondRosWrapperTest,
  ::testing::Values("FalconK", "RobinW", "RobinE1X", "HummingbirdD1"));
}  // namespace
