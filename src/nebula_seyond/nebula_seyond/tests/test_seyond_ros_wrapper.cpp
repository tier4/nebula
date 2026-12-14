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

#include <nebula_seyond/seyond_ros_wrapper.hpp>
#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>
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
