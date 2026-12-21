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

#ifndef NEBULA_SEYOND__SEYOND_ROS_WRAPPER_HPP_
#define NEBULA_SEYOND__SEYOND_ROS_WRAPPER_HPP_

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <nebula_core_common/nebula_common.hpp>
#include <nebula_core_common/nebula_status.hpp>
#include <nebula_core_ros/agnocast_wrapper/diagnostic_updater.hpp>
#include <nebula_core_ros/agnocast_wrapper/nebula_agnocast_wrapper.hpp>
#include <nebula_seyond/hw_interface_wrapper.hpp>
#include <nebula_seyond/hw_monitor_wrapper.hpp>
#include <nebula_seyond_common/seyond_configuration.hpp>
#include <nebula_seyond_decoders/seyond_decoder.hpp>
#include <nebula_seyond_hw_interfaces/seyond_hw_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <nebula_msgs/msg/nebula_packets.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace nebula::ros
{

class SeyondRosWrapper : public nebula::agnocast_wrapper::Node
{
public:
  explicit SeyondRosWrapper(const rclcpp::NodeOptions & options);
  ~SeyondRosWrapper() override;

private:
  void receive_packet_callback(
    std::vector<uint8_t> & packet,
    const nebula::drivers::connections::UdpSocket::RxMetadata & metadata);
  void receive_packets_ros_callback(NEBULA_MESSAGE_CONST_SHARED_PTR(nebula_msgs::msg::NebulaPackets)
                                      packets_msg);
  void publish_cloud(nebula::drivers::NebulaPointCloudPtr cloud, uint64_t base_timestamp_ns);

  void declare_parameters();
  void get_parameters();
  rcl_interfaces::msg::SetParametersResult on_parameter_change(
    const std::vector<rclcpp::Parameter> & parameters);
  void diagnose_packets(diagnostic_updater::DiagnosticStatusWrapper & diagnostics);
  void recover(std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  std::shared_ptr<nebula::drivers::SeyondHwInterface> hw_interface_;
  std::unique_ptr<SeyondHwInterfaceWrapper> hw_interface_wrapper_;
  std::unique_ptr<SeyondHwMonitorWrapper> hw_monitor_wrapper_;
  std::unique_ptr<nebula::drivers::SeyondDecoder> decoder_;
  nebula::agnocast_wrapper::diagnostic_updater::Updater diagnostic_updater_;
  nebula::drivers::SeyondSensorConfiguration config_;
  nebula::drivers::SeyondCalibrationData calibration_;
  std::mutex config_mutex_;
  std::mutex processing_mutex_;
  bool reconfiguring_{false};
  bool configuration_failed_{false};
  bool recovering_{false};
  bool recovery_ready_{false};
  std::condition_variable recovery_condition_;
  NEBULA_SERVICE_PTR(std_srvs::srv::Trigger) recovery_service_;
  uint64_t reconfiguration_dropped_packets_{0};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_event_cb_;
  bool launch_hw_{true};
  std::string calibration_file_;
  double recovery_timeout_{10.0};

  NEBULA_PUBLISHER_PTR(sensor_msgs::msg::PointCloud2) cloud_pub_;
  NEBULA_PUBLISHER_PTR(sensor_msgs::msg::PointCloud2) aw_points_pub_;
  NEBULA_PUBLISHER_PTR(sensor_msgs::msg::PointCloud2) aw_points_ex_pub_;
  NEBULA_PUBLISHER_PTR(nebula_msgs::msg::NebulaPackets) packets_pub_;
  NEBULA_SUBSCRIPTION_PTR(nebula_msgs::msg::NebulaPackets) packets_sub_;
  std::unique_ptr<nebula_msgs::msg::NebulaPackets> current_packets_msg_;
  uint64_t previous_packet_count_{0};
  uint64_t previous_rejected_packet_count_{0};
  std::chrono::steady_clock::time_point previous_diagnostic_time_{std::chrono::steady_clock::now()};
};

}  // namespace nebula::ros

#endif  // NEBULA_SEYOND__SEYOND_ROS_WRAPPER_HPP_
