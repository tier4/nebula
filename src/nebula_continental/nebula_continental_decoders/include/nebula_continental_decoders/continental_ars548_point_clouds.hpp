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

#pragma once

#include <nebula_continental_common/continental_ars548.hpp>
#include <nebula_core_common/point_cloud.hpp>

#include <continental_msgs/msg/continental_ars548_detection_list.hpp>
#include <continental_msgs/msg/continental_ars548_object_list.hpp>

#include <cmath>

namespace nebula::drivers::continental_ars548
{

/// @brief Convert ARS548 detections to a point cloud, one point per detection
/// @param msg The ARS548 detection list msg
/// @return Resulting detection point cloud
inline PointCloud<PointARS548Detection> to_point_cloud(
  const continental_msgs::msg::ContinentalArs548DetectionList & msg)
{
  PointCloud<PointARS548Detection> output_pointcloud;
  output_pointcloud.reserve(msg.detections.size());

  PointARS548Detection point{};
  for (const auto & detection : msg.detections) {
    point.x =
      std::cos(detection.elevation_angle) * std::cos(detection.azimuth_angle) * detection.range;
    point.y =
      std::cos(detection.elevation_angle) * std::sin(detection.azimuth_angle) * detection.range;
    point.z = std::sin(detection.elevation_angle) * detection.range;

    point.azimuth = detection.azimuth_angle;
    point.azimuth_std = detection.azimuth_angle_std;
    point.elevation = detection.elevation_angle;
    point.elevation_std = detection.elevation_angle_std;
    point.range = detection.range;
    point.range_std = detection.range_std;
    point.range_rate = detection.range_rate;
    point.range_rate_std = detection.range_rate_std;
    point.rcs = detection.rcs;
    point.measurement_id = detection.measurement_id;
    // The probability fields are uint8: they hold the sensor's raw 0 to 100 values
    point.positive_predictive_value = detection.raw_positive_predictive_value;
    point.classification = detection.classification;
    point.multi_target_probability = detection.raw_multi_target_probability;
    point.object_id = detection.object_id;
    point.ambiguity_flag = detection.raw_ambiguity_flag;

    output_pointcloud.emplace_back(point);
  }

  return output_pointcloud;
}

/// @brief Convert ARS548 objects to a point cloud, one point per object
/// @param msg The ARS548 object list msg
/// @return Resulting object point cloud
inline PointCloud<PointARS548Object> to_point_cloud(
  const continental_msgs::msg::ContinentalArs548ObjectList & msg)
{
  PointCloud<PointARS548Object> output_pointcloud;
  output_pointcloud.reserve(msg.objects.size());

  PointARS548Object point{};
  for (const auto & object : msg.objects) {
    point.x = static_cast<float>(object.position.x);
    point.y = static_cast<float>(object.position.y);
    point.z = static_cast<float>(object.position.z);

    point.id = object.object_id;
    point.age = object.age;
    point.status_measurement = object.status_measurement;
    point.status_movement = object.status_movement;
    point.position_reference = object.position_reference;
    // The classification fields are uint8: they hold the sensor's raw 0 to 100 values
    point.classification_car = object.raw_classification_car;
    point.classification_truck = object.raw_classification_truck;
    point.classification_motorcycle = object.raw_classification_motorcycle;
    point.classification_bicycle = object.raw_classification_bicycle;
    point.classification_pedestrian = object.raw_classification_pedestrian;
    point.dynamics_abs_vel_x = static_cast<float>(object.absolute_velocity.x);
    point.dynamics_abs_vel_y = static_cast<float>(object.absolute_velocity.y);
    point.dynamics_rel_vel_x = static_cast<float>(object.relative_velocity.x);
    point.dynamics_rel_vel_y = static_cast<float>(object.relative_velocity.y);
    point.shape_length_edge_mean = object.shape_length_edge_mean;
    point.shape_width_edge_mean = object.shape_width_edge_mean;
    point.dynamics_orientation_rate_mean = object.orientation_rate_mean;

    output_pointcloud.emplace_back(point);
  }

  return output_pointcloud;
}

}  // namespace nebula::drivers::continental_ars548
