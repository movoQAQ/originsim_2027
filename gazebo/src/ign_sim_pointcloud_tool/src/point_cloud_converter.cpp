// Copyright 2025 Lihan Chen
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

#include "ign_sim_pointcloud_tool/point_cloud_converter.hpp"

#include <cmath>
#include <vector>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

namespace ign_sim_pointcloud_tool
{
PointCloudConverter::PointCloudConverter(const rclcpp::NodeOptions & options)
: rclcpp::Node("point_cloud_converter", options)
{
  this->declare_parameter<std::string>("pcd_topic", "livox/lidar");
  this->declare_parameter<std::string>("out_topic", "velodyne_points");
  this->declare_parameter<std::string>("output_frame_id", "");
  this->declare_parameter<int>("n_scan", 32);
  this->declare_parameter<int>("horizon_scan", 1875);
  this->declare_parameter<float>("ang_bottom", 7.0);
  this->declare_parameter<float>("ang_res_y", 1.0);
  this->declare_parameter<double>("scan_duration", 0.0005);
  this->declare_parameter<std::vector<double>>("extrinsic_xyz", {0.0, 0.0, 0.0});
  this->declare_parameter<std::vector<double>>("extrinsic_rpy_deg", {0.0, 0.0, 0.0});

  pcd_topic_ = this->get_parameter("pcd_topic").as_string();
  out_topic_ = this->get_parameter("out_topic").as_string();
  output_frame_id_ = this->get_parameter("output_frame_id").as_string();
  n_scan_ = this->get_parameter("n_scan").as_int();
  horizon_scan_ = this->get_parameter("horizon_scan").as_int();
  ang_bottom_ = this->get_parameter("ang_bottom").as_double();
  ang_res_y_ = this->get_parameter("ang_res_y").as_double();
  scan_duration_ = static_cast<float>(this->get_parameter("scan_duration").as_double());
  if (!(scan_duration_ > 0.0f) || scan_duration_ >= 0.1f) {
    scan_duration_ = 0.0005f;
  }

  const auto ext_xyz = this->get_parameter("extrinsic_xyz").as_double_array();
  const auto ext_rpy_deg = this->get_parameter("extrinsic_rpy_deg").as_double_array();
  if (ext_xyz.size() == 3) {
    ext_t_[0] = ext_xyz[0];
    ext_t_[1] = ext_xyz[1];
    ext_t_[2] = ext_xyz[2];
  }
  double roll = 0.0, pitch = 0.0, yaw = 0.0;
  if (ext_rpy_deg.size() == 3) {
    roll = ext_rpy_deg[0] * M_PI / 180.0;
    pitch = ext_rpy_deg[1] * M_PI / 180.0;
    yaw = ext_rpy_deg[2] * M_PI / 180.0;
  }
  const double cr = std::cos(roll), sr = std::sin(roll);
  const double cp = std::cos(pitch), sp = std::sin(pitch);
  const double cy = std::cos(yaw), sy = std::sin(yaw);
  ext_r_[0][0] = cp * cy;
  ext_r_[0][1] = sr * sp * cy - cr * sy;
  ext_r_[0][2] = cr * sp * cy + sr * sy;
  ext_r_[1][0] = cp * sy;
  ext_r_[1][1] = sr * sp * sy + cr * cy;
  ext_r_[1][2] = cr * sp * sy - sr * cy;
  ext_r_[2][0] = -sp;
  ext_r_[2][1] = sr * cp;
  ext_r_[2][2] = cr * cp;
  apply_extrinsic_ =
    (ext_t_[0] != 0.0 || ext_t_[1] != 0.0 || ext_t_[2] != 0.0 ||
     roll != 0.0 || pitch != 0.0 || yaw != 0.0);

  pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    pcd_topic_, rclcpp::SensorDataQoS(),
    std::bind(&PointCloudConverter::lidarHandle, this, std::placeholders::_1));

  // Publish RELIABLE so both RELIABLE subscribers (Adaptive-LIO) and BEST_EFFORT
  // subscribers (Point-LIO, RViz) receive the converted cloud.
  pcd_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
    out_topic_, rclcpp::QoS(rclcpp::KeepLast(10)).reliable());

  RCLCPP_INFO(
    this->get_logger(), "Converting %s -> %s (extrinsic=%s, frame='%s', scan_duration=%.6fs)",
    pcd_topic_.c_str(), out_topic_.c_str(), apply_extrinsic_ ? "on" : "off",
    output_frame_id_.c_str(), scan_duration_);
}

void PointCloudConverter::lidarHandle(const sensor_msgs::msg::PointCloud2::SharedPtr pc_msg)
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr original_pc(new pcl::PointCloud<pcl::PointXYZ>());
  pcl::PointCloud<PointXYZIRT>::Ptr converted_pc(new pcl::PointCloud<PointXYZIRT>());

  pcl::fromROSMsg(*pc_msg, *original_pc);
  converted_pc->points.reserve(original_pc->points.size());

  for (size_t point_id = 0; point_id < original_pc->points.size(); ++point_id) {
    const auto & old_point = original_pc->points[point_id];
    if (!std::isfinite(old_point.x) || !std::isfinite(old_point.y) || !std::isfinite(old_point.z)) {
      continue;
    }

    float vertical_angle =
      std::atan2(old_point.z, std::sqrt(old_point.x * old_point.x + old_point.y * old_point.y)) *
      180.0f / static_cast<float>(M_PI);
    int row_id = static_cast<int>((vertical_angle + ang_bottom_) / ang_res_y_);

    if (row_id < 0 || row_id >= n_scan_) {
      continue;
    }

    PointXYZIRT new_point;
    if (apply_extrinsic_) {
      new_point.x = static_cast<float>(
        ext_r_[0][0] * old_point.x + ext_r_[0][1] * old_point.y + ext_r_[0][2] * old_point.z + ext_t_[0]);
      new_point.y = static_cast<float>(
        ext_r_[1][0] * old_point.x + ext_r_[1][1] * old_point.y + ext_r_[1][2] * old_point.z + ext_t_[1]);
      new_point.z = static_cast<float>(
        ext_r_[2][0] * old_point.x + ext_r_[2][1] * old_point.y + ext_r_[2][2] * old_point.z + ext_t_[2]);
    } else {
      new_point.x = old_point.x;
      new_point.y = old_point.y;
      new_point.z = old_point.z;
    }
    new_point.intensity = 0;
    new_point.ring = static_cast<uint16_t>(row_id);
    new_point.time = 0.0f;

    converted_pc->points.push_back(new_point);
  }

  // Gazebo gpu_lidar renders an instantaneous snapshot at pc_msg->header.stamp.
  // Assign a tiny monotonic span [0, scan_duration_] instead of a fake 0.1s sweep
  // so LIO does not apply reverse deskew shear during fast yaw rotation while
  // still satisfying timespan > 0 and main/aux window cropping invariants.
  const size_t n_pts = converted_pc->points.size();
  if (n_pts >= 2) {
    const float denom = static_cast<float>(n_pts - 1);
    for (size_t i = 0; i < n_pts; ++i) {
      converted_pc->points[i].time = scan_duration_ * (static_cast<float>(i) / denom);
    }
  } else if (n_pts == 1) {
    converted_pc->points[0].time = scan_duration_;
  }

  publishPoints<PointXYZIRT>(converted_pc, *pc_msg);
}

template <typename T>
void PointCloudConverter::publishPoints(
  const typename pcl::PointCloud<T>::Ptr & new_pc, const sensor_msgs::msg::PointCloud2 & old_msg)
{
  new_pc->is_dense = false;

  sensor_msgs::msg::PointCloud2 pc_new_msg;
  pcl::toROSMsg(*new_pc, pc_new_msg);
  pc_new_msg.header = old_msg.header;
  if (!output_frame_id_.empty()) {
    pc_new_msg.header.frame_id = output_frame_id_;
  }

  pcd_pub_->publish(pc_new_msg);
}

}  // namespace ign_sim_pointcloud_tool

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(ign_sim_pointcloud_tool::PointCloudConverter)
