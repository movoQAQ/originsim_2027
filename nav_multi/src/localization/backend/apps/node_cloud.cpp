#include "backend/localization_node.hpp"
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <chrono>
#include <pcl_conversions/pcl_conversions.h>
#include <small_gicp/pcl/pcl_point_traits.hpp>

namespace backend {
namespace
{

constexpr double kPi = 3.14159265358979323846;

[[maybe_unused]] double deg2rad(const double degrees) {return degrees * kPi / 180.0;}
[[maybe_unused]] double rad2deg(const double radians) {return radians * 180.0 / kPi;}

[[maybe_unused]] bool finiteTransform(const Eigen::Isometry3d & transform)
{
  return transform.matrix().allFinite() &&
         transform.matrix().row(3).isApprox(Eigen::RowVector4d(0.0, 0.0, 0.0, 1.0), 1e-9);
}

}  // namespace

void LocalizationNode::cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg)
{
  if ((!tracking_valid_ && !manual_seed_pending_) || odom_fault_ || !map_ready_.load()) {
    return;
  }
  const rclcpp::Time stamp(msg->header.stamp);
  if (stamp.nanoseconds() <= last_scan_ns_) {return;}
  const std::string cloud_frame = msg->header.frame_id;
  if (cloud_frame.empty()) {
    RCLCPP_WARN(get_logger(), "Dropping point cloud with empty frame_id");
    return;
  }
  Eigen::Isometry3d odom_T_cloud = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d odom_T_base = Eigen::Isometry3d::Identity();
  if (!lookupTransform(params_.odom_frame, cloud_frame, stamp, odom_T_cloud) ||
    !lookupTransform(params_.odom_frame, params_.base_link_frame, stamp, odom_T_base))
  {
    return;
  }

  InputCloud input;
  pcl::fromROSMsg(*msg, input);
  auto cloud_odom = std::make_shared<InputCloud>();
  cloud_odom->reserve(input.size());
  for (const auto & point : input) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    const Eigen::Vector4d q = odom_T_cloud * Eigen::Vector4d(point.x, point.y, point.z, 1.0);
    pcl::PointXYZI output;
    output.x = static_cast<float>(q.x());
    output.y = static_cast<float>(q.y());
    output.z = static_cast<float>(q.z());
    output.intensity = point.intensity;
    cloud_odom->push_back(output);
  }
  if (cloud_odom->empty()) {
    RCLCPP_WARN(get_logger(), "Dropping point cloud with no finite points");
    return;
  }

  ScanFrame frame;
  frame.cloud_odom = std::move(cloud_odom);
  frame.odom_T_base = odom_T_base;
  frame.stamp = stamp;
  {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    last_scan_ns_ = stamp.nanoseconds();
    scan_buffer_.push_back(std::move(frame));
    while (scan_buffer_.size() > static_cast<std::size_t>(params_.accumulation_frames)) {
      scan_buffer_.pop_front();
    }
    new_scan_available_ = true;
  }
}

void LocalizationNode::initialPoseCallback(
  const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr & msg)
{
  Eigen::Quaterniond quaternion(
    msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
    msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
  if (!quaternion.coeffs().allFinite() || quaternion.norm() < 1e-6) {
    RCLCPP_ERROR(get_logger(), "Rejected /initialpose with invalid quaternion");
    return;
  }
  quaternion.normalize();
  Eigen::Isometry3d frame_T_base = Eigen::Isometry3d::Identity();
  frame_T_base.translation() = Eigen::Vector3d(
    msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
  if (!frame_T_base.translation().allFinite()) {return;}
  frame_T_base.linear() = quaternion.toRotationMatrix();

  const std::string pose_frame =
    msg->header.frame_id.empty() ? params_.map_frame : msg->header.frame_id;
  const bool zero_stamp = msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0;
  const rclcpp::Time stamp = zero_stamp ?
    rclcpp::Time(0, 0, get_clock()->get_clock_type()) : rclcpp::Time(msg->header.stamp);
  Eigen::Isometry3d map_T_frame = Eigen::Isometry3d::Identity();
  if (!lookupTransform(params_.map_frame, pose_frame, stamp, map_T_frame)) {
    return;
  }
  const Eigen::Isometry3d map_T_base = projectTo4DoF(map_T_frame * frame_T_base);
  Eigen::Isometry3d odom_T_base = Eigen::Isometry3d::Identity();
  const bool have_odom = lookupTransform(
    params_.odom_frame, params_.base_link_frame, stamp,
    odom_T_base);
  {
    std::scoped_lock lock(scan_mutex_, state_mutex_);
    scan_buffer_.clear();
    last_scan_ns_ = last_uwb_ns_ = anchor_ns_ = 0;
    new_scan_available_ = false;
    if (graph_) {graph_->clear();}
    pairs_.clear();
    uwb_seed_ = false;
    manual_map_T_base_ = map_T_base;
    seed_has_odom_ = have_odom;
    if (have_odom) {map_T_odom_ = map_T_base * odom_T_base.inverse();}
    manual_seed_pending_ = true;
    tracking_valid_ = transform_available_ = false;
    candidate_valid_ = needs_confirmation_ = false;
    consecutive_failures_ = registration_cycle_ = 0;
    modify_reference_valid_ = false;
    ++registration_request_generation_;
  }
  setPhase("INITIALIZING");
  RCLCPP_INFO(
    get_logger(), "Initial pose: xyz=(%.3f, %.3f, %.3f), yaw=%.2f deg",
    map_T_base.translation().x(), map_T_base.translation().y(), map_T_base.translation().z(),
    rad2deg(std::atan2(map_T_base.linear()(1, 0), map_T_base.linear()(0, 0))));
}

LocalizationNode::InputCloud::Ptr LocalizationNode::assembleSourceCloud(
  const std::vector<ScanFrame> & frames) const
{
  if (frames.empty()) {
    return std::make_shared<InputCloud>();
  }
  std::size_t total_points = 0;
  for (const auto & frame : frames) {
    total_points += frame.cloud_odom ? frame.cloud_odom->size() : 0;
  }
  std::size_t stride = 1;
  if (params_.max_raw_source_points > 0 &&
    total_points > static_cast<std::size_t>(params_.max_raw_source_points))
  {
    stride = static_cast<std::size_t>(std::ceil(
        static_cast<double>(total_points) / params_.max_raw_source_points));
  }
  const Eigen::Isometry3d base_T_odom = frames.back().odom_T_base.inverse();
  const double min_range_sq = params_.min_scan_range * params_.min_scan_range;
  const double max_range_sq = params_.max_scan_range * params_.max_scan_range;
  auto output = std::make_shared<InputCloud>();
  output->reserve(std::min<std::size_t>(total_points, 250000));
  std::size_t raw_index = 0;
  for (const auto & frame : frames) {
    if (!frame.cloud_odom) {
      continue;
    }
    for (const auto & point : *frame.cloud_odom) {
      if ((raw_index++ % stride) != 0) {
        continue;
      }
      const Eigen::Vector4d q = base_T_odom * Eigen::Vector4d(point.x, point.y, point.z, 1.0);
      const double range_sq = q.head<3>().squaredNorm();
      if (range_sq < min_range_sq || range_sq > max_range_sq ||
        q.z() < params_.scan_min_z || q.z() > params_.scan_max_z)
      {
        continue;
      }
      pcl::PointXYZI transformed;
      transformed.x = static_cast<float>(q.x());
      transformed.y = static_cast<float>(q.y());
      transformed.z = static_cast<float>(q.z());
      transformed.intensity = point.intensity;
      output->push_back(transformed);
    }
  }
  return output;
}

void LocalizationNode::publishAlignedCloud(
  const CovCloud::Ptr & source, const Eigen::Isometry3d & map_T_base,
  const rclcpp::Time & stamp)
{
  if (!aligned_cloud_pub_ || !source) {
    return;
  }
  pcl::PointCloud<pcl::PointXYZ> aligned;
  aligned.reserve(source->size());
  for (std::size_t i = 0; i < source->size(); ++i) {
    const Eigen::Vector4d point = map_T_base * small_gicp::traits::point(*source, i);
    pcl::PointXYZ output;
    output.x = static_cast<float>(point.x());
    output.y = static_cast<float>(point.y());
    output.z = static_cast<float>(point.z());
    aligned.push_back(output);
  }
  sensor_msgs::msg::PointCloud2 message;
  pcl::toROSMsg(aligned, message);
  message.header.stamp = stamp;
  message.header.frame_id = params_.map_frame;
  aligned_cloud_pub_->publish(message);
}

}  // namespace backend
