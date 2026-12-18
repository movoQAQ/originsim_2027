#include "backend/localization_node.hpp"
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <chrono>
#include <QSharedMemory>
#include <QString>
#include <tf2/time.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <cstring>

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

bool LocalizationNode::initializeTfModifier()
{
  std::lock_guard<std::mutex> lock(modify_mutex_);
  last_modify_values_ = params_.initial_tf_modify;
  modify_shared_memory_ = std::make_unique<QSharedMemory>();
  modify_shared_memory_->setKey(QString::fromStdString(params_.modify_shared_memory_key));

  if (!modify_shared_memory_->attach() &&
    !modify_shared_memory_->create(
      static_cast<int>(sizeof(double) * last_modify_values_.size())))
  {
    // Another process can create the segment between attach() and create().
    if (modify_shared_memory_->error() != QSharedMemory::AlreadyExists ||
      !modify_shared_memory_->attach())
    {
      RCLCPP_ERROR(
        get_logger(), "Failed to open TF modify shared memory '%s': %s",
        params_.modify_shared_memory_key.c_str(),
        modify_shared_memory_->errorString().toStdString().c_str());
      return false;
    }
  }

  if (modify_shared_memory_->size() <
    static_cast<int>(sizeof(double) * last_modify_values_.size()))
  {
    RCLCPP_ERROR(
      get_logger(), "TF modify shared memory '%s' is too small (%d bytes)",
      params_.modify_shared_memory_key.c_str(), modify_shared_memory_->size());
    modify_shared_memory_->detach();
    return false;
  }
  if (!modify_shared_memory_->lock()) {
    RCLCPP_ERROR(
      get_logger(), "Failed to lock TF modify shared memory: %s",
      modify_shared_memory_->errorString().toStdString().c_str());
    return false;
  }
  std::memcpy(
    modify_shared_memory_->data(), last_modify_values_.data(),
    sizeof(double) * last_modify_values_.size());
  modify_shared_memory_->unlock();
  RCLCPP_INFO(
    get_logger(),
    "Integrated TF modify enabled: key='%s', initial=(%.3f, %.3f, %.3f rad). "
    "Do not run modify_map_to_odom at the same time",
    params_.modify_shared_memory_key.c_str(), last_modify_values_[0],
    last_modify_values_[1], last_modify_values_[2]);
  return true;
}

std::array<double, 3> LocalizationNode::readTfModifyValues()
{
  std::lock_guard<std::mutex> lock(modify_mutex_);
  if (!params_.enable_tf_modify || !modify_shared_memory_ ||
    !modify_shared_memory_->isAttached())
  {
    return last_modify_values_;
  }
  if (!modify_shared_memory_->lock()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "Unable to lock TF modify shared memory: %s",
      modify_shared_memory_->errorString().toStdString().c_str());
    return last_modify_values_;
  }
  std::array<double, 3> values{};
  std::memcpy(
    values.data(), modify_shared_memory_->constData(), sizeof(double) * values.size());
  modify_shared_memory_->unlock();
  if (!std::all_of(
      values.begin(), values.end(), [](const double value) {
        return std::isfinite(value);
      }))
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "Ignoring non-finite TF modify values");
    return last_modify_values_;
  }
  last_modify_values_ = values;
  return values;
}

bool LocalizationNode::writeTfModifyValues(const std::array<double, 3> & values)
{
  std::lock_guard<std::mutex> lock(modify_mutex_);
  return writeTfModifyValuesLocked(values);
}

bool LocalizationNode::writeTfModifyValuesLocked(const std::array<double, 3> & values)
{
  if (!params_.enable_tf_modify || !modify_shared_memory_ ||
    !modify_shared_memory_->isAttached())
  {
    last_modify_values_ = values;
    return true;
  }
  if (!modify_shared_memory_->lock()) {
    RCLCPP_WARN(
      get_logger(), "Unable to reset TF modify shared memory: %s",
      modify_shared_memory_->errorString().toStdString().c_str());
    return false;
  }
  std::memcpy(
    modify_shared_memory_->data(), values.data(), sizeof(double) * values.size());
  modify_shared_memory_->unlock();
  last_modify_values_ = values;
  return true;
}

Eigen::Isometry3d LocalizationNode::transformFromModifyValues(
  const std::array<double, 3> & values) const
{
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.translation() = Eigen::Vector3d(values[0], values[1], 0.0);
  transform.linear() = Eigen::AngleAxisd(values[2], Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return transform;
}

Eigen::Isometry3d LocalizationNode::applyTfModify(
  const Eigen::Isometry3d & base, const std::array<double, 3> & values,
  const std::array<double, 3> & reference) const
{
  Eigen::Isometry3d corrected = base;
  corrected.translation().x() += values[0] - reference[0];
  corrected.translation().y() += values[1] - reference[1];
  corrected.linear() = Eigen::AngleAxisd(
    values[2] - reference[2], Eigen::Vector3d::UnitZ()).toRotationMatrix() * base.linear();
  return corrected;
}

bool LocalizationNode::lookupTransform(
  const std::string & target_frame, const std::string & source_frame,
  const rclcpp::Time & stamp, Eigen::Isometry3d & transform) const
{
  if (target_frame == source_frame) {
    transform.setIdentity();
    return true;
  }
  try {
    const auto tf = tf_buffer_->lookupTransform(
      target_frame, source_frame, stamp, tf2::durationFromSec(params_.tf_timeout));
    transform = tf2::transformToEigen(tf);
    return true;
  } catch (const tf2::TransformException & exception) {
    RCLCPP_WARN(
      get_logger(), "TF unavailable %s <- %s at %.6f: %s", target_frame.c_str(),
      source_frame.c_str(), stamp.seconds(), exception.what());
    return false;
  }
}

void LocalizationNode::publishTransform()
{
  const auto modify_values = readTfModifyValues();
  Eigen::Isometry3d map_T_odom = Eigen::Isometry3d::Identity();
  bool available = false;
  bool modify_reference_valid = false;
  std::array<double, 3> modify_reference{};
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    available = transform_available_;
    map_T_odom = map_T_odom_;
    modify_reference_valid = modify_reference_valid_;
    modify_reference = modify_reference_;
  }
  if (!available) {
    return;
  }
  if (params_.enable_tf_modify) {
    map_T_odom = modify_reference_valid ?
      applyTfModify(map_T_odom, modify_values, modify_reference) :
      transformFromModifyValues(modify_values);
  }
  auto transform = tf2::eigenToTransform(map_T_odom);
  transform.header.stamp = now();
  transform.header.frame_id = params_.map_frame;
  transform.child_frame_id = params_.odom_frame;
  tf_broadcaster_->sendTransform(transform);
}

void LocalizationNode::publishPose(
  const Eigen::Isometry3d & map_T_base, const rclcpp::Time & stamp,
  const MatchQuality & quality)
{
  geometry_msgs::msg::PoseWithCovarianceStamped message;
  message.header.stamp = stamp;
  message.header.frame_id = params_.map_frame;
  message.pose.pose.position.x = map_T_base.translation().x();
  message.pose.pose.position.y = map_T_base.translation().y();
  message.pose.pose.position.z = map_T_base.translation().z();
  const Eigen::Quaterniond quaternion(map_T_base.linear());
  message.pose.pose.orientation.x = quaternion.x();
  message.pose.pose.orientation.y = quaternion.y();
  message.pose.pose.orientation.z = quaternion.z();
  message.pose.pose.orientation.w = quaternion.w();

  std::fill(message.pose.covariance.begin(), message.pose.covariance.end(), 0.0);
  const double position_variance = std::max(1e-4, quality.rmse * quality.rmse);
  const double angle_variance = std::max(1e-4, position_variance * 0.25);
  message.pose.covariance[0] = position_variance;
  message.pose.covariance[7] = position_variance;
  message.pose.covariance[14] = position_variance;
  message.pose.covariance[21] = angle_variance;
  message.pose.covariance[28] = angle_variance;
  message.pose.covariance[35] = angle_variance;
  pose_pub_->publish(message);
}

}  // namespace backend
