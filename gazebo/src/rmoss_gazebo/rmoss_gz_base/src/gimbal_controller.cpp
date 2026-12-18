// Copyright 2021 RoboMaster-OSS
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

#include "rmoss_gz_base/gimbal_controller.hpp"

#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <algorithm>
#include <QString>

namespace rmoss_gz_base
{

GimbalController::GimbalController(
  rclcpp::Node::SharedPtr node,
  Actuator<rmoss_interfaces::msg::Gimbal>::SharedPtr gimbal_vel_actuator,
  Sensor<rmoss_interfaces::msg::Gimbal>::SharedPtr gimbal_pos_sensor,
  const std::string & controller_name)
: node_(node), gimbal_vel_actuator_(gimbal_vel_actuator), gimbal_pos_sensor_(gimbal_pos_sensor)
{
  // parameter
  declare_pid_parameter(node_, controller_name + ".pitch_pid");
  declare_pid_parameter(node_, controller_name + ".yaw_pid");
  get_pid_parameter(node_, controller_name + ".pitch_pid", picth_pid_param_);
  get_pid_parameter(node_, controller_name + ".yaw_pid", yaw_pid_param_);
  set_pitch_pid(picth_pid_param_);
  set_yaw_pid(yaw_pid_param_);

  double patrol_step_deg = 90.0;
  bool patrol_enabled = false;
  node_->declare_parameter(controller_name + ".patrol_enabled", false);
  node_->declare_parameter(controller_name + ".patrol_step_deg", patrol_step_deg);
  node_->declare_parameter(controller_name + ".patrol_period_sec", patrol_period_sec_);
  node_->declare_parameter(controller_name + ".patrol_shm_key", patrol_shm_key_);
  node_->declare_parameter(controller_name + ".yaw_max_accel", yaw_max_accel_);
  node_->get_parameter(controller_name + ".patrol_enabled", patrol_enabled);
  node_->get_parameter(controller_name + ".patrol_step_deg", patrol_step_deg);
  node_->get_parameter(controller_name + ".patrol_period_sec", patrol_period_sec_);
  node_->get_parameter(controller_name + ".patrol_shm_key", patrol_shm_key_);
  node_->get_parameter(controller_name + ".yaw_max_accel", yaw_max_accel_);
  patrol_step_rad_ = patrol_step_deg * M_PI / 180.0;
  patrol_mode_ = patrol_enabled ? 1 : 0;

  patrol_shm_.setKey(QString::fromStdString(patrol_shm_key_));
  last_shm_poll_time_ = std::chrono::steady_clock::now();

  ros_patrol_mode_sub_ = node_->create_subscription<std_msgs::msg::Int32>(
    "/big_yaw_patrol", 10,
    std::bind(&GimbalController::patrol_mode_cb, this, std::placeholders::_1));
  RCLCPP_INFO(
    node_->get_logger(),
    "Big-yaw control ready (default=%d: 0=follow/aligned, 1=spin + opposite patrol -%.1f deg / %.2f s; GUI shm='%s', topic='/big_yaw_patrol')",
    patrol_mode_, patrol_step_deg, patrol_period_sec_, patrol_shm_key_.c_str());
  // sensor callback
  gimbal_pos_sensor->add_callback(
    [this](const rmoss_interfaces::msg::Gimbal & data, const rclcpp::Time & /*stamp*/) {
      cur_yaw_ = data.yaw;
      cur_pitch_ = data.pitch;
    });
  // ros pub and sub
  using namespace std::placeholders;
  auto ros_gimbal_cmd_topic = "/gimbal_cmd";
  auto ros_gimbal_state_topic = "/gimbal_state";
  ros_gimbal_state_pub_ = node_->create_publisher<rmoss_interfaces::msg::Gimbal>(
    ros_gimbal_state_topic, 10);
  ros_gimbal_cmd_sub_ = node_->create_subscription<rmoss_interfaces::msg::GimbalCmd>(
    ros_gimbal_cmd_topic, 10, std::bind(&GimbalController::gimbal_cb, this, _1));
  // timer
  int pid_rate = 100;
  pid_period_ = std::chrono::milliseconds(1000 / pid_rate);
  controller_timer_ = node_->create_wall_timer(
    pid_period_,
    std::bind(&GimbalController::update, this));
  int publish_rate = 10;
  gimbal_state_timer_ = node_->create_wall_timer(
    std::chrono::milliseconds(1000 / publish_rate),
    std::bind(&GimbalController::gimbal_state_timer_cb, this));
}

double GimbalController::current_patrol_time() const
{
  if (has_odom_ && sim_time_ >= 0.0) {
    return sim_time_;
  }
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

void GimbalController::apply_patrol_mode(int mode)
{
  const int normalized = (mode != 0) ? 1 : 0;
  if (normalized == patrol_mode_) {
    return;
  }
  patrol_mode_ = normalized;
  manual_override_ = false;
  if (patrol_mode_cb_) {
    patrol_mode_cb_(patrol_mode_);
  }
  const bool nav = std::chrono::steady_clock::now() < nav_until_;
  if (nav && nav_follow_) {
    return;
  }
  const double current = cur_yaw_.load() - (has_odom_ ? chassis_yaw_ : 0.0);
  if (patrol_mode_ == 1) {
    patrol_started_ = true;
    last_patrol_step_sim_time_ = current_patrol_time();
    // Patrol direction is -Z (CW), opposite to chassis CCW (+Z) spin; current = -theta_head.
    target_yaw_ = std::remainder(current + patrol_step_rad_, 2.0 * M_PI);
    RCLCPP_INFO(node_->get_logger(), "big_yaw_patrol -> 1 (spin + opposite CW patrol enabled)");
  } else {
    patrol_started_ = false;
    target_yaw_ = current;
    yaw_pid_.Reset();
    RCLCPP_INFO(
      node_->get_logger(),
      "big_yaw_patrol -> 0 (follow mode enabled, holding heading %.1f deg)",
      -target_yaw_ * 180.0 / M_PI);
  }
}

void GimbalController::patrol_mode_cb(const std_msgs::msg::Int32::SharedPtr msg)
{
  const int normalized = (msg->data != 0) ? 1 : 0;
  if (patrol_shm_.isAttached() || patrol_shm_.attach()) {
    patrol_shm_.lock();
    std::memcpy(patrol_shm_.data(), &normalized, sizeof(int));
    patrol_shm_.unlock();
  }
  apply_patrol_mode(normalized);
}

void GimbalController::poll_patrol_shared_memory()
{
  const auto now = std::chrono::steady_clock::now();
  if (std::chrono::duration<double>(now - last_shm_poll_time_).count() < 0.1) {
    return;
  }
  last_shm_poll_time_ = now;
  if (!patrol_shm_.isAttached()) {
    if (!patrol_shm_.attach()) {
      return;
    }
  }
  int val = 0;
  patrol_shm_.lock();
  std::memcpy(&val, patrol_shm_.constData(), sizeof(int));
  patrol_shm_.unlock();
  apply_patrol_mode(val);
}

void GimbalController::set_nav_mode(bool follow, double angle_deg)
{
  const auto now = std::chrono::steady_clock::now();
  // Joint = chassis - head. Use negative world head yaw for the joint PID.
  const double current = cur_yaw_.load() - (has_odom_ ? chassis_yaw_ : 0.0);
  if (now >= nav_until_ || follow != nav_follow_) {
    target_yaw_ = current;
    last_yaw_cmd_ = 0;
    aligned_target_ = false;
    patrol_started_ = false;
    yaw_pid_.Reset();
  }
  nav_until_ = now + std::chrono::milliseconds(300);
  nav_follow_ = follow;
  // 500 is the serial stop-spin sentinel. Latch the first real correction only.
  if (follow && angle_deg == 500.0) {
    aligned_target_ = false;
  } else if (follow && !aligned_target_) {
    target_yaw_ = current - angle_deg * M_PI / 180.0;
    aligned_target_ = true;
  }
}

void GimbalController::update()
{
  const bool nav = std::chrono::steady_clock::now() < nav_until_;
  const double current = cur_yaw_.load() - (has_odom_ ? chassis_yaw_ : 0.0);
  if (!nav && nav_until_ != std::chrono::steady_clock::time_point{}) {
    nav_until_ = {};
    nav_follow_ = false;
    aligned_target_ = false;
    target_yaw_ = current;
    yaw_pid_.Reset();
  }
  poll_patrol_shared_memory();

  if ((!nav || !nav_follow_) && !manual_override_ && patrol_mode_ == 1) {
    const double now_sec = current_patrol_time();
    if (!patrol_started_ || now_sec < last_patrol_step_sim_time_) {
      patrol_started_ = true;
      last_patrol_step_sim_time_ = now_sec;
      target_yaw_ = std::remainder(current + patrol_step_rad_, 2.0 * M_PI);
    } else if (now_sec - last_patrol_step_sim_time_ >= patrol_period_sec_) {
      last_patrol_step_sim_time_ = now_sec;
      target_yaw_ = std::remainder(target_yaw_ + patrol_step_rad_, 2.0 * M_PI);
    }
  }

  rmoss_interfaces::msg::Gimbal cmd;
  // pid for pitch
  double pitch_err = cur_pitch_ - target_pitch_;
  cmd.pitch = picth_pid_.Update(pitch_err, pid_period_);
  // pid for yaw
  double yaw_err = std::remainder(current - target_yaw_, 2 * M_PI);
  double yaw_cmd = yaw_pid_.Update(yaw_err, pid_period_);
  if (yaw_max_accel_ > 0.0) {
    const double dt = std::chrono::duration<double>(pid_period_).count();
    const double max_delta = yaw_max_accel_ * dt;
    yaw_cmd = last_yaw_cmd_ + std::clamp(yaw_cmd - last_yaw_cmd_, -max_delta, max_delta);
  }
  last_yaw_cmd_ = yaw_cmd;
  const double feedforward = has_odom_ ? chassis_rate_ : 0.0;
  cmd.yaw = std::clamp(feedforward + yaw_cmd, -20.0, 20.0);
  // set CMD
  gimbal_vel_actuator_->set(cmd);
}

void GimbalController::gimbal_state_timer_cb()
{
  rmoss_interfaces::msg::Gimbal gimbal_pos;
  gimbal_pos.pitch = cur_pitch_;
  gimbal_pos.yaw = cur_yaw_;
  ros_gimbal_state_pub_->publish(gimbal_pos);
}

void GimbalController::gimbal_cb(const rmoss_interfaces::msg::GimbalCmd::SharedPtr msg)
{
  // for pitch
  if (msg->pitch_type == msg->ABSOLUTE_ANGLE) {
    target_pitch_ = msg->position.pitch;
  } else if (msg->pitch_type == msg->RELATIVE_ANGLE) {
    target_pitch_ = cur_pitch_ + msg->position.pitch;
  } else {
    RCLCPP_WARN(node_->get_logger(), "pitch cmd type[%d] isn't supported!", msg->pitch_type);
  }
  // limitation for pitch
  target_pitch_ = std::min(target_pitch_, 1.0);
  target_pitch_ = std::max(target_pitch_, -1.0);
  const bool nav = std::chrono::steady_clock::now() < nav_until_;
  if (nav && nav_follow_) {
    return;
  }
  manual_override_ = true;
  // for yaw
  if (msg->yaw_type == msg->ABSOLUTE_ANGLE) {
    target_yaw_ = msg->position.yaw;
  } else if (msg->yaw_type == msg->RELATIVE_ANGLE) {
    target_yaw_ = cur_yaw_.load() - (has_odom_ ? chassis_yaw_ : 0.0) + msg->position.yaw;
  } else {
    RCLCPP_WARN(node_->get_logger(), "yaw cmd type[%d] isn't supported!", msg->yaw_type);
  }
}

void GimbalController::set_yaw_pid(struct PidParam pid_param)
{
  yaw_pid_.Init(
    pid_param.p, pid_param.i, pid_param.d, pid_param.imax,
    pid_param.imin, pid_param.cmdmax, pid_param.cmdmin, pid_param.offset);
}
void GimbalController::set_pitch_pid(struct PidParam pid_param)
{
  picth_pid_.Init(
    pid_param.p, pid_param.i, pid_param.d, pid_param.imax,
    pid_param.imin, pid_param.cmdmax, pid_param.cmdmin, pid_param.offset);
}

void GimbalController::reset()
{
  target_pitch_ = 0;
  target_yaw_ = 0;
  last_yaw_cmd_ = 0;
}

}  // namespace rmoss_gz_base
