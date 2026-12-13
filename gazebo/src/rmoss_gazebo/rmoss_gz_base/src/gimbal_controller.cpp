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
    "Big-yaw patrol control ready (default=%d: 0=aligned/static, 1=+%.1f deg / %.2f s; GUI shm='%s', topic='/big_yaw_patrol')",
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

void GimbalController::apply_patrol_mode(int mode)
{
  const int normalized = (mode != 0) ? 1 : 0;
  if (normalized == patrol_mode_) {
    return;
  }
  patrol_mode_ = normalized;
  manual_override_ = false;
  if (patrol_mode_ == 1) {
    patrol_started_ = true;
    last_patrol_step_time_ = std::chrono::steady_clock::now();
    target_yaw_ = cur_yaw_ - patrol_step_rad_;
    RCLCPP_INFO(node_->get_logger(), "big_yaw_patrol -> 1 (periodic patrol enabled)");
  } else {
    patrol_started_ = false;
    // Align cleanly back to nearest 0 deg (mod 360 deg) matching chassis & fake_baselink forward
    const double two_pi = 2.0 * M_PI;
    target_yaw_ = std::round(cur_yaw_ / two_pi) * two_pi;
    RCLCPP_INFO(
      node_->get_logger(),
      "big_yaw_patrol -> 0 (aligned/follow mode, returning to %.1f deg)",
      target_yaw_ * 180.0 / M_PI);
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

void GimbalController::update()
{
  poll_patrol_shared_memory();

  if (!manual_override_ && patrol_mode_ == 1) {
    const auto now = std::chrono::steady_clock::now();
    if (!patrol_started_) {
      patrol_started_ = true;
      last_patrol_step_time_ = now;
      target_yaw_ = cur_yaw_ - patrol_step_rad_;
    } else if (std::chrono::duration<double>(now - last_patrol_step_time_).count() >= patrol_period_sec_) {
      last_patrol_step_time_ = now;
      target_yaw_ = cur_yaw_ - patrol_step_rad_;
    }
  }

  rmoss_interfaces::msg::Gimbal cmd;
  // pid for pitch
  double pitch_err = cur_pitch_ - target_pitch_;
  cmd.pitch = picth_pid_.Update(pitch_err, pid_period_);
  // pid for yaw
  double yaw_err = cur_yaw_ - target_yaw_;
  double yaw_cmd = yaw_pid_.Update(yaw_err, pid_period_);
  if (yaw_max_accel_ > 0.0) {
    const double dt = std::chrono::duration<double>(pid_period_).count();
    const double max_delta = yaw_max_accel_ * dt;
    yaw_cmd = last_yaw_cmd_ + std::clamp(yaw_cmd - last_yaw_cmd_, -max_delta, max_delta);
  }
  last_yaw_cmd_ = yaw_cmd;
  cmd.yaw = yaw_cmd;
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
  manual_override_ = true;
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
  // for yaw
  if (msg->yaw_type == msg->ABSOLUTE_ANGLE) {
    target_yaw_ = msg->position.yaw;
  } else if (msg->yaw_type == msg->RELATIVE_ANGLE) {
    target_yaw_ = cur_yaw_ + msg->position.yaw;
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
