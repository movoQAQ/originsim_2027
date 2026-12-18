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
#include "rmoss_gz_base/chassis_controller.hpp"

#include <algorithm>
#include <memory>
#include <string>


namespace rmoss_gz_base
{
ChassisController::ChassisController(
  rclcpp::Node::SharedPtr node,
  Actuator<geometry_msgs::msg::Twist>::SharedPtr chassis_actuator,
  Sensor<rmoss_interfaces::msg::Gimbal>::SharedPtr gimbal_encoder,
  const std::string & controller_name)
: node_(node), chassis_actuator_(chassis_actuator), gimbal_encoder_(gimbal_encoder)
{
  node_->declare_parameter(controller_name + ".follow_yaw", follow_mode_flag_);
  node_->get_parameter(controller_name + ".follow_yaw", follow_mode_flag_);
  node_->declare_parameter(controller_name + ".spin_vel_comp_time", spin_vel_comp_time_);
  node_->get_parameter(controller_name + ".spin_vel_comp_time", spin_vel_comp_time_);
  declare_pid_parameter(node_, controller_name + ".follow_yaw_pid");
  get_pid_parameter(node_, controller_name + ".follow_yaw_pid", chassis_pid_param_);
  set_chassis_pid(chassis_pid_param_);
  // sensor data
  gimbal_encoder_->add_callback(
    [this](const rmoss_interfaces::msg::Gimbal & data, const rclcpp::Time & /*stamp*/) {
      // Limit yaw data to [0, 2*PI)
      cur_yaw_ = std::remainder(data.yaw, 2 * M_PI);
    });
  // ros sub
  using namespace std::placeholders;
  ros_chassis_cmd_sub_ = node_->create_subscription<rmoss_interfaces::msg::ChassisCmd>(
    "chassis_cmd", 10, std::bind(&ChassisController::chassis_cb, this, _1));
  ros_cmd_vel_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel_chassis", 10, std::bind(&ChassisController::cmd_vel_cb, this, _1));
  // timer and set_parameters callback
  auto period = std::chrono::milliseconds(10);
  controller_timer_ = node_->create_wall_timer(
    period, std::bind(&ChassisController::update, this));
}

void ChassisController::update()
{
  geometry_msgs::msg::Twist result_vel;
  const bool nav = std::chrono::steady_clock::now() < nav_until_;
  const double yaw = cur_yaw_.load();
  if (nav && nav_stop_) {
    chassis_actuator_->set(result_vel);
    return;
  }
  const bool connector_follow = nav && nav_follow_;
  const bool follow_mode = connector_follow || !big_yaw_patrol_;
  if (follow_mode) {
    // Follow mode (跟头模式): align chassis yaw to big yaw (cur_yaw_ -> 0).
    result_vel.angular.z = std::clamp(-5.0 * yaw, -7.0, 7.0);
  } else {
    // Spin mode (陀螺模式): CCW spin synchronized with big-yaw opposite CW patrol.
    if (!has_sim_time_) {
      spin_rate_ = std::sqrt(47.0);
    }
    result_vel.angular.z = spin_rate_;
  }
  // Compensate control-to-physics latency so linear velocity in base_link/world stays accurate during spin.
  const double yaw_comp = yaw + result_vel.angular.z * spin_vel_comp_time_;
  result_vel.linear.x =  target_vel_.linear.x * std::cos(yaw_comp) + target_vel_.linear.y * std::sin(yaw_comp);
  result_vel.linear.y = -target_vel_.linear.x * std::sin(yaw_comp) + target_vel_.linear.y * std::cos(yaw_comp);
  // publish CMD
  chassis_actuator_->set(result_vel);
}

void ChassisController::chassis_cb(const rmoss_interfaces::msg::ChassisCmd::SharedPtr msg)
{
  if (msg->type == msg->VELOCITY || msg->type == msg->FOLLOW_GIMBAL) {
    target_vel_.linear.x = msg->twist.linear.x;
    target_vel_.linear.y = msg->twist.linear.y;
    target_vel_.angular.z = msg->twist.angular.z;
  } else {
    RCLCPP_WARN(node_->get_logger(), "chassis type[%d] isn't supported!", msg->type);
  }
}

void ChassisController::cmd_vel_cb(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  target_vel_ = *msg;
}

void ChassisController::set_chassis_pid(PidParam pid_param)
{
  chassis_pid_.Init(
    pid_param.p, pid_param.i, pid_param.d, pid_param.imax,
    pid_param.imin, pid_param.cmdmax, pid_param.cmdmin, pid_param.offset);
}

void ChassisController::reset()
{
  target_vel_.linear.x = 0;
  target_vel_.linear.y = 0;
  target_vel_.angular.z = 0;
  chassis_pid_.Reset();
}

}  // namespace rmoss_gz_base
