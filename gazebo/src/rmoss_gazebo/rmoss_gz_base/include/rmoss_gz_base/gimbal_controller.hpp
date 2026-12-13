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

#ifndef RMOSS_GZ_BASE__GIMBAL_CONTROLLER_HPP_
#define RMOSS_GZ_BASE__GIMBAL_CONTROLLER_HPP_

#include <memory>
#include <string>

#include <QSharedMemory>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/int32.hpp"
#include "rmoss_interfaces/msg/gimbal_cmd.hpp"
#include "rmoss_interfaces/msg/gimbal.hpp"
#include "pid.hpp"
#include "hardware_interface.hpp"

namespace rmoss_gz_base
{

class GimbalController
{
public:
  GimbalController(
    rclcpp::Node::SharedPtr node,
    Actuator<rmoss_interfaces::msg::Gimbal>::SharedPtr gimbal_vel_actuator,
    Sensor<rmoss_interfaces::msg::Gimbal>::SharedPtr gimbal_pos_sensor,
    const std::string & controller_name = "gimbal_controller");
  ~GimbalController() {}

public:
  void set_yaw_pid(struct PidParam pid_param);
  void set_pitch_pid(struct PidParam pid_param);
  // set gimbal's motor limit (TODO)
  // void set_yaw_motor_limit(double min, double max) {}
  // void set_pitch_motor_limit(double min, double max) {}
  void reset();

private:
  void gimbal_cb(const rmoss_interfaces::msg::GimbalCmd::SharedPtr msg);
  void patrol_mode_cb(const std_msgs::msg::Int32::SharedPtr msg);
  void apply_patrol_mode(int mode);
  void poll_patrol_shared_memory();
  void update();
  void gimbal_state_timer_cb();

private:
  rclcpp::Node::SharedPtr node_;
  // ros pub and sub
  rclcpp::Subscription<rmoss_interfaces::msg::GimbalCmd>::SharedPtr ros_gimbal_cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr ros_patrol_mode_sub_;
  rclcpp::Publisher<rmoss_interfaces::msg::Gimbal>::SharedPtr ros_gimbal_state_pub_;
  rclcpp::TimerBase::SharedPtr controller_timer_;
  rclcpp::TimerBase::SharedPtr gimbal_state_timer_;
  // control interface
  Actuator<rmoss_interfaces::msg::Gimbal>::SharedPtr gimbal_vel_actuator_;
  Sensor<rmoss_interfaces::msg::Gimbal>::SharedPtr gimbal_pos_sensor_;
  // target data
  double target_pitch_{0};
  double target_yaw_{0};
  double cur_pitch_{0};
  double cur_yaw_{0};
  // pid and pid parameter
  PidParam picth_pid_param_;
  PidParam yaw_pid_param_;
  gz::math::PID picth_pid_;
  gz::math::PID yaw_pid_;
  std::chrono::nanoseconds pid_period_;
  // big-yaw periodic patrol toggled by 0/1 (Gazebo RefereeUI QSharedMemory + /big_yaw_patrol topic)
  // 0 = follow/align with chassis & fake_baselink forward (default, no rotation)
  // 1 = periodic +90 deg / 1.5 s patrol
  int patrol_mode_{0};
  bool manual_override_{false};
  double patrol_step_rad_{1.5707963267948966};
  double patrol_period_sec_{1.5};
  std::string patrol_shm_key_{"big_yaw_patrol"};
  QSharedMemory patrol_shm_;
  std::chrono::steady_clock::time_point last_patrol_step_time_{};
  std::chrono::steady_clock::time_point last_shm_poll_time_{};
  bool patrol_started_{false};
  double yaw_max_accel_{8.0};
  double last_yaw_cmd_{0.0};
  // flag
  bool update_pid_flag_{true};
};

}  // namespace rmoss_gz_base

#endif  // RMOSS_GZ_BASE__GIMBAL_CONTROLLER_HPP_
