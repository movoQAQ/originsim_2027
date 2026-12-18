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

#include "rmoss_gz_base/rmua19_robot_base_node.hpp"

#include <thread>
#include <memory>
#include <string>

namespace rmoss_gz_base
{

Rmua19RobotBaseNode::Rmua19RobotBaseNode(const rclcpp::NodeOptions & options)
{
  node_ = std::make_shared<rclcpp::Node>("robot_base", options);
  gz_node_ = std::make_shared<gz::transport::Node>();
  // parameters
  std::string world_name, robot_name;
  bool use_odometry = false;
  node_->declare_parameter("world_name", "default");
  node_->declare_parameter("robot_name", "1");
  node_->declare_parameter("use_odometry", use_odometry);
  node_->get_parameter("robot_name", robot_name);
  node_->get_parameter("world_name", world_name);
  node_->get_parameter("use_odometry", use_odometry);
  is_red_ = (robot_name.find("blue") == std::string::npos);


  // ign topic string
  // std::string gz_chassis_cmd_topic = "/" + robot_name + "/cmd_vel";
  std::string gz_pitch_cmd_topic = "/model/" + robot_name + "/joint/gimbal_pitch_joint/cmd_vel";
  std::string gz_yaw_cmd_topic = "/model/" + robot_name + "/joint/gimbal_yaw_joint/cmd_vel";
  std::string gz_joint_state_topic = "/world/" + world_name + "/model/" + robot_name +
    "/joint_state";
  std::string gz_gimbal_imu_topic = "/world/" + world_name + "/model/" + robot_name +
    "/link/gimbal_pitch/sensor/gimbal_imu/imu";
  // std::string gz_light_bar_cmd_topic = "/" + robot_name + "/color/set_state";


  std::string gz_chassis_cmd_topic = "/cmd_vel";
  // std::string gz_pitch_cmd_topic = "/model/joint/gimbal_pitch_joint/cmd_vel";
  // std::string gz_yaw_cmd_topic = "/model/joint/gimbal_yaw_joint/cmd_vel";
  // std::string gz_joint_state_topic = "/world/model/joint_state";
  // std::string gz_gimbal_imu_topic = "/world/model/link/gimbal_pitch/sensor/gimbal_imu/imu";
  std::string gz_light_bar_cmd_topic = "/color/set_state";


  // create hardware moudule
  // Actuator
  chassis_actuator_ = std::make_shared<rmoss_gz_base::IgnChassisActuator>(
    node_, gz_node_, gz_chassis_cmd_topic);
  gimbal_vel_actuator_ = std::make_shared<rmoss_gz_base::IgnGimbalActuator>(
    node_, gz_node_, gz_pitch_cmd_topic, gz_yaw_cmd_topic);
  shoot_actuator_ = std::make_shared<rmoss_gz_base::IgnShootActuator>(
    node_, gz_node_, robot_name, "small_shooter");
  gz_light_bar_cmd_ = std::make_shared<rmoss_gz_base::IgnLightBarCmd>(
    gz_node_, gz_light_bar_cmd_topic);
  // sensor wrapper
  gz_gimbal_encoder_ = std::make_shared<rmoss_gz_base::IgnGimbalEncoder>(
    node_, gz_node_, gz_joint_state_topic);
  gz_gimbal_imu_ = std::make_shared<rmoss_gz_base::IgnGimbalImu>(
    node_, gz_node_, gz_gimbal_imu_topic);
  // create controller and publisher
  chassis_controller_ = std::make_shared<rmoss_gz_base::ChassisController>(
    node_, chassis_actuator_, gz_gimbal_encoder_->get_position_sensor());
  gimbal_controller_ = std::make_shared<rmoss_gz_base::GimbalController>(
    node_, gimbal_vel_actuator_, gz_gimbal_encoder_->get_position_sensor());
  chassis_controller_->set_big_yaw_patrol(gimbal_controller_->patrol_mode() != 0);
  gimbal_controller_->set_patrol_mode_callback([this](int mode) {
    chassis_controller_->set_big_yaw_patrol(mode != 0);
  });
  shooter_controller_ = std::make_shared<rmoss_gz_base::ShooterController>(
    node_, shoot_actuator_, "small_shooter_controller");
  if (node_->declare_parameter("omni", false)) {
    fold_pub_ = gz_node_->Advertise<gz::msgs::Double>(
      "/model/" + robot_name + "/joint/roll_fold/0/cmd_pos");
  }
  // SwerveDrive publishes the chassis pose, while base_link rides on the big yaw.
  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
    "/Odometry", rclcpp::SensorDataQoS(), [this](const nav_msgs::msg::Odometry & odom) {
      const auto & q = odom.pose.pose.orientation;
      const double yaw = std::atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z));
      const double rate = odom.twist.twist.angular.z;
      if (std::isfinite(yaw) && std::isfinite(rate)) {
        sim_time_ = rclcpp::Time(odom.header.stamp).seconds();
        last_odom_ = std::chrono::steady_clock::now();
        chassis_controller_->set_sim_time(sim_time_);
        gimbal_controller_->set_chassis_motion(yaw, rate, sim_time_);
      }
    });
  region_sub_ = node_->create_subscription<rm_interfaces::msg::GimbalRegionCmd>(
    "/serial/gimbal_region_cmd", 1,
    [this](const rm_interfaces::msg::GimbalRegionCmd & msg) {
      if (fold_pub_ && (msg.chassis_mode == 1 || msg.chassis_mode == 2)) {
        // Hold the previous position on emergency stop or missing localization.
        if (msg.pass_special_region == 1 || msg.chassis_mode == 2) {
          gz::msgs::Double target;
          target.set_data(msg.chassis_mode == 1 ? M_PI_2 : 0.0);
          fold_pub_.Publish(target);
        }
      }
      const bool follow = msg.chassis_mode == 1;
      const bool stop = follow && msg.pass_special_region == 0;
      if ((!stop && std::chrono::steady_clock::now() - last_odom_ > std::chrono::milliseconds(300)) ||
        (msg.chassis_mode != 1 && msg.chassis_mode != 2) ||
        !std::isfinite(msg.pass_region_angle)) {
        return;
      }
      chassis_controller_->set_nav_mode(follow, stop, sim_time_);
      gimbal_controller_->set_nav_mode(follow, msg.pass_special_region == 1 ?
        msg.pass_region_angle : 500.0);
    });
  // odometry
  if (use_odometry) {
    gz_chassis_odometry_ = std::make_shared<rmoss_gz_base::IgnOdometry>(
      node_, gz_node_, "/" + robot_name + "/odometry");
    odometry_publisher_ = std::make_shared<rmoss_gz_base::OdometryPublisher>(
      node_, gz_chassis_odometry_->get_odometry_sensor());
  }
  //
  using namespace std::placeholders;
  std::string robot_status_topic = "/referee_system/" + robot_name + "/robot_status";
  robot_status_sub_ = node_->create_subscription<rmoss_interfaces::msg::RobotStatus>(
    robot_status_topic, 10, std::bind(&Rmua19RobotBaseNode::robot_status_cb, this, _1));
  std::string enable_power_topic = "/referee_system/" + robot_name + "/enable_power";
  enable_power_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
    enable_power_topic, 10, std::bind(&Rmua19RobotBaseNode::enable_power_cb, this, _1));
  // enable actuator and sensor
  chassis_actuator_->enable(true);
  gimbal_vel_actuator_->enable(true);
  shoot_actuator_->enable(true);
  gz_gimbal_encoder_->enable(true);
  gz_gimbal_imu_->enable(true);
  if (use_odometry) {
    gz_chassis_odometry_->enable(true);
  }
}

void Rmua19RobotBaseNode::robot_status_cb(
  const rmoss_interfaces::msg::RobotStatus::SharedPtr msg)
{
  int remain_num = msg->total_projectiles - msg->used_projectiles;
  if (remain_num < 0) {
    remain_num = 0;
  }
  shoot_actuator_->update_remain_num(remain_num);
}

void Rmua19RobotBaseNode::enable_power_cb(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (msg->data) {
    // enable power
    chassis_actuator_->enable(true);
    gimbal_vel_actuator_->enable(true);
    shoot_actuator_->enable(true);
    if (is_red_) {
      gz_light_bar_cmd_->set_state(1);
    } else {
      gz_light_bar_cmd_->set_state(2);
    }
  } else {
    // disable power
    chassis_actuator_->enable(false);
    gimbal_vel_actuator_->enable(false);
    shoot_actuator_->enable(false);
    gz_light_bar_cmd_->set_state(0);
  }
}

}  // namespace rmoss_gz_base

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rmoss_gz_base::Rmua19RobotBaseNode)
