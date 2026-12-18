/*
 * @LastEditors: Tonytpc ykq31415926@163.com
 * @Date: 2025-09-19 15:00:39
 * @LastEditTime: 2025-09-28 22:06:55
 * @FilePath: decide_shoot_and_pose.hpp
 */
#ifndef DECIDE_SHOT_AND_POSE_HPP_
#define DECIDE_SHOT_AND_POSE_HPP_

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rm_interfaces/msg/gimbal.hpp"
#include "rm_interfaces/msg/gimbal_cmd.hpp"
#include "rm_interfaces/msg/is_able_to_chase_call.hpp"
#include "rm_interfaces/msg/is_able_to_chase_send.hpp"
#include "rm_interfaces/msg/target.hpp"
// #include "rm_interfaces/srv/invincible_inquire.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"
#include "region_behavior/srv/get_region.hpp"
#include "std_msgs/msg/bool.hpp"

class DecideShootAndPose : public rclcpp::Node
{
public:
    DecideShootAndPose();

    ///void inquire_enemy_status(geometry_msgs::msg::Point enemy_pos);
    

private:
    rclcpp::CallbackGroup::SharedPtr callback_group_;

    rclcpp::Client<region_behavior::srv::GetRegion>::SharedPtr client_get_region_;
    rclcpp::Publisher<rm_interfaces::msg::GimbalCmd>::SharedPtr gimbal_cmd_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_array_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr enemy_area_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr buff_pub_;
    rclcpp::Subscription<rm_interfaces::msg::GimbalCmd>::SharedPtr gimbal_cmd_sub_;
    rclcpp::Subscription<rm_interfaces::msg::Gimbal>::SharedPtr gimbal_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr buff_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr outpost_sub_;
    
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr skip_aim_sub_;


    rclcpp::TimerBase::SharedPtr send_enemy_area_timer_;

    std::unique_ptr<tf2_ros::Buffer> tf2_buffer;
    std::unique_ptr<tf2_ros::TransformListener> tf2_listener;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf2_broadcaster;

    void gimbal_cmd_callback(const rm_interfaces::msg::GimbalCmd::SharedPtr msg);
    void gimbal_callback(const rm_interfaces::msg::Gimbal::SharedPtr msg);

    void buff_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void outpost_callback(const std_msgs::msg::Bool::SharedPtr msg);

    void skip_aim_callback(const std_msgs::msg::Bool::SharedPtr msg);

    void publish_enemy_marker(const geometry_msgs::msg::Point &position);
    void send_enemy_area();
    void handle_buff_mode();
    void handle_outpost_mode();


    void handle_normal_auto_aim_mode(const rm_interfaces::msg::GimbalCmd::SharedPtr msg);

    float normalize_angle(float angle);

    rm_interfaces::msg::GimbalCmd gimbal_cmd_msg_;
    rm_interfaces::msg::Gimbal gimbal_msg_;

    float robot_position_x = -100.0f;
    float robot_position_y = -100.0f;

    geometry_msgs::msg::PointStamped enemy_pos_in_map;
    std_msgs::msg::Bool enemy_area_msg;
    std_msgs::msg::Bool buff_status_msg_;
    //不做吊射，改为击打能量机关
    bool request_buff = false;     //决策树发来是否打符
    bool request_outpost = false;     //决策树发来是否打符

    double buff_big_yaw = 0.0;
    rclcpp::Time has_auto_aim_start_time_;


    bool chase_ready = false;
    std::string base_link_frame_id;
    std::string our_color;
    bool chase_visualize;
    bool skip_aim_ = false;
};

#endif  // DECIDE_SHOT_AND_POSE_HPP_
