/*
 * 文件功能概述：
 * 这个节点位于自瞄输出和串口发送之间，用于对云台控制指令做模式分发和安全裁决。
 *
 * 新核心逻辑：
 * 1. 接收自瞄模块输出的 GimbalCmd；
 * 2. 接收当前云台状态 Gimbal；
 * 3. 接收行为树/决策树发出的 request_buff；
 * 4. 如果 request_buff == true，则持续上报 buff 状态；
 *    只有在自瞄连续丢失一段时间后才进入 buff yaw 接管：
 *    - 查询 buff 相对底盘坐标系的 TF；
 *    - 计算云台需要转向 buff 的 yaw；
 *    - 输出 buff 角度控制；
 *    - 禁止开火；
 *    - 不做自瞄有效判断；
 *    - 不做特殊区域禁火判断。
 * 5. 一旦自瞄重新瞄到目标，立即退出 buff yaw 接管，恢复普通自瞄模式：
 *    - 判断自瞄角度是否有效；
 *    - 无效则原样输出；
 *    - 有效但无距离则原样输出；
 *    - 有效且有距离才计算敌人在 map 下的位置；
 *    - 调用 /region_behavior/get_region 判断特殊区域；
 *    - 敌人在特殊区域时禁止开火。
 * 6. 定时发布 enemy_area；
 * 7. 可选发布 RViz Marker，用于显示敌人位置。
 */

#include "calculate_attack_pose_if_available/decide_shoot_and_pose.hpp"
/*
 * DecideShootAndPose 构造函数
 *
 * 作用：
 * 1. 初始化 ROS2 节点；
 * 2. 声明并读取参数；
 * 3. 初始化 TF 监听器和广播器；
 * 4. 创建 service client；
 * 5. 创建 topic subscriber；
 * 6. 创建 topic publisher；
 * 7. 创建定时器；
 * 8. 初始化自瞄状态时间戳。
 */
DecideShootAndPose::DecideShootAndPose()
    : Node("decide_shot_and_pose")
{
    this->declare_parameter("base_link_frame_id", "aft_mapped");
    this->declare_parameter("chase_visualize", true);
    this->declare_parameter("our_color", "red");

    this->get_parameter("base_link_frame_id", base_link_frame_id);
    this->get_parameter("chase_visualize", chase_visualize);
    this->get_parameter("our_color", our_color);
    std::transform(our_color.begin(), our_color.end(), our_color.begin(), ::tolower);
    if (our_color != "red" && our_color != "blue")
    {
        RCLCPP_WARN(this->get_logger(), "Invalid our_color: %s, fallback to red", our_color.c_str());
        our_color = "red";
    }
    RCLCPP_INFO(this->get_logger(), "our_color: %s", our_color.c_str());

    tf2_buffer = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf2_listener = std::make_unique<tf2_ros::TransformListener>(*tf2_buffer);
    tf2_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(this);

    rclcpp::SubscriptionOptions sub_opts;
    callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    sub_opts.callback_group = callback_group_;

    client_get_region_ = this->create_client<region_behavior::srv::GetRegion>(
        "/region_behavior/get_region",
        rmw_qos_profile_services_default,
        callback_group_);
    gimbal_cmd_sub_ = this->create_subscription<rm_interfaces::msg::GimbalCmd>(
        "/serial/process_gimbal", rclcpp::SensorDataQoS(),
        std::bind(&DecideShootAndPose::gimbal_cmd_callback, this, std::placeholders::_1));
    gimbal_sub_ = this->create_subscription<rm_interfaces::msg::Gimbal>(
        "/serial/gimbal_status", rclcpp::SensorDataQoS(),
        std::bind(&DecideShootAndPose::gimbal_callback, this, std::placeholders::_1));
    buff_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/request_buff", rclcpp::QoS(rclcpp::KeepLast(10)),
        std::bind(&DecideShootAndPose::buff_callback, this, std::placeholders::_1),
        sub_opts);

    outpost_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/serial/nav_pitch", rclcpp::QoS(rclcpp::KeepLast(10)),
        std::bind(&DecideShootAndPose::outpost_callback, this, std::placeholders::_1),
        sub_opts);
    
    skip_aim_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/skip_aim", rclcpp::QoS(rclcpp::KeepLast(10)),
        std::bind(&DecideShootAndPose::skip_aim_callback, this, std::placeholders::_1));

    gimbal_cmd_pub_ = this->create_publisher<rm_interfaces::msg::GimbalCmd>(
        "/serial/process_gimbal_aft_inv", rclcpp::SensorDataQoS());
    buff_pub_ = this->create_publisher<std_msgs::msg::Bool>(
        "/serial/buff_status_req", rclcpp::QoS(rclcpp::KeepLast(10)));
    enemy_area_pub_ = this->create_publisher<std_msgs::msg::Bool>(
        "/tree/enemy_area", rclcpp::QoS(rclcpp::KeepLast(10)));
    send_enemy_area_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100), std::bind(&DecideShootAndPose::send_enemy_area, this));
    marker_array_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("enemy_markers", 10);
    has_auto_aim_start_time_ = this->now();
}

/*
 * 旧版本特殊区域查询函数。
 *
 * 当前新框架中，特殊区域查询逻辑已经合并到 handle_normal_auto_aim_mode() 内部。
 * 因此这个函数先注释掉，避免同一套 get_region 判断逻辑维护两份。
 *
 * 注意：
 * 你的 hpp 里目前仍然声明了 inquire_enemy_status()。
 * 只要 cpp 中没有再调用这个函数，一般不会导致链接错误。
 * 如果后续彻底删除该函数，也建议同步删除 hpp 中的声明。
 */
/*
void DecideShootAndPose::inquire_enemy_status(geometry_msgs::msg::Point enemy_pos)
{
    if (!client_get_region_->wait_for_service(std::chrono::seconds(2)))
    {
        RCLCPP_WARN(this->get_logger(), "Service /get_region not available.");
        gimbal_cmd_pub_->publish(gimbal_cmd_msg_);
        return;
    }

    auto request = std::make_shared<region_behavior::srv::GetRegion::Request>();
    std::vector<geometry_msgs::msg::Point> enemy_pos_vec;
    enemy_pos_vec.push_back(enemy_pos);
    request->locations = enemy_pos_vec;

    using ServiceResponseFuture =
        rclcpp::Client<region_behavior::srv::GetRegion>::SharedFuture;

    const int target_region_id = (our_color == "red") ? 3 : 4;

    auto response_callback = [this, target_region_id](ServiceResponseFuture future)
    {
        auto response = future.get();

        for (size_t i = 0; i < response->region_ids.size(); ++i)
        {
            if (response->region_ids[i] == target_region_id)
            {
                RCLCPP_INFO(this->get_logger(), "Enemy in special area");

                gimbal_cmd_msg_.pitch = 0.0;
                gimbal_cmd_msg_.big_yaw = 0.0;
                gimbal_cmd_msg_.small_yaw = 0.0;
                gimbal_cmd_msg_.fire_advice = false;

                enemy_area_msg.data = true;
                gimbal_cmd_pub_->publish(gimbal_cmd_msg_);
                return;
            }
            else
            {
                gimbal_cmd_pub_->publish(gimbal_cmd_msg_);
            }
        }
    };

    client_get_region_->async_send_request(request, response_callback);
}
*/

void DecideShootAndPose::send_enemy_area()
{
    enemy_area_pub_->publish(enemy_area_msg);
}

void DecideShootAndPose::gimbal_cmd_callback(
    const rm_interfaces::msg::GimbalCmd::SharedPtr msg)
{
    // 每收到一帧自瞄指令，都先保存原始指令。
    // 后续分支会在这个副本基础上改写。
    gimbal_cmd_msg_ = *msg;

    // 默认认为敌人没有进入特殊区域。
    // 只有普通自瞄模式 + 有距离 + get_region 返回特殊区域时才会置 true。
    enemy_area_msg.data = false;

    // buff 状态只表示“当前是否仍处于 buff 任务中”。
    // yaw 是否由 buff 接管，单独由下方的丢瞄超时逻辑决定。
    buff_status_msg_.data = request_buff;

    const bool auto_aim_invalid =
        fabs(msg->pitch) < 1e-7 &&
        fabs(msg->big_yaw) < 1e-7 &&
        fabs(msg->small_yaw) < 1e-7;

    if (auto_aim_invalid)
    {
        if (
            request_buff &&
            this->now() - has_auto_aim_start_time_ > rclcpp::Duration::from_seconds(0.0))
        {
            handle_buff_mode();
            return;
        }
        if (request_outpost)
        {
            handle_outpost_mode();
            return;
        }   
        gimbal_cmd_pub_->publish(gimbal_cmd_msg_);
        buff_pub_->publish(buff_status_msg_);
        return;
    }
    
    has_auto_aim_start_time_ = this->now();
    handle_normal_auto_aim_mode(msg);
}

void DecideShootAndPose::handle_outpost_mode()
{
    try{
        geometry_msgs::msg::TransformStamped base_to_outpost =
            tf2_buffer->lookupTransform("base_link", "outpost", rclcpp::Time(0));

        const double outpost_x = base_to_outpost.transform.translation.x;
        const double outpost_y = base_to_outpost.transform.translation.y;

        const double outpost_yaw_in_base =
            std::atan2(outpost_y, outpost_x) * 180.0 / M_PI + 180.0;

        gimbal_cmd_msg_.big_yaw = static_cast<double>(
            normalize_angle(
                static_cast<float>(outpost_yaw_in_base + gimbal_msg_.big_yaw)));

        gimbal_cmd_msg_.pitch = 0.0;
        gimbal_cmd_msg_.small_yaw = 0.0 ;
        gimbal_cmd_msg_.fire_advice = false;

        gimbal_cmd_pub_->publish(gimbal_cmd_msg_);
        // RCLCPP_INFO(this->get_logger(), "outpost!! big_yaw = %f", gimbal_cmd_msg_.big_yaw );

        
        return;
    }
    catch (const tf2::TransformException &ex)
    {       
        RCLCPP_WARN(
            this->get_logger(),
            "Could not transform base_link to outpost: %s",
            ex.what());

        gimbal_cmd_msg_.pitch = 0.0;
        gimbal_cmd_msg_.big_yaw = 0.0;
        gimbal_cmd_msg_.small_yaw = 0.0;
        gimbal_cmd_msg_.fire_advice = false;

        gimbal_cmd_pub_->publish(gimbal_cmd_msg_);
        return;
    }

}
void DecideShootAndPose::handle_buff_mode()
{
    // buff 模式仅在 request_buff 为 true 且自瞄连续丢失后接管 yaw。
    // 一旦自瞄恢复，gimbal_cmd_callback() 会重新走普通自瞄分支。
    enemy_area_msg.data = false;
    buff_status_msg_.data = true;

    try
    {
        // 当前沿用你原代码中的 TF 查询方式：base_link -> buff。
        // 如果你的 TF 树实际使用 base_link_frame_id，例如 aft_mapped -> buff，
        // 可以把 "base_link" 改成 base_link_frame_id。
        geometry_msgs::msg::TransformStamped base_to_buff =
            tf2_buffer->lookupTransform("base_link", "buff", rclcpp::Time(0));

        const double buff_x = base_to_buff.transform.translation.x;
        const double buff_y = base_to_buff.transform.translation.y;

        // 沿用旧代码的 buff yaw 计算方式。
        // atan2 得到 buff 在底盘坐标系下的方向；
        // +180 是原来的坐标约定，如果实车方向反了，再单独调整这里。
        const double buff_yaw_in_base =
            std::atan2(buff_y, buff_x) * 180.0 / M_PI + 180.0;

        // 将 buff 相对底盘方向叠加当前云台大 yaw，
        // 得到最终要发给云台的大 yaw 控制量。
        buff_big_yaw = static_cast<double>(
            normalize_angle(
                static_cast<float>(buff_yaw_in_base + gimbal_msg_.big_yaw)));

        // buff 模式只控制云台大 yaw 转向 buff。
        // 不控制 pitch 和 small_yaw。
        // buff 模式下禁止开火。
        gimbal_cmd_msg_.big_yaw = buff_big_yaw;
        gimbal_cmd_msg_.pitch = 0.0;
        gimbal_cmd_msg_.small_yaw = 0.0;
        gimbal_cmd_msg_.fire_advice = false;

        gimbal_cmd_pub_->publish(gimbal_cmd_msg_);
        buff_pub_->publish(buff_status_msg_);
        return;
    }
    catch (const tf2::TransformException &ex)
    {
        RCLCPP_WARN(
            this->get_logger(),
            "Could not transform base_link to buff: %s",
            ex.what());

        // TF 查询失败时，不应该开火。
        // 这里输出安全指令，避免 buff 模式下 TF 失败却保留上一帧攻击意图。

        gimbal_cmd_msg_.pitch = 0.0;
        gimbal_cmd_msg_.big_yaw = 0.0;
        gimbal_cmd_msg_.small_yaw = 0.0;
        gimbal_cmd_msg_.fire_advice = false;

        gimbal_cmd_pub_->publish(gimbal_cmd_msg_);
        buff_pub_->publish(buff_status_msg_);
        return;
    }
}

void DecideShootAndPose::handle_normal_auto_aim_mode(
    const rm_interfaces::msg::GimbalCmd::SharedPtr msg)
{
    // 普通自瞄模式下，是否仍处于 buff 任务由 request_buff 决定；
    // 这里不再修改 buff 状态，只负责发布当前状态。
    buff_pub_->publish(buff_status_msg_);

    if(skip_aim_){
        gimbal_cmd_msg_.fire_advice = false;
    }

    // 情况一：自瞄角度无效。
    // 沿用老版本逻辑：
    // pitch、big_yaw、small_yaw 全部接近 0，就认为没瞄到目标。
    const bool auto_aim_invalid =
        fabs(msg->pitch) < 1e-7 &&
        fabs(msg->big_yaw) < 1e-7 &&
        fabs(msg->small_yaw) < 1e-7;

    if (auto_aim_invalid)
    {
        // 没瞄到目标时，普通自瞄模式不做任何额外干预。
        // 直接原样输出自瞄给出的空指令。
        enemy_area_msg.data = false;
        gimbal_cmd_pub_->publish(gimbal_cmd_msg_);
        return;
    }

    // 情况二：自瞄角度有效，但是没有目标距离。
    // 此时可以让云台按自瞄角度转，
    // 但是无法计算敌人在 map 下的位置，
    // 所以不能做特殊区域禁火判断。
    if (msg->target_distance == 0)
    {
        enemy_area_msg.data = false;
        gimbal_cmd_pub_->publish(gimbal_cmd_msg_);
        return;
    }

    // 情况三：自瞄角度有效，并且有距离。
    // 只有这种情况才允许计算敌人地图坐标，并调用特殊区域服务。
    try
    {
        if (msg->target_distance > 0)
        {
            // 查询机器人底盘在 map 下的位置和姿态。
            geometry_msgs::msg::TransformStamped map_to_base =
                tf2_buffer->lookupTransform(
                    "map",
                    "base_link",
                    rclcpp::Time(0));

            robot_position_x = map_to_base.transform.translation.x;
            robot_position_y = map_to_base.transform.translation.y;

            // 计算目标相对底盘的 yaw 方向。
            // 沿用原代码的角度约定。
            const float yaw_diff =
                -normalize_angle(gimbal_msg_.big_yaw - msg->big_yaw);

            RCLCPP_INFO(this->get_logger(), "%f", yaw_diff);

            // 根据距离、yaw、pitch 计算敌人在底盘坐标系下的位置。
            geometry_msgs::msg::PointStamped enemy_pos_in_base;
            enemy_pos_in_base.header.frame_id = base_link_frame_id;
            enemy_pos_in_base.header.stamp = this->now();

            enemy_pos_in_base.point.x =
                msg->target_distance *
                cos(yaw_diff / 180.0 * M_PI) *
                cos(msg->pitch / 180.0 * M_PI);

            enemy_pos_in_base.point.y =
                msg->target_distance *
                sin(yaw_diff / 180.0 * M_PI) *
                cos(msg->pitch / 180.0 * M_PI);

            enemy_pos_in_base.point.z =
                msg->target_distance *
                sin(msg->pitch / 180.0 * M_PI);

            // 转换到 map 坐标系，用于区域判断。
            geometry_msgs::msg::PointStamped enemy_pos_in_map;
            tf2::doTransform(enemy_pos_in_base, enemy_pos_in_map, map_to_base);

            // 可视化只属于普通自瞄分支。
            // buff 模式不发布 enemy marker。
            if (chase_visualize)
            {
                publish_enemy_marker(enemy_pos_in_map.point);
            }

            // 当前帧指令快照。
            // 由于 get_region 是异步返回，不能让回调直接依赖成员变量 gimbal_cmd_msg_。
            // 否则下一帧消息可能覆盖当前帧。
            auto cmd_snapshot = gimbal_cmd_msg_;

            // 构造区域查询请求。
            auto request =
                std::make_shared<region_behavior::srv::GetRegion::Request>();

            request->locations.push_back(enemy_pos_in_map.point);

            // 红方和蓝方对应的特殊区域 id 不同。
            const int target_region_id = (our_color == "red") ? 3 : 4;

            using GetRegion = region_behavior::srv::GetRegion;
            using ServiceResponseFuture = rclcpp::Client<GetRegion>::SharedFuture;

            // 如果服务不可用，就不做禁火裁决，直接原样输出当前自瞄指令。
            if (!client_get_region_->wait_for_service(std::chrono::seconds(2)))
            {
                RCLCPP_WARN(
                    this->get_logger(),
                    "Service /region_behavior/get_region not available.");

                enemy_area_msg.data = false;
                gimbal_cmd_pub_->publish(gimbal_cmd_msg_);
                return;
            }

            client_get_region_->async_send_request(
                request,
                [this, target_region_id, cmd_snapshot](ServiceResponseFuture future)
                {
                    auto response = future.get();
                    if (!response)
                    {
                        RCLCPP_WARN(this->get_logger(), "GetRegion response is null");
                        return;
                    }

                    bool enemy_in_special_area = false;

                    for (size_t i = 0; i < response->region_ids.size(); ++i)
                    {
                        if (response->region_ids[i] == target_region_id)
                        {
                            enemy_in_special_area = true;
                            break;
                        }
                    }

                    // 注意：这里复制一份局部变量，而不是修改捕获的 cmd_snapshot
                    auto output_cmd = cmd_snapshot;

                    if (enemy_in_special_area)
                    {
                        RCLCPP_INFO(this->get_logger(), "Enemy in special area");

                        // 敌人进入特殊区域时，清空云台控制量并禁止开火。
                        output_cmd.pitch = 0.0;
                        output_cmd.big_yaw = 0.0;
                        output_cmd.small_yaw = 0.0;
                        output_cmd.fire_advice = false;

                        enemy_area_msg.data = true;
                        gimbal_cmd_msg_ = output_cmd;
                        gimbal_cmd_pub_->publish(gimbal_cmd_msg_);
                        return;
                    }

                    // 敌人不在特殊区域，原样发布当前帧自瞄指令。
                    enemy_area_msg.data = false;
                    gimbal_cmd_msg_ = output_cmd;
                    gimbal_cmd_pub_->publish(gimbal_cmd_msg_);
                });

            return;
        }

        // target_distance < 0 的情况当前代码没有定义。
        // 为安全起见，直接原样输出，不做特殊区域判断。
        enemy_area_msg.data = false;
        gimbal_cmd_pub_->publish(gimbal_cmd_msg_);
        return;
    }
    catch (const std::exception &ex)
    {
        RCLCPP_ERROR(
            this->get_logger(),
            "Could not transform enemy position: %s",
            ex.what());

        // TF 或计算异常时，不做特殊区域禁火判断。
        // 保持老版本“无法判断则原样输出”的风格。
        enemy_area_msg.data = false;
        gimbal_cmd_pub_->publish(gimbal_cmd_msg_);
        return;
    }
}


void DecideShootAndPose::gimbal_callback(const rm_interfaces::msg::Gimbal::SharedPtr msg)
{
    gimbal_msg_ = *msg;
}

void DecideShootAndPose::buff_callback(
    const std_msgs::msg::Bool::SharedPtr msg)
{
    // request_buff 现在表示“决策树是否要求进入 buff 模式”。
    // true  -> gimbal_cmd_callback 中直接进入 handle_buff_mode()
    // false -> gimbal_cmd_callback 中进入普通自瞄处理
    request_buff = msg->data;
}

void DecideShootAndPose::outpost_callback(
    const std_msgs::msg::Bool::SharedPtr msg)
{
    // request_outpost 现在表示“决策树是否要求进入 打前哨站 模式”。
    // true  -> gimbal_cmd_callback 中直接进入 handle_outpost_mode()
    // false -> gimbal_cmd_callback 中进入普通自瞄处理
    request_outpost = msg->data;
}

void DecideShootAndPose::skip_aim_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    skip_aim_ = msg->data;
}
float DecideShootAndPose::normalize_angle(float angle)
{
    while (angle > 180.0)
        angle -= 2.0 * 180.0;
    while (angle < -180.0)
        angle += 2.0 * 180.0;
    return angle;
}

void DecideShootAndPose::publish_enemy_marker(
    const geometry_msgs::msg::Point &position)
{
    visualization_msgs::msg::MarkerArray marker_array;

    visualization_msgs::msg::Marker enemy_marker;
    enemy_marker.header.frame_id = "map";
    enemy_marker.header.stamp = this->now();
    enemy_marker.ns = "enemy";
    enemy_marker.id = 0;
    enemy_marker.type = visualization_msgs::msg::Marker::SPHERE;
    enemy_marker.action = visualization_msgs::msg::Marker::ADD;

    enemy_marker.pose.position = position;
    enemy_marker.pose.orientation.w = 1.0;

    enemy_marker.scale.x = 0.2;
    enemy_marker.scale.y = 0.2;
    enemy_marker.scale.z = 0.2;

    enemy_marker.color.r = 1.0;
    enemy_marker.color.g = 0.0;
    enemy_marker.color.b = 0.0;
    enemy_marker.color.a = 1.0;

    enemy_marker.lifetime = rclcpp::Duration::from_seconds(0.5);

    marker_array.markers.push_back(enemy_marker);

    marker_array_pub_->publish(marker_array);
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DecideShootAndPose>();

    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
