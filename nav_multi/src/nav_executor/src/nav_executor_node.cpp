#include <cmath>
#include <csignal>
#include <future>
#include <filesystem>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unordered_set>

#include "rm_interfaces/msg/gimbal_region_cmd.hpp"

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "nav_executor/path_planner.hpp"
#include "minco_controller/timed_trajectory.hpp"
#include "minco_controller/trajectory_safety.hpp"
#include "tf2/utils.h"
#include "minimum_jerk_smoother/smoother.hpp"
#include "nav_executor/connector_executor.hpp"
#include "referee_msg/msg/referee.hpp"
#include "std_msgs/msg/bool.hpp"
#include "nav_executor/path_executor.hpp"
#include "nav_executor/route_monitor.hpp"
#include "nav_executor/path_collision.hpp"
#include "map_server/map_view.hpp"
#include "map_server/map_client.hpp"
#include "map_server/velocity_field.hpp"
#include "rclcpp/parameter_map.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "topology_global_planner/topology_global_planner.hpp"
#include "yaml-cpp/yaml.h"

namespace
{
volatile std::sig_atomic_t shutdown_requested = 0;

void requestShutdown(int)
{
  shutdown_requested = 1;
}
} // namespace

namespace nav_executor
{
// 代价地图生产端与客户端共用导航配置
rclcpp::NodeOptions mapClientOptions(
  const std::string & filename, 
  const std::string & producer, 
  bool use_sim_time)
{
  if (filename.empty()) {
    return rclcpp::NodeOptions();
  }

  const auto source_name = "/" + producer;
  auto parameters = rclcpp::parameters_from_map(
    rclcpp::parameter_map_from_yaml_file(filename, source_name.c_str()), source_name.c_str());
  if (parameters.empty()) {
    throw std::invalid_argument("缺少地图客户端配置：" + producer + " in " + filename);
  }
  const auto config = YAML::LoadFile(filename);
  const bool dynamic_required = config["map_server"]["ros__parameters"]["dynamic_obstacles_enabled"].as<bool>(false);
  // 点云需求跟随同一配置中的生产端模式，避免静态模式永久等待不存在的点云。
  {
    bool found = false;
    for (auto & parameter : parameters) {
      if (parameter.get_name() == "require_cloud") {
        parameter = rclcpp::Parameter("require_cloud", dynamic_required);
        found = true;
      }
    }
    if (!found) {parameters.emplace_back("require_cloud", dynamic_required);}
  }
  // 启动时的时钟覆盖配置同步应用于进程内客户端
  bool clock_found = false;
  for (auto & parameter : parameters) {
    if (parameter.get_name() == "use_sim_time") {
      parameter = rclcpp::Parameter("use_sim_time", use_sim_time);
      clock_found = true;
    }
  }
  if (!clock_found) {
    parameters.emplace_back("use_sim_time", use_sim_time);
  }
  return rclcpp::NodeOptions().parameter_overrides(parameters);
}

map_server::VelocityFieldOptions loadVelocityFieldOptions(const std::string & filename)
{
  map_server::VelocityFieldOptions opt;
  if (filename.empty()) {
    return opt;
  }
  try {
    const auto root = YAML::LoadFile(filename);
    const auto vf = root["map_server"]["ros__parameters"]["velocity_field"];
    if (vf && vf.IsMap()) {
      auto read = [&vf](const char * key, double & target) {
        if (vf[key]) {target = vf[key].as<double>();}
      };
      if (vf["enabled"]) {opt.enabled = vf["enabled"].as<bool>();}
      read("min_speed_mps", opt.min_speed_mps);
      read("forward_horizon_s", opt.forward_horizon_s);
      read("max_forward_length_m", opt.max_forward_length_m);
      read("core_margin_m", opt.core_margin_m);
      read("back_margin_m", opt.back_margin_m);
      read("lateral_margin_m", opt.lateral_margin_m);
      read("lateral_speed_gain_s", opt.lateral_speed_gain_s);
      read("cost_weight", opt.cost_weight);
      read("delta_base_m", opt.delta_base_m);
      read("delta_speed_gain_s", opt.delta_speed_gain_s);
      read("max_delta_m", opt.max_delta_m);
      read("viz_threshold", opt.viz_threshold);
      opt.validate();
    }
  } catch (const std::exception &) {
    return map_server::VelocityFieldOptions{};
  }
  return opt;
}

// 提前校验拓扑配置，避免加载失败后规划器静默禁用拓扑
void validateTopology(const std::string & filename)
{
  const auto root = YAML::LoadFile(filename);
  if (!root["regions"].IsSequence() || root["regions"].size() == 0 ||
      !root["connectors"].IsSequence() || root["connectors"].size() == 0)
  {
    throw std::invalid_argument("Topology requires nonempty regions and connectors sequences");
  }
  const auto point = [](const YAML::Node & value) {
    const double x = value["x"].as<double>();
    const double y = value["y"].as<double>();
    if (!std::isfinite(x) || !std::isfinite(y)) {
      throw std::invalid_argument("Topology coordinates must be finite");
    }
    return std::pair<double, double>{x, y};
  };
  std::unordered_set<std::string> regions;
  for (const auto & region : root["regions"]) {
    const auto id = region["id"].as<std::string>();
    if (id.empty() || !regions.insert(id).second || !region["polygon"].IsSequence() ||
        region["polygon"].size() < 3)
    {
      throw std::invalid_argument("Invalid topology region ID or polygon");
    }
    if (region["name"]) {
      region["name"].as<std::string>();
    }
    for (const auto & vertex : region["polygon"]) {
      point(vertex);
    }
  }
  std::unordered_set<std::string> connectors;
  for (const auto & connector : root["connectors"]) {
    const auto id = connector["id"].as<std::string>();
    const auto mode = connector["mode"].as<std::string>();
    const double cost = connector["cost"] ? connector["cost"].as<double>() : 1.0;
    if (id.empty() || !connectors.insert(id).second ||
        !regions.count(connector["from"].as<std::string>()) ||
        !regions.count(connector["to"].as<std::string>()) ||
        (mode != "two_way" && mode != "one_way") || !std::isfinite(cost) || cost < 0.0 ||
        point(connector["portal"]["start"]) == point(connector["portal"]["end"]))
    {
      throw std::invalid_argument("Invalid topology connector: " + id);
    }
    const auto action = connector["action"].as<std::string>();
    if (action != "down" && action != "step") {
      throw std::invalid_argument("Unsupported connector action: " + action);
    }
  }
}

class NavExecutor : public rclcpp::Node
{
public:
  NavExecutor(std::shared_ptr<map_server::MapClient> costmap,
    const std::shared_ptr<map_server::MapClient> & local_costmap,
    map_server::VelocityFieldOptions velocity_field_options = {})
      : Node("nav_executor"), costmap_(std::move(costmap)),
        velocity_field_options_(velocity_field_options),
        tasks_(declare_parameter("goal_tolerance", 0.02),
          declare_parameter("retry_delay", 1.0),
          declare_parameter("route_monitor.global_replan_cooldown",
            declare_parameter("route_monitor.replan_cooldown", 0.5)),
          declare_parameter("max_planning_failures", 3),
          declare_parameter("route_monitor.mpc_collision_replan_delay", 0.25),
          declare_parameter("route_monitor.local_replan_cooldown", 0.12))
  {
    declare_parameter("log_enabled", true);
    planning_timeout_ = declare_parameter("planning_timeout", 5.0);
    const double tick_frequency = declare_parameter("tick_frequency", 50.0);
    if (!std::isfinite(planning_timeout_) || planning_timeout_ <= 0.0 ||
        !std::isfinite(tick_frequency) || tick_frequency <= 0.0 || tick_frequency > 1000.0)
    {
      throw std::invalid_argument("planning_timeout > 0 and 0 < tick_frequency <= 1000 required");
    }
    global_frame_ = costmap_->getGlobalFrameID();

    const auto qos = rclcpp::QoS(1).reliable().transient_local();
    path_pub_ = create_publisher<nav_msgs::msg::Path>("plan", qos);
    original_path_pub_ = create_publisher<nav_msgs::msg::Path>("plan_original", qos);
    smoothed_path_pub_ = create_publisher<nav_msgs::msg::Path>("plan_smoothed", qos);
    footprint_pub_ = create_publisher<visualization_msgs::msg::Marker>("/nav_executor/footprint", rclcpp::QoS(1).reliable());

    minimum_jerk_smoother::Config smoother_config;
    declare_parameter("path_smoother.enabled", true);
    smoother_config.timeout = declare_parameter("path_smoother.timeout", 0.3);
    smoother_config.control_spacing = declare_parameter("path_smoother.control_spacing", 0.4);
    smoother_config.corridor_range = declare_parameter("path_smoother.corridor_range", 1.0);
    smoother_config.max_speed = declare_parameter("path_smoother.max_speed", 3.0);
    smoother_config.max_acceleration = declare_parameter("path_smoother.max_acceleration", 4.5);
    smoother_config.max_lateral_acceleration =
      declare_parameter("path_smoother.max_lateral_acceleration", 3.0);
    smoother_config.connector_speed = declare_parameter("path_smoother.connector_speed", 1.4);
    smoother_config.collision_iterations =
      declare_parameter("path_smoother.collision_iterations", 6);
    smoother_config.topology_iterations = declare_parameter("path_smoother.topology_iterations", 3);
    smoother_config.time_scaling_iterations =
      declare_parameter("path_smoother.time_scaling_iterations", 2);
    smoother_config.velocity_field_alpha =
      declare_parameter("path_smoother.velocity_field_alpha", 1.35);
    smoother_config.velocity_field_epsilon =
      declare_parameter("path_smoother.velocity_field_epsilon", 0.15);
    smoother_config.dynamic_check_horizon_s =
      declare_parameter("path_smoother.dynamic_check_horizon_s", 1.5);
    smoother_config.velocity_field = velocity_field_options_;
    smoother_ = std::make_unique<minimum_jerk_smoother::Smoother>(smoother_config);
    goal_id_pub_ = create_publisher<std_msgs::msg::UInt64>("nav_executor/goal_id", qos);
    state_pub_ = create_publisher<std_msgs::msg::String>("nav_executor/state", qos);
    segment_pub_ = create_publisher<std_msgs::msg::String>("nav_executor/segment", qos);
    RouteMonitorConfig monitor_config;
    monitor_config.enabled = declare_parameter("route_monitor.enabled", true);
    monitor_config.deviation_distance = declare_parameter("route_monitor.deviation_distance", 0.5);
    monitor_config.deviation_duration = declare_parameter("route_monitor.deviation_duration", 1.0);
    monitor_config.stall_duration = declare_parameter("route_monitor.stall_duration", 3.0);
    monitor_config.minimum_command_speed =
      declare_parameter("route_monitor.minimum_command_speed", 0.1);
    monitor_config.minimum_progress = declare_parameter("route_monitor.minimum_progress", 0.1);
    monitor_config.maximum_sample_gap = declare_parameter("route_monitor.maximum_sample_gap", 0.25);
    monitor_config.path_blocked_enabled =
      declare_parameter("route_monitor.path_blocked.enabled", true);
    monitor_config.blocked_lookahead_distance =
      declare_parameter("route_monitor.path_blocked.lookahead_distance", 5.0);
    monitor_config.blocked_safety_margin =
      declare_parameter("route_monitor.path_blocked.safety_margin", 0.05);
    monitor_config.blocked_confirmations =
      declare_parameter("route_monitor.path_blocked.confirmations", 3);
    monitor_config.blocked_maximum_sample_gap =
      declare_parameter("route_monitor.path_blocked.maximum_sample_gap", 1.0);
    monitor_config.dynamic_avoidance_enabled =
      declare_parameter("route_monitor.path_blocked.dynamic_avoidance_enabled", true);
    monitor_config.dynamic_lookahead_distance =
      declare_parameter("route_monitor.path_blocked.dynamic_lookahead_distance", 5.5);
    monitor_config.dynamic_trigger_phi =
      declare_parameter("route_monitor.path_blocked.dynamic_trigger_phi", 0.30);
    monitor_config.ca_prediction_horizon_s =
      declare_parameter("route_monitor.path_blocked.ca_prediction_horizon_s", 1.5);
    monitor_config.velocity_field = velocity_field_options_;
    rolling_replan_min_distance_ =
      declare_parameter("route_monitor.path_blocked.rolling_replan_min_distance", 0.45);
    anchor_budget_s_ = declare_parameter("rolling_replan.anchor_budget_s", 0.07);
    max_anchor_pos_error_m_ = declare_parameter("rolling_replan.max_anchor_pos_error_m", 0.15);
    max_anchor_vel_error_mps_ = declare_parameter("rolling_replan.max_anchor_vel_error_mps", 0.40);
    max_snapshot_age_s_ = declare_parameter("rolling_replan.max_snapshot_age_s", 0.35);
    regional_options_.use_local_window = declare_parameter("rolling_replan.use_local_window", true);
    regional_options_.local_window_lookahead_m =
      declare_parameter("rolling_replan.local_window_lookahead_m", 8.0);
    regional_options_.local_window_margin_m =
      declare_parameter("rolling_replan.local_window_margin_m", 3.0);
    monitor_ = std::make_unique<RouteMonitor>(monitor_config);
    path_clearance_ = costmap_->settings().robot_radius;
    for (const auto & vertex : costmap_->getRobotFootprint()) {
      path_clearance_ = std::max(path_clearance_, std::hypot(vertex.x, vertex.y));
    }
    path_clearance_ += monitor_config.blocked_safety_margin;
    RCLCPP_DEBUG(get_logger(),
      "Path blocked monitor: lookahead=%.2fm confirmations=%d clearance=%.2fm",
      monitor_config.blocked_lookahead_distance,
      monitor_config.blocked_confirmations,
      path_clearance_);

    declare_parameter("stopped_velocity_tolerance", 0.05);
    double body_radius =
      std::max(costmap_->settings().robot_radius, local_costmap->settings().robot_radius);
    for (const auto & client : {costmap_, local_costmap}) {
      for (const auto & vertex : client->getRobotFootprint()) {
        body_radius = std::max(body_radius, std::hypot(vertex.x, vertex.y));
      }
    }
    ConnectorConfig connector_config;
    const bool connector_enabled = declare_parameter("connector_executor.enabled", true);
    connector_config.region_half_width = declare_parameter("connector_executor.region_half_width", 0.8);
    connector_config.entry_extension = declare_parameter("connector_executor.entry_extension", 1.0);
    connector_config.exit_extension = declare_parameter("connector_executor.exit_extension", 0.3);
    connector_config.exit_hysteresis = declare_parameter("connector_executor.exit_hysteresis", 0.05);
    connector_config.exit_debounce = declare_parameter("connector_executor.exit_debounce", 0.2);
    connector_config.pose_timeout = declare_parameter("connector_executor.pose_timeout", 0.5);
    connector_pose_timeout_ = connector_config.pose_timeout;

    // 初始化，后续角度发布交给 updateConnector
    if (connector_enabled) {
      align_pub_ = this->create_publisher<rm_interfaces::msg::GimbalRegionCmd>("/serial/gimbal_region_cmd", rclcpp::QoS(10).reliable());

      connector_ = std::make_unique<ConnectorExecutor>(
          connector_config,
          global_frame_,
          costmap_->getRobotFootprint());
    }
    // 恢复已承诺的通道接近过程并保留配置中的入口和出口
    connector_entry_clearance_ = body_radius + 0.25;
    smoothing_body_radius_ = std::max(body_radius, path_clearance_);

    // 规划器区域反馈仅在规划线程中处理
    planner_node_ = std::make_shared<rclcpp::Node>("topology_planner");
    const bool use_topology = planner_node_->declare_parameter("TopoPlanner.use_topology", true);
    const auto configured_yaml =
      planner_node_->declare_parameter("TopoPlanner.topology_yaml", std::string{});
    if (use_topology && configured_yaml.empty()) {
      throw std::invalid_argument("TopoPlanner.topology_yaml is required when topology is enabled");
    }
    if (use_topology) {
      auto yaml_path = std::filesystem::path(configured_yaml);
      if (yaml_path.is_relative()) {
        yaml_path = std::filesystem::path(
                      ament_index_cpp::get_package_share_directory("topology_global_planner")) /
                    "config" / yaml_path;
      }
      yaml_path = yaml_path.lexically_normal();
      if (!std::filesystem::is_regular_file(yaml_path)) {
        throw std::invalid_argument("找不到拓扑配置文件：" + yaml_path.string() +
                                    "（配置值为'" + configured_yaml + "')");
      }
      validateTopology(yaml_path.string());
      planner_node_->set_parameter(
        rclcpp::Parameter("TopoPlanner.topology_yaml", yaml_path.string()));
      RCLCPP_INFO(get_logger(), "拓扑配置文件：%s", yaml_path.c_str());
    }
    planner_ = std::make_unique<topology_global_planner::TopologyGlobalPlanner>();
    planner_node_->declare_parameter(
      "TopoPlanner.connector_entry_clearance", connector_entry_clearance_);
    planner_node_->set_parameter(
      rclcpp::Parameter("TopoPlanner.connector_entry_clearance", connector_entry_clearance_));
    planner_->initialize(planner_node_,
      costmap_->getTfBuffer(),
      &snapshot_,
      global_frame_,
      costmap_->getBaseFrameID(), "TopoPlanner", path_clearance_);
    planner_executor_.add_node(planner_node_);
    worker_ = std::make_unique<PathPlanner>(
      [this](const PlanningRequest & request, PathPlanner::CancelChecker cancelled) {
        geometry_msgs::msg::PoseStamped start;
        if (!costmap_->getRobotPose(start)) {
          throw PlanningException(
            PlanningFailure::TF_UNAVAILABLE, "无法取得机器人当前位置的坐标变换");
        }
        // 滚动热切轨使用未来锚点位置作为规划起点，消除 3 m/s 下的计算滞后。
        if (request.anchor) {
          start.header.frame_id = global_frame_;
          start.pose.position.x = request.anchor->pos.x();
          start.pose.position.y = request.anchor->pos.y();
          if (request.anchor->vel.squaredNorm() > 1e-4) {
            const double yaw = std::atan2(request.anchor->vel.y(), request.anchor->vel.x());
            start.pose.orientation.x = 0.0;
            start.pose.orientation.y = 0.0;
            start.pose.orientation.z = std::sin(0.5 * yaw);
            start.pose.orientation.w = std::cos(0.5 * yaw);
          }
        }
        const auto began = TaskManager::Clock::now();
        auto deadline = began + std::chrono::duration_cast<TaskManager::Clock::duration>(
          std::chrono::duration<double>(planning_timeout_));
        if (request.anchor && request.anchor->compute_deadline != TaskManager::Clock::time_point{}) {
          const auto anchor_hard_deadline =
            request.anchor->compute_deadline + std::chrono::milliseconds(20);
          deadline = std::min(deadline, anchor_hard_deadline);
        }
        // 所有拓扑分段共用同一快照，实时地图继续更新
        const auto captured = costmap_->currentView();
        if (!captured) {
          throw PlanningException(
            PlanningFailure::MAP_UNAVAILABLE, "全局地图不可用或已过期");
        }
        snapshot_ = *captured;
        if (snapshot_.geometry().width < 3 || snapshot_.geometry().height < 3) {
          throw PlanningException(
            PlanningFailure::MAP_UNAVAILABLE, "全局地图尚无可用数据");
        }
        // 分段搜索只读同一份快照。动态更新交给主线程在接收路径时有界时效复检，
        // 保留生产者变更、传感器失效、任务撤销及总超时的中断语义。
        auto timed_cancel = [this, cancelled, deadline]() {
          if (cancelled() || !rclcpp::ok()) {return true;}
          if (TaskManager::Clock::now() >= deadline) {
            throw PlanningException(
              PlanningFailure::TIMEOUT, "全局或局部规划超过允许时间");
          }
          const auto live = costmap_->currentView();
          if (!live) {
            throw PlanningException(
              PlanningFailure::MAP_UNAVAILABLE, "规划期间地图或传感器状态失效");
          }
          if (live->status().producer_id != snapshot_.status().producer_id) {
            throw PlanningException(
              PlanningFailure::MAP_UNAVAILABLE, "规划期间地图服务已重启");
          }
          return false;
        };

        topology_global_planner::TopologyPlan path;
        bool used_regional_l2 = false;
        bool used_local_window = false;
        if (request.scope == PlanningScope::REGIONAL_L2 && request.base_plan) {
          try {
            auto regional = planner_->planWithinRegion(
              *request.base_plan, request.base_segment_index, start, request.goal,
              request.regional_options, timed_cancel);
            path = std::move(regional.plan);
            used_regional_l2 = true;
            used_local_window = regional.used_local_window;
          } catch (const topology_global_planner::grid::StartBlocked &) {
            throw;
          } catch (const PlanningException & e) {
            if (e.failure == PlanningFailure::CANCELLED ||
                e.failure == PlanningFailure::TIMEOUT ||
                e.failure == PlanningFailure::MAP_UNAVAILABLE)
            {
              throw;
            }
            // L2 区域搜索无解时逐级升级至 L1 全局拓扑重选 Connector
            RCLCPP_INFO(get_logger(), "L2 区域重规划无解，升级 L1 全局拓扑：%s", e.what());
            path = planner_->plan(start, request.goal, request.active_connector, timed_cancel);
          } catch (const topology_global_planner::PlanningError & e) {
            if (e.kind == topology_global_planner::PlanningErrorKind::CANCELLED ||
                e.kind == topology_global_planner::PlanningErrorKind::MAP_UNAVAILABLE)
            {
              throw;
            }
            RCLCPP_INFO(get_logger(), "L2 区域重规划无解，升级 L1 全局拓扑：%s", e.what());
            path = planner_->plan(start, request.goal, request.active_connector, timed_cancel);
          } catch (const std::exception & e) {
            RCLCPP_INFO(get_logger(), "L2 区域重规划异常，升级 L1 全局拓扑：%s", e.what());
            path = planner_->plan(start, request.goal, request.active_connector, timed_cancel);
          }
        } else {
          path = planner_->plan(start, request.goal, request.active_connector, timed_cancel);
        }
        if (timed_cancel()) {
          throw PlanningException(PlanningFailure::CANCELLED, "规划任务已撤销");
        }

        PlanningResult output;
        output.parent_identity = request.parent_identity;
        output.map_producer = snapshot_.status().producer_id;
        output.map_version = snapshot_.version();
        output.dynamic_version = snapshot_.dynamicVersion();
        output.snapshot_stamp_s = snapshot_.status().stamp_s;
        output.used_regional_l2 = used_regional_l2;
        output.used_local_window = used_local_window;
        output.anchor = request.anchor;
        output.original_path = path.full_path;
        output.avoidance_side = detectAvoidanceSide(path.full_path, snapshot_);

        const double frontend_ms =
          std::chrono::duration<double, std::milli>(TaskManager::Clock::now() - began).count();
        RCLCPP_INFO(get_logger(),
          "%s搜索完成：路径版本=%lu，起点=(%.3f, %.3f)，目标=(%.3f, %.3f)，地图版本=%lu，耗时=%.2f毫秒",
          used_regional_l2 ? (used_local_window ? "L2局部窗口" : "L2区域") : "L1全局拓扑",
          request.identity.plan_generation, start.pose.position.x, start.pose.position.y,
          request.goal.pose.position.x, request.goal.pose.position.y, output.map_version,
          frontend_ms);

        if (!get_parameter("path_smoother.enabled").as_bool()) {
          if (!pathIsClear(path.full_path, snapshot_, path_clearance_)) {
            throw PlanningException(
              PlanningFailure::INVALID_PLAN_OUTPUT, "原始路径未通过地图快照的碰撞检查");
          }
          output.plan = std::move(path);
          output.compute_ms =
            std::chrono::duration<double, std::milli>(TaskManager::Clock::now() - began).count();
          if (timed_cancel()) {
            throw PlanningException(PlanningFailure::CANCELLED, "规划任务已撤销");
          }
          return output;
        }

        const auto smoothing_began = TaskManager::Clock::now();
        minimum_jerk_smoother::BoundaryState boundary;
        if (request.anchor) {
          boundary.use_init_vel = true;
          boundary.init_vel = request.anchor->vel;
          boundary.use_init_acc = true;
          boundary.init_acc = request.anchor->acc;
        }
        boundary.fix_end_vel = true;
        boundary.end_vel.setZero();
        boundary.locked_avoidance_side = request.locked_avoidance_side;

        auto result = smoother_->smooth(
          path,
          snapshot_,
          smoothing_body_radius_,
          [this, &path](const auto & candidate) {
            return planner_->validateSmoothedPlan(path, candidate);
          },
          timed_cancel,
          boundary);
        if (!result.smoothed) {
          RCLCPP_WARN(get_logger(),
            "路径平滑未成功，已回退到原始路径：目标编号=%lu，路径版本=%lu，分类=%s，原因=%s",
            request.identity.goal_id, request.identity.plan_generation,
            minimum_jerk_smoother::failureName(result.failure), result.reason.c_str());
        }
        if (!pathIsClear(result.plan.full_path, snapshot_, path_clearance_)) {
          throw PlanningException(
            PlanningFailure::INVALID_PLAN_OUTPUT, "平滑路径或回退路径未通过地图快照的碰撞复检");
        }
        if (result.smoothed && result.has_timed_trajectory) {
          const int64_t t_start_ns = request.anchor
            ? request.anchor->anchor_ros_ns
            : get_clock()->now().nanoseconds();
          output.timed_trajectory = std::make_shared<minco_controller::TimedTrajectory>(
            global_frame_, t_start_ns, result.segment_durations, result.poly_coeffs);
          output.avoidance_side = detectAvoidanceSide(result.plan.full_path, snapshot_);
        }
        output.compute_ms =
          std::chrono::duration<double, std::milli>(TaskManager::Clock::now() - began).count();
        RCLCPP_INFO(get_logger(),
          "L3轨迹优化：目标=%lu，版本=%lu，平滑=%s，TimedTraj=%s，总时长=%.2fs，平滑耗时=%.2fms，端到端=%.2fms",
          request.identity.goal_id, request.identity.plan_generation,
          result.smoothed ? "是" : "否",
          output.timed_trajectory ? "是" : "否",
          output.timed_trajectory ? output.timed_trajectory->duration() : 0.0,
          std::chrono::duration<double, std::milli>(TaskManager::Clock::now() - smoothing_began).count(),
          output.compute_ms);
        output.plan = std::move(result.plan);
        if (timed_cancel()) {
          throw PlanningException(PlanningFailure::CANCELLED, "规划任务已撤销");
        }
        return output;
      },
      [this]() {
        if (!rclcpp::ok()) {
          return;
        }
        try {
          planner_executor_.spin_some();
          ready_ = costmap_->isCurrent();
        } catch (const std::exception & exception) {
          ready_ = false;
          RCLCPP_ERROR_THROTTLE(get_logger(),
            *get_clock(),
            2000,
            "规划器回调或地图激活失败：%s",
            exception.what());
        }
      });

    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "goal_pose", rclcpp::QoS(10), [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
        geometry_msgs::msg::PoseStamped goal;

        // 验证目标是否合法
        try {
          goal = *msg;

          if (goal.header.frame_id.empty()) {
            throw std::invalid_argument("目标未指定坐标系");
          }

          const auto & p = goal.pose.position;
          const auto & q = goal.pose.orientation;

          const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));

          if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
              !std::isfinite(norm) || norm < 1e-6)
          {
            throw std::invalid_argument("目标位置或朝向数据无效");
          }

          // 规范化四元数
          goal.pose.orientation.x /= norm;
          goal.pose.orientation.y /= norm;
          goal.pose.orientation.z /= norm;
          goal.pose.orientation.w /= norm;

          // 转换到全局坐标系
          if (goal.header.frame_id != global_frame_) {
            goal =
              costmap_->getTfBuffer()->transform(goal, global_frame_, tf2::durationFromSec(0.1));
          }

        } catch (const std::exception & exception) {

          // 无效目标只报错，不取消正在执行的任务
          RCLCPP_WARN(get_logger(), "目标被拒绝，原因：%s", exception.what());

          return;
        }

        // 判断目标是否发生变化
        if (emergency_latched_) {
          RCLCPP_WARN(get_logger(),
            "目标被拒绝：急停尚未解除，请先解除急停再发送目标");
          return;
        }
        if (!tasks_.setGoal(goal)) {
          // 重复目标保持当前执行路径
          return;
        }

        // 收到新目标后停止原执行器
        if (executor_) {
          executor_->stop("New goal");
        }

        // 使旧规划结果失效并开始新任务
        worker_->invalidate(tasks_.generation());
        publishTask();
      });

    cancel_srv_ = create_service<std_srvs::srv::Trigger>("nav_executor/cancel",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        tasks_.cancel();
        if (executor_) {
          executor_->stop("Task cancelled");
        }
        worker_->invalidate(tasks_.generation());
        publishTask();
        response->success = true;
        response->message = "Task cancelled";
      });
    
    replan_srv_ = create_service<std_srvs::srv::Trigger>("nav_executor/replan",
    [this](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
      // 外部显式重规划（含决策树 TERMINAL_FAILED 后重试）开启新一轮规划与脱困预算。
      response->success = tasks_.replan(true);
      response->message = response->success ? "Replan requested" : "No active goal";
      if (response->success) {
        if (executor_) {
          executor_->stop("Replan requested");
        }
        worker_->invalidate(tasks_.generation());
        publishTask();
      }
    });
  
    emergency_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    
    emergency_srv_ = create_service<std_srvs::srv::Trigger>(
      "nav_executor/emergency_stop",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        std::lock_guard<std::mutex> lock(emergency_mutex_);
        emergency_latched_ = true;
        if (executor_) {
          executor_->emergencyStop();
        }
        emergency_stop_requested_ = true;
        response->success = true;
        response->message = "Emergency stop latched; zero command published";
      },
      rclcpp::ServicesQoS(),
      emergency_group_);
    
      reset_emergency_srv_ = create_service<std_srvs::srv::Trigger>("nav_executor/reset_emergency_stop",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
          std_srvs::srv::Trigger::Response::SharedPtr response) {
          std::lock_guard<std::mutex> lock(emergency_mutex_);
          cancelForEmergency();
          if (executor_) {
            executor_->clearEmergencyStop();
          }
          emergency_latched_ = false;
          response->success = true;
          response->message = "Emergency stop cleared; task cancelled, submit a new goal";
        });

    tick_ = create_wall_timer(std::chrono::duration<double>(1.0 / tick_frequency), [this, local_costmap]() 
    {
      publishFootprint();

      const auto now = TaskManager::Clock::now();
      
      if (emergency_stop_requested_.exchange(false)) {
        cancelForEmergency();
      }
      
      geometry_msgs::msg::PoseStamped pose;
      const bool pose_available = costmap_->getRobotPose(pose);
     
      updateConnector(pose_available ? &pose : nullptr, now);
      checkPathBlocked(now, pose_available ? &pose : nullptr);
      
      if (auto result = worker_->takeResult()) {
        const bool rolling_result = tasks_.isRollingResult(result->identity);
        if (rolling_result) {
          auto original_path = std::move(result->original_path);
          auto timed_traj = result->timed_trajectory;
          const int avoid_side = result->avoidance_side;
          const double compute_ms = result->compute_ms;
          const std::string region_id =
            !result->plan.segments.empty() ? result->plan.segments.front().region_id : "";

          if (result->error.empty() && !result->plan.full_path.poses.empty()) {
            auto validation = validatePlannedPath(*result);
            if (validation.failure != PlanningFailure::NONE) {
              recordRollingRejection(validation.reject_tag);
              result->failure = validation.failure;
              result->error = std::move(validation.detail);
              result->plan.full_path.poses.clear();
            }
          }
          const auto failure_kind = result->failure;
          if (result->error.empty() && !result->plan.full_path.poses.empty() &&
              result->anchor && executor_ && tasks_.state() == TaskState::PATH_READY)
          {
            // Stage 3：缓存候选等待 ROS 时钟到达 t_anchor 后在 50 Hz 控制循环内原子生效，严禁抢跑。
            StagedRollingCandidate staged;
            staged.identity = result->identity;
            staged.parent_identity = result->parent_identity;
            staged.path = result->plan.full_path;
            staged.connector_ranges = computeConnectorRanges(result->plan);
            staged.timed_trajectory = timed_traj;
            staged.anchor = *result->anchor;
            staged.near_validation_horizon_m = computeNearValidationHorizon();
            staged.path_clearance_m = path_clearance_;
            staged.on_resolved =
              [this, original_path = std::move(original_path), avoid_side, region_id, compute_ms](
                PlanIdentity id, bool accepted, const std::string & reject_reason) {
                const auto commit_now = TaskManager::Clock::now();
                if (accepted) {
                  if (tasks_.commitStagedRolling(id, commit_now)) {
                    ++rolling_stats_.accepted;
                    tasks_.updateAvoidanceSide(avoid_side, region_id, commit_now);
                    monitor_->reset();
                    original_path_pub_->publish(original_path);
                    smoothed_path_pub_->publish(tasks_.plan().full_path);
                    publishTask();
                    RCLCPP_INFO(get_logger(),
                      "热切轨提交统计：accepted=%lu, compute=%.1fms (rej: stale=%lu prod=%lu parent=%lu anchor=%lu coll=%lu timeout=%lu)",
                      rolling_stats_.accepted, compute_ms,
                      rolling_stats_.map_stale, rolling_stats_.producer, rolling_stats_.parent,
                      rolling_stats_.anchor_err, rolling_stats_.collision, rolling_stats_.timeout);
                  }
                } else {
                  tasks_.rejectStagedRolling(id);
                  recordRollingRejection(reject_reason);
                }
              };
            if (tasks_.stageRolling(std::move(*result))) {
              if (!executor_->stageRollingCandidate(std::move(staged))) {
                tasks_.rejectStagedRolling(staged.identity);
              }
            }
          } else if (tasks_.acceptRolling(std::move(*result), now)) {
            ++rolling_stats_.accepted;
            tasks_.updateAvoidanceSide(avoid_side, region_id, now);
            original_path_pub_->publish(original_path);
            smoothed_path_pub_->publish(tasks_.plan().full_path);
            if (executor_ && tasks_.state() == TaskState::PATH_READY) {
              dispatchPath(true, timed_traj);
            }
            publishTask();
          } else {
            if (failure_kind == PlanningFailure::TIMEOUT) {
              recordRollingRejection("timeout");
            }
            if (failure_kind == PlanningFailure::START_BLOCKED &&
                get_parameter("recovery.enabled").as_bool())
            {
              RCLCPP_WARN(get_logger(), "行进间动态重规划发现起点受阻，转入 Recovery");
              requestRecovery(tasks_.identity());
            }
          }
        } else {
        const bool current_result = result->identity == tasks_.identity();
        auto original_path = std::move(result->original_path);
        auto timed_traj = result->timed_trajectory;
        if (current_result && result->error.empty() && !result->plan.full_path.poses.empty()) {
          auto validation = validatePlannedPath(*result);
          if (validation.failure != PlanningFailure::NONE) {
            result->failure = validation.failure;
            result->error = std::move(validation.detail);
            result->plan.full_path.poses.clear();
          }
        }
        // 起点净空不足也可能没有实际轮廓接触；用明确错误类型和位置确认，不匹配日志字符串。
        const bool skip_recovery_probe =
          result->failure == PlanningFailure::CANCELLED ||
          result->failure == PlanningFailure::MAP_UNAVAILABLE;
        if (current_result && !skip_recovery_probe &&
          (!result->error.empty() || result->plan.full_path.poses.empty()) &&
          get_parameter("recovery.enabled").as_bool())
        {
          try {
            const auto grid = local_costmap->view();
            geometry_msgs::msg::PoseStamped start;

            if (local_costmap->isCurrent(*grid) && local_costmap->getRobotPose(start)) {
              const auto footprint = local_costmap->footprintInBaseFrame(start.header.stamp);
              const minco_controller::TrajectorySafety safety(*grid, footprint, get_parameter("MPC.collision_margin").as_double());
              
              minco_controller::State observed;
              observed.x = start.pose.position.x;
              observed.y = start.pose.position.y;
              observed.yaw = tf2::getYaw(start.pose.orientation);
              
              const int contacts = safety.collisionCellCount(observed);
              const bool start_blocked = result->blocked_start &&
                result->blocked_start->header.frame_id == start.header.frame_id &&
                std::hypot(result->blocked_start->pose.position.x - observed.x,
                  result->blocked_start->pose.position.y - observed.y) <= grid->geometry().resolution;
              
              if (contacts >= 0 && (contacts > 0 || start_blocked)) {
                result->recovery_start = start;
                RCLCPP_WARN(get_logger(),
                  "规划起点受阻，启动 Recovery 停车确认：全局起点净空不足=%s，实际轮廓接触栅格=%d",
                  start_blocked ? "是" : "否", contacts);
              } else if (result->failure != PlanningFailure::MAP_CHANGED_TRANSIENT) {
                RCLCPP_WARN(get_logger(),
                  "规划失败未触发 Recovery：分类=%s，实际接触=%d，起点阻塞位置匹配=%s",
                  TaskManager::planningFailureName(result->failure),
                  contacts, start_blocked ? "是" : "否");
              }

            }
          } catch (const std::exception & error) {
            RCLCPP_WARN(get_logger(), "无法确认起点碰撞，保持规划失败处理：%s", error.what());
          }
        }

        if (tasks_.accept(std::move(*result), now)) {
          if (current_result && tasks_.state() == TaskState::PATH_READY) {
            original_path_pub_->publish(original_path);
            smoothed_path_pub_->publish(tasks_.plan().full_path);
          }
          if (tasks_.state() == TaskState::FAILED || tasks_.state() == TaskState::TERMINAL_FAILED) {
            RCLCPP_WARN(get_logger(), "规划失败：状态=%s，分类=%s，原因=%s",
              TaskManager::stateName(tasks_.state()),
              TaskManager::planningFailureName(tasks_.lastPlanningFailure()),
              tasks_.error().c_str());
          }
          if (executor_ && tasks_.state() == TaskState::PATH_READY) {
            dispatchPath(false, timed_traj);
          }
          publishTask();
        }
        }
      }

      // 单飞合并待请求处理：当在途与待生效滚动候选均已清空时，重新触发被合并的最新避障请求。
      if (!tasks_.isRollingReplanPending() && tasks_.state() == TaskState::PATH_READY) {
        if (auto coalesced = tasks_.takeCoalescedRollingEvent()) {
          if (coalesced->identity == tasks_.identity()) {
            handleReplanEvent(*coalesced, now);
          }
        }
      }
      if (tasks_.state() == TaskState::WAITING_FOR_MAP && !costmap_->isCurrent()) {
        const auto view = costmap_->view();
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
          "等待有效地图：静态/派生层就绪=%s，当前版本=%lu，心跳版本=%lu，动态版本=%lu，"
          "点云健康=%u，等待版本配对=%s",
          view->ready() ? "是" : "否", view->version(), view->status().derived_version,
          view->status().dynamic_version, static_cast<unsigned>(view->status().health.cloud),
          costmap_->isUpdating() ? "是" : "否");
      }
      // 静态地图常早于定位就绪；尚无机器人 TF 时保留目标等待，不消耗规划重试。
      const bool planning_ready = ready_.load() && pose_available && costmap_->isCurrent();
      // 起点碰撞或脱困后原目标仍规划不通，输入就绪后进入 Escape。
      if (tasks_.state() == TaskState::RECOVERY_PENDING && planning_ready) {
        RCLCPP_WARN(get_logger(), "规划受阻，尝试 Recovery：%s", tasks_.error().c_str());
        requestRecovery(tasks_.identity());
      }

      const auto state_before_request = tasks_.state();

      if (auto request = tasks_.nextRequest(planning_ready, now, pose, connector_entry_clearance_)) {
        worker_->submit(std::move(*request));
        publishTask();
      } else if (tasks_.state() != state_before_request) {
        publishTask();
      }
      if (tasks_.state() == TaskState::WAITING_FOR_MAP && costmap_->isCurrent() && !pose_available) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
          "目标已保留，等待机器人定位 TF 就绪；尚未开始规划或运动");
      }
    });
    publishTask();
  }

  void initializeExecutor(const std::shared_ptr<map_server::MapClient> & local_costmap)
  {
    executor_ = std::make_unique<PathExecutor>(
      shared_from_this(),
      local_costmap,
      [this]() {
        // 控制线程直接查询当前视图，不能使用规划线程滞后一周期的缓存状态。
        return costmap_->isCurrent();
      },
      
      [this](PlanIdentity identity, const std::string & error, ExecutionFailure kind) {
        if (kind == ExecutionFailure::MPC_PREDICTION_COLLISION) {
          RCLCPP_WARN(get_logger(), "MPC 预测碰撞，触发全局重规划：%s", error.c_str());

          ReplanEvent event;
          event.identity = identity;
          event.reason = ReplanReason::MPC_PREDICTED_COLLISION;

          handleReplanEvent(event, TaskManager::Clock::now());
          return;
        }

        if (kind == ExecutionFailure::MAP_CHANGED) {
          if (tasks_.executionFailed(identity, error, TaskManager::Clock::now())) {
            worker_->invalidate(tasks_.generation());
            publishTask();
          }
          return;
        }

        if ((kind == ExecutionFailure::CONTROLLER_INFEASIBLE ||
             kind == ExecutionFailure::CONNECTOR_TRAVERSAL_INTERRUPTED) && requestRecovery(identity)) {
            return;
        }

        if (tasks_.terminalFailure(identity, error)) {
          worker_->invalidate(tasks_.generation());
          publishTask();
        }
      },
      [this](PlanIdentity identity) {
        if (tasks_.executionSucceeded(identity)) {
          monitor_->reset();
          publishTask();
        }
      },
      [this](PlanIdentity identity) {
        return tasks_.isPlanConfirmed(identity) || tasks_.recoveryConfirmed(identity);
      },
      [this](PlanIdentity identity, const geometry_msgs::msg::PoseStamped & pose) {
        const bool changed = tasks_.observeProgress(identity, pose, connector_entry_clearance_);
        if (tasks_.confirmRecoveryProgress(TaskManager::Clock::now(),
          get_parameter("recovery.cooldown").as_double(),
          get_parameter("route_monitor.minimum_progress").as_double()))
        {
          RCLCPP_INFO(get_logger(), "原目标导航已恢复持续前进，Recovery 连续尝试计数清零");
        }
        if (changed) {publishTask();}
      },
      [this](PlanIdentity identity,
        const geometry_msgs::msg::PoseStamped & pose,
        const geometry_msgs::msg::Twist & command) {
        if (!tasks_.isPlanConfirmed(identity)) {
          return;
        }
        const auto now = TaskManager::Clock::now();
        const auto event = monitor_->observe(tasks_.plan().full_path, identity, pose, command, now);
        if (event) {
          handleReplanEvent(*event, now);
        }
      },
      [this](PlanIdentity identity, bool success, const std::string & reason) {
        if (tasks_.finishRecovery(identity, success, reason, TaskManager::Clock::now()))
        {
          monitor_->reset();
          worker_->invalidate(tasks_.generation());
          if (success) {
            // 机构区域退出只影响低头指令，任务仍继续同一目标，等待新路径接管。
            RCLCPP_INFO(get_logger(), "Recovery 已停稳，保留目标编号=%lu，重新规划并继续导航",
              static_cast<unsigned long>(tasks_.identity().goal_id));
          }
          publishTask();
        }
      });
    executor_->setVelocityFieldOptions(velocity_field_options_);
  }

  ~NavExecutor() override
  {
    tick_.reset();
    executor_.reset();
    worker_.reset();
    planner_executor_.remove_node(planner_node_);
    planner_.reset();
  }

private:
  struct PathValidationResult
  {
    PlanningFailure failure{PlanningFailure::NONE};
    std::string detail;
    std::string reject_tag;
  };

  struct RollingStats
  {
    uint64_t accepted{0};
    uint64_t map_stale{0};
    uint64_t producer{0};
    uint64_t parent{0};
    uint64_t anchor_err{0};
    uint64_t collision{0};
    uint64_t timeout{0};
  };

  void recordRollingRejection(const std::string & tag)
  {
    if (tag == "map_stale") {++rolling_stats_.map_stale;}
    else if (tag == "producer") {++rolling_stats_.producer;}
    else if (tag == "parent") {++rolling_stats_.parent;}
    else if (tag == "anchor_err") {++rolling_stats_.anchor_err;}
    else if (tag == "collision") {++rolling_stats_.collision;}
    else if (tag == "timeout") {++rolling_stats_.timeout;}
  }

  static int detectAvoidanceSide(
    const nav_msgs::msg::Path & path, const map_server::MapView & grid)
  {
    const auto dyn = grid.dynamicObstacles();
    if (!dyn || dyn->tracks.empty() || path.poses.size() < 2) {
      return 0;
    }
    const Eigen::Vector2d start(
      path.poses.front().pose.position.x, path.poses.front().pose.position.y);
    const map_server::TrackedObstacle * nearest = nullptr;
    double best_d2 = 64.0;
    for (const auto & tr : dyn->tracks) {
      if (tr.state != map_server::TrackState::MOVING) {continue;}
      const double d2 = (tr.position - start).squaredNorm();
      if (d2 < best_d2 && d2 > 0.04) {
        best_d2 = d2;
        nearest = &tr;
      }
    }
    if (!nearest) {return 0;}
    const Eigen::Vector2d to_obs = (nearest->position - start).normalized();
    const Eigen::Vector2d left_n(-to_obs.y(), to_obs.x());
    double min_d2 = std::numeric_limits<double>::infinity();
    double signed_lat = 0.0;
    for (const auto & pose : path.poses) {
      const Eigen::Vector2d p(pose.pose.position.x, pose.pose.position.y);
      const double d2 = (p - nearest->position).squaredNorm();
      if (d2 < min_d2) {
        min_d2 = d2;
        signed_lat = (p - nearest->position).dot(left_n);
      }
    }
    if (std::abs(signed_lat) < 0.15) {return 0;}
    return (signed_lat > 0.0) ? -1 : 1;
  }

  double computeNearValidationHorizon() const
  {
    const double v = executor_ ? executor_->measuredSpeed() : 0.0;
    const double decel = executor_ ? std::max(0.5, executor_->normalBrakingDeceleration()) : 4.5;
    const double delay = executor_ ? executor_->controlDelay() : 0.05;
    const double brake_dist = v * (anchor_budget_s_ + delay) + 0.5 * v * v / decel;
    return std::max(4.0, brake_dist + 2.5);
  }

  static std::vector<std::pair<double, double>> computeConnectorRanges(
    const topology_global_planner::TopologyPlan & plan)
  {
    std::vector<std::pair<double, double>> connector_ranges;
    double distance = 0.0;
    for (const auto & segment : plan.segments) {
      const double start_distance = distance;
      for (size_t i = 1; i < segment.path.poses.size(); ++i) {
        const auto & a = segment.path.poses[i - 1].pose.position;
        const auto & b = segment.path.poses[i].pose.position;
        distance += std::hypot(b.x - a.x, b.y - a.y);
      }
      if (segment.type == topology_global_planner::SegmentType::CONNECTOR) {
        connector_ranges.emplace_back(start_distance - 1.0, distance + 0.1);
      }
    }
    return connector_ranges;
  }

  // 有界时效原子验证：废除复检期间 dynamicVersion 绝对静止要求，改为在最新不可变快照上
  // 校验 producer/年龄/近端强安全（含制动包络与 CA-KF 时空碰撞）+ 远端静态安全。
  PathValidationResult validatePlannedPath(const PlanningResult & result) const
  {
    const auto & path = result.plan.full_path;
    if (path.header.frame_id != global_frame_) {
      return {PlanningFailure::INVALID_PLAN_OUTPUT, "规划结果坐标系不匹配", "parent"};
    }
    const auto grid = costmap_->currentView();
    if (!grid || grid->status().producer_id != result.map_producer) {
      return {PlanningFailure::MAP_UNAVAILABLE, "接收路径时地图失效或地图服务已重启", "producer"};
    }
    const double ros_now = get_clock()->now().seconds();
    if (result.snapshot_stamp_s > 0.0 && ros_now > result.snapshot_stamp_s &&
        (ros_now - result.snapshot_stamp_s) > max_snapshot_age_s_)
    {
      return {
        PlanningFailure::MAP_CHANGED_TRANSIENT,
        "规划所用地图快照已超龄：" + std::to_string(ros_now - result.snapshot_stamp_s) + "s",
        "map_stale"};
    }

    const double near_horizon = computeNearValidationHorizon();
    if (findPathObstacle(path, *grid, path_clearance_, 0.0, near_horizon).has_value()) {
      return {
        PlanningFailure::MAP_CHANGED_TRANSIENT,
        "最新快照近端（含制动包络）阻塞规划路径，规划版本=" + std::to_string(result.map_version) +
          "，复检动态版本=" + std::to_string(grid->dynamicVersion()),
        "collision"};
    }
    if (!pathIsClearStatic(path, *grid, path_clearance_, near_horizon)) {
      return {
        PlanningFailure::MAP_CHANGED_TRANSIENT,
        "最新快照远端静态地图阻塞规划路径",
        "collision"};
    }
    if (result.timed_trajectory && result.timed_trajectory->valid()) {
      const auto dyn = grid->dynamicObstacles();
      if (dyn && !dyn->tracks.empty()) {
        const auto & traj = *result.timed_trajectory;
        const double horizon = std::min(1.5, traj.duration());
        constexpr double kDt = 0.05;
        const int steps = std::max(1, static_cast<int>(std::ceil(horizon / kDt)));
        for (int k = 0; k <= steps; ++k) {
          const double t = horizon * static_cast<double>(k) / static_cast<double>(steps);
          const Eigen::Vector2d p = traj.sampleLocal(t).pos;
          for (const auto & tr : dyn->tracks) {
            if (tr.state != map_server::TrackState::MOVING) {continue;}
            const double req = path_clearance_ + tr.predictRadius(t);
            if ((p - tr.predictPosition(t)).squaredNorm() <= req * req) {
              return {
                PlanningFailure::MAP_CHANGED_TRANSIENT,
                "最新快照动态预测与 TimedTrajectory 存在时空碰撞",
                "collision"};
            }
          }
        }
      }
    }
    return {};
  }

  void cancelForEmergency()
  {
    emergency_stop_requested_ = false;
    if (executor_) {
      executor_->stop("Emergency stop");
    }
    tasks_.cancel();
    worker_->invalidate(tasks_.generation());
    publishTask();
  }

  void publishFootprint()
  {
    if (!footprint_pub_) {
      return;
    }

    try {
      // 获取与 MPC 碰撞检测一致的车体轮廓
      const auto footprint = costmap_->footprintInBaseFrame();

      if (footprint.size() < 3) {
        return;
      }

      visualization_msgs::msg::Marker marker;

      // Footprint 已经转换到机器人控制基坐标系
      marker.header.frame_id = costmap_->getBaseFrameID();
      marker.header.stamp = now();

      marker.ns = "robot_footprint";
      marker.id = 0;
      marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
      marker.action = visualization_msgs::msg::Marker::ADD;

      marker.pose.orientation.w = 1.0;

      // 轮廓线宽：2 cm
      marker.scale.x = 0.02;

      // 绿色轮廓
      marker.color.r = 0.0;
      marker.color.g = 1.0;
      marker.color.b = 0.4;
      marker.color.a = 1.0;

      // 使用 TF 更新轮廓在地图中的位置
      marker.frame_locked = true;

      // 将 Footprint 顶点加入 Marker
      marker.points = footprint;

      // LINE_STRIP 需要手动闭合多边形
      marker.points.push_back(footprint.front());

      marker.lifetime = rclcpp::Duration::from_seconds(0.25);   // 避免停止发布后保留过期轮廓

      footprint_pub_->publish(marker);
    }

    catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Footprint 可视化失败：%s", e.what());
    }
  }


  void dispatchPath(
    bool seamless = false,
    const std::shared_ptr<const minco_controller::TimedTrajectory> & timed_trajectory = nullptr)
  {
    if (!executor_ || tasks_.state() != TaskState::PATH_READY) {
      return;
    }

    monitor_->reset();

    if (timed_trajectory && timed_trajectory->valid()) {
      // 非锚点首次起步时，将 t_start_ros_ns 对齐到实际开始执行的 ROS 时刻。
      std::shared_ptr<const minco_controller::TimedTrajectory> active_traj = timed_trajectory;
      if (!seamless) {
        active_traj = std::make_shared<minco_controller::TimedTrajectory>(
          timed_trajectory->frameId(),
          get_clock()->now().nanoseconds(),
          timed_trajectory->segmentDurations(),
          timed_trajectory->polyCoeffs());
      }
      executor_->acceptTimedTrajectory(
        tasks_.plan().full_path,
        std::move(active_traj),
        tasks_.identity(),
        seamless);
      return;
    }

    const auto connector_ranges = computeConnectorRanges(tasks_.plan());
    executor_->acceptPath(
      tasks_.plan().full_path,
      tasks_.identity(),
      connector_ranges,
      seamless);
  }


  bool requestRecovery(PlanIdentity identity)
  {
    if (!executor_ ||
      (!tasks_.isPlanConfirmed(identity) && tasks_.state() != TaskState::RECOVERY_PENDING) ||
      !get_parameter("recovery.enabled").as_bool()) {return false;}
    if (!tasks_.beginRecovery(identity, TaskManager::Clock::now(),
      static_cast<int>(get_parameter("recovery.max_attempts").as_int())))
    {
      executor_->stop("Recovery 连续尝试次数耗尽");
      publishTask();
      return false;
    }
    worker_->invalidate(tasks_.generation());
    monitor_->reset();
    if (!executor_->startRecovery(tasks_.recoveryRoute(), identity, tasks_.recoveryAttempts() == 1)) {
      tasks_.finishRecovery(identity, false, "Recovery 无法启动或总距离耗尽",
        TaskManager::Clock::now());
      publishTask();
      return false;
    }
    RCLCPP_WARN(get_logger(), "进入 Recovery：目标=%lu，路径=%lu，本轮连续尝试=%u",
      identity.goal_id, identity.plan_generation, tasks_.recoveryAttempts());
    publishTask();
    return true;
  }

  void handleReplanEvent(const ReplanEvent & event, TaskManager::Clock::time_point now)
  {
    // 仅真正停滞时直接进 Recovery；前方 PATH_BLOCKED / DYNAMIC_AVOIDANCE 优先规划绕行，
    // 若起点确实被堵死则由重规划结果的 START_BLOCKED / 轮廓接触自动兜底进 Recovery。
    if (event.reason == ReplanReason::EXECUTION_STALLED &&
      requestRecovery(event.identity)) {return;}

    // 取消 DYNAMIC_AVOIDANCE 对距离阈值的豁免：静态与动态统一检查“旧轨能否安全运行至 t_anchor 且保留制动余量”。
    const double v_cur = executor_ ? executor_->measuredSpeed() : 0.0;
    const double decel = executor_ ? std::max(0.5, executor_->normalBrakingDeceleration()) : 4.5;
    const double delay = executor_ ? executor_->controlDelay() : 0.05;
    const double safe_rolling_dist = std::max(
      rolling_replan_min_distance_,
      v_cur * (anchor_budget_s_ + delay) + 0.5 * v_cur * v_cur / decel);

    const bool can_try_rolling =
      (event.reason == ReplanReason::DYNAMIC_AVOIDANCE ||
       event.reason == ReplanReason::PATH_BLOCKED) &&
      event.path_distance > safe_rolling_dist;

    if (can_try_rolling && executor_) {
      auto anchor = executor_->computeReplanAnchor(
        event.identity, anchor_budget_s_, max_anchor_pos_error_m_, max_anchor_vel_error_mps_);
      if (anchor) {
        if (auto request = tasks_.beginRollingReplan(event, now, anchor, regional_options_)) {
          RCLCPP_INFO(get_logger(),
            "触发%s锚点热重规划：原因=%s，前方距离=%.2f米(安全阈%.2f)，目标=%lu，新版本=%lu",
            request->scope == PlanningScope::REGIONAL_L2 ? "L2区域" : "L1全局",
            TaskManager::reasonName(event.reason),
            event.path_distance,
            safe_rolling_dist,
            static_cast<unsigned long>(request->identity.goal_id),
            static_cast<unsigned long>(request->identity.plan_generation));
          worker_->submit(std::move(*request));
        }
        return;
      }
    }

    if (!tasks_.routeInvalid(event, now)) {
      return;
    }
    executor_->stop(TaskManager::reasonName(event.reason));
    worker_->invalidate(tasks_.generation());
    publishTask();
  }

  void checkPathBlocked(
    TaskManager::Clock::time_point now, const geometry_msgs::msg::PoseStamped * pose)
  {
    if (!executor_ || tasks_.state() != TaskState::PATH_READY ||
        executor_->state() != ExecutionState::RUNNING)
    {
      monitor_->resetBlocked();
      return;
    }

    if (!pose) {
      monitor_->resetBlocked();
      return;
    }

    std::optional<ReplanEvent> event;
    try {
      const auto grid = costmap_->view();
      if (!costmap_->isCurrent(*grid)) {
        monitor_->resetBlocked();
        return;
      }
      event = monitor_->observeBlocked(tasks_.plan().full_path,
        tasks_.identity(),
        *pose,
        *grid,
        static_cast<int64_t>(grid->status().stamp_s * 1e9),
        costmap_->footprintInBaseFrame(pose->header.stamp),
        now,
        executor_->activeTimedTrajectory(),
        get_clock()->now().nanoseconds(),
        std::max(1.0, executor_->measuredSpeed()));
    } catch (const std::exception & error) {
      executor_->stop(error.what());
      tasks_.terminalFailure(tasks_.identity(), error.what());
      publishTask();
      return;
    }
    if (event) {
      handleReplanEvent(*event, now);
    }
  }


  void updateConnector(
    const geometry_msgs::msg::PoseStamped * pose, 
    TaskManager::Clock::time_point now)
  {
    if (!connector_) {
      return;
    }
    
    if (emergency_latched_) {
      // Cancel spin without requesting a connector yaw.
      connector_enter_time_ = -1.0;
      rm_interfaces::msg::GimbalRegionCmd stop;
      stop.chassis_mode = 1;
      stop.pass_special_region = 0;
      stop.pass_region_angle = 0.0;
      align_pub_->publish(stop);
      return;
    }

    if (pose == nullptr) {
      connector_->localizationLost();
      return;
    }

    float angle = 0.0;
    int state = connector_->observePose(*costmap_->getTfBuffer(), now, angle);

    if (state == -1) {
      return;
    }
    
    if (state == 1) {
      double current_time = this->now().seconds();

      // 小于0第一次进入，记录进入时间小于0第一次进入，记录进入时间
      if(connector_enter_time_ < 0.0) {
        connector_enter_time_ = current_time;
      }
      
      rm_interfaces::msg::GimbalRegionCmd msg;
      
      if (current_time < connector_enter_time_ + 0.5) {
        msg.chassis_mode = 1;
        msg.pass_special_region = 1;
        msg.pass_region_angle = 500.0;
      } else {
        msg.chassis_mode = 1;
        msg.pass_special_region = 1;
        msg.pass_region_angle = angle;
      }

      align_pub_->publish(msg);

      // RCLCPP_INFO(get_logger(), "通道对齐角度：%.2f°", angle.value());

    } else {
      connector_enter_time_ = -1.0;
      
      rm_interfaces::msg::GimbalRegionCmd msg;
      msg.chassis_mode = 2;
      msg.pass_special_region = 0;
      msg.pass_region_angle = 0.0;

      align_pub_->publish(msg);
    }
  
  }



  void publishTask()
  {
    std_msgs::msg::String task_status;
    task_status.data = TaskManager::stateName(tasks_.state());
    state_pub_->publish(task_status);
    const bool has_plan = !tasks_.plan().segments.empty();
    if (connector_ &&
        (!connector_plan_identity_ || *connector_plan_identity_ != tasks_.identity() ||
          connector_has_plan_ != has_plan))
    {
      try {
        connector_->setPlan(tasks_.plan());
        connector_plan_identity_ = tasks_.identity();
        connector_has_plan_ = has_plan;
      } catch (const std::exception & error) {
        RCLCPP_ERROR(get_logger(), "通道区域更新被拒绝，原因：%s", error.what());
        if (executor_) {
          executor_->stop(error.what());
        }
        tasks_.executionFailed(tasks_.identity(), error.what(), TaskManager::Clock::now());
        worker_->invalidate(tasks_.generation());
        connector_->setPlan({});
        connector_plan_identity_ = tasks_.identity();
        connector_has_plan_ = false;
      }
    }
    if (monitor_ && tasks_.state() != TaskState::PATH_READY) {
      monitor_->reset();
    }
    if (executor_ && executor_->state() == ExecutionState::RUNNING &&
        tasks_.state() != TaskState::PATH_READY && tasks_.state() != TaskState::SUCCEEDED)
    {
      executor_->stop(TaskManager::stateName(tasks_.state()));
    }
    auto path = tasks_.plan().full_path;
    path.header.frame_id = global_frame_;
    path.header.stamp = now();
    path_pub_->publish(path); // 发布空路径以撤销旧的持久路径

    if (path.poses.empty()) {
      original_path_pub_->publish(path);
      smoothed_path_pub_->publish(path);
    }

    std_msgs::msg::String segment_status;
    if (const auto * segment = tasks_.currentSegment()) {
      segment_status.data =
        std::to_string(tasks_.segmentIdentity().segment_index) + "/" +
        std::to_string(tasks_.plan().segments.size()) + " " +
        (segment->type == topology_global_planner::SegmentType::CONNECTOR ? "CONNECTOR "
                                                                          : "NORMAL ") +
        segment->connector_id + " " + segment->action;
    }
    segment_pub_->publish(segment_status);
    std_msgs::msg::UInt64 number;
    number.data = tasks_.identity().goal_id;
    goal_id_pub_->publish(number);

    if (get_parameter("log_enabled").as_bool()) {
      RCLCPP_INFO(get_logger(),
        "任务状态=%s，目标编号=%lu，路径版本=%lu，路线重规划次数=%lu，重规划原因=%s，规划失败分类=%s，错误详情=%s",
        TaskManager::stateName(tasks_.state()),
        static_cast<unsigned long>(tasks_.identity().goal_id),
        static_cast<unsigned long>(tasks_.generation()),
        static_cast<unsigned long>(tasks_.replanCount()),
        TaskManager::reasonName(tasks_.lastReplanReason()),
        TaskManager::planningFailureName(tasks_.lastPlanningFailure()),
        tasks_.error().c_str());
    }
  }


  std::shared_ptr<map_server::MapClient> costmap_;
  map_server::VelocityFieldOptions velocity_field_options_;
  double rolling_replan_min_distance_{0.45};
  double anchor_budget_s_{0.07};
  double max_anchor_pos_error_m_{0.15};
  double max_anchor_vel_error_mps_{0.40};
  double max_snapshot_age_s_{0.35};
  topology_global_planner::RegionalReplanOptions regional_options_{};
  RollingStats rolling_stats_{};
  TaskManager tasks_;
  std::unique_ptr<ConnectorExecutor> connector_;
  rclcpp::Publisher<rm_interfaces::msg::GimbalRegionCmd>::SharedPtr align_pub_;
  std::optional<PlanIdentity> connector_plan_identity_;
  bool connector_has_plan_{false};

  double connector_pose_timeout_{0.5};
  double connector_enter_time_ = -1.0;      // 进入 connector 区域的时候的时间点

  std::atomic<bool> emergency_stop_requested_{false};
  std::atomic<bool> emergency_latched_{false};
  std::mutex emergency_mutex_;
  rclcpp::CallbackGroup::SharedPtr emergency_group_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr emergency_srv_, reset_emergency_srv_;
  std::string global_frame_;
  double planning_timeout_;
  double path_clearance_{0.0};
  double connector_entry_clearance_{0.0};
  std::atomic<bool> ready_{false};
  map_server::MapView snapshot_;
  rclcpp::Node::SharedPtr planner_node_;
  rclcpp::executors::SingleThreadedExecutor planner_executor_;
  std::unique_ptr<topology_global_planner::TopologyGlobalPlanner> planner_;
  std::unique_ptr<PathPlanner> worker_;
  std::unique_ptr<minimum_jerk_smoother::Smoother> smoother_;
  double smoothing_body_radius_{0.0};
  std::unique_ptr<PathExecutor> executor_;
  std::unique_ptr<RouteMonitor> monitor_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr original_path_pub_, smoothed_path_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr segment_pub_, state_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr goal_id_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr footprint_pub_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr replan_srv_;
  rclcpp::TimerBase::SharedPtr tick_;
};

} // namespace nav_executor



int main(int argc, char ** argv)
{
  // 先停止规划线程再关闭通信，避免默认信号处理提前销毁上下文
  rclcpp::init(argc, argv, rclcpp::InitOptions{}, rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, requestShutdown);
  std::signal(SIGTERM, requestShutdown);

  int exit_code = 0;
  
  try {
    auto config = std::make_shared<rclcpp::Node>("nav_executor");
    const auto params_file = config->declare_parameter("navigation_params_file", std::string{});
    const bool use_sim_time = config->get_parameter("use_sim_time").as_bool();
    config.reset();
    
    auto global = std::make_shared<map_server::MapClient>("navigation_map_client", nav_executor::mapClientOptions(params_file, "map_client", use_sim_time));
    auto local = global;  // 所有消费者共享一个不可变地图接收器，不分别订阅不同时间的地图
    const auto velocity_field_options = nav_executor::loadVelocityFieldOptions(params_file);
    auto node = std::make_shared<nav_executor::NavExecutor>(global, local, velocity_field_options);
    
    node->initializeExecutor(local);
    // 控制计算期间独立接收里程计与快照，默认回调组串行处理任务和控制接口
    
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 4);
    executor.add_node(global);
    executor.add_node(node);
    auto spinning = std::async(std::launch::async, [&executor]() {
      executor.spin();
    });
    
    while (rclcpp::ok() && !shutdown_requested &&
           spinning.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready)
    {
    }
    
    executor.cancel();
    spinning.get();
    executor.remove_node(node);
    node.reset();           // 先停止规划再销毁订阅端栅格
    executor.remove_node(global);
  
  } catch (const std::exception & exception) {
    RCLCPP_ERROR(rclcpp::get_logger("nav_executor"), "%s", exception.what());
    exit_code = 1;
  }

  rclcpp::shutdown();
  return exit_code;
}
