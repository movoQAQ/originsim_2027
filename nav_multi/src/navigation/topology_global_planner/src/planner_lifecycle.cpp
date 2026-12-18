#include "topology_global_planner/topology_global_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "tf2/LinearMath/Quaternion.h"
#include "tf2/time.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "yaml-cpp/yaml.h"

namespace
{

uint8_t regionIdToUInt8(const std::string & region_id)
{
  if (region_id.size() < 2 || region_id.front() != 'R') {
    return 0;
  }

  unsigned int region_number = 0;
  for (size_t i = 1; i < region_id.size(); ++i) {
    const char character = region_id[i];
    if (character < '0' || character > '9') {
      return 0;
    }

    const unsigned int digit = static_cast<unsigned int>(character - '0');
    if (region_number > (255U - digit) / 10U) {
      return 0;
    }
    region_number = region_number * 10U + digit;
  }

  if (region_number == 0U) {
    return 0;
  }
  return static_cast<uint8_t>(region_number);
}

}

namespace topology_global_planner
{

void TopologyGlobalPlanner::initialize(rclcpp::Node::SharedPtr node,
  std::shared_ptr<tf2_ros::Buffer> tf,
  map_server::MapView * costmap,
  std::string global_frame,
  std::string robot_base_frame,
  std::string name, double clearance_radius)
{
  if (!node || !tf || !costmap || global_frame.empty() || robot_base_frame.empty()) {
    throw std::invalid_argument("拓扑规划器初始化参数无效");
  }

  node_ = std::move(node);
  tf_ = std::move(tf);
  costmap_ = costmap;
  global_frame_ = std::move(global_frame);
  robot_base_frame_ = std::move(robot_base_frame);
  name_ = std::move(name);
  clock_ = node_->get_clock();
  logger_ = node_->get_logger();

  // 参数统一加上规划器名称前缀
  auto declare = [this](const std::string & key, const rclcpp::ParameterValue & default_value) {
    const auto full_name = name_ + "." + key;
    if (!node_->has_parameter(full_name)) {
      node_->declare_parameter(full_name, default_value);
    }
  };

  declare("topology_yaml", rclcpp::ParameterValue(std::string("")));
  declare("use_topology", rclcpp::ParameterValue(true));
  declare("allow_nearest_region_fallback", rclcpp::ParameterValue(false));
  declare("region_boundary_tolerance", rclcpp::ParameterValue(0.03));
  declare("transform_tolerance", rclcpp::ParameterValue(0.1));
  declare("max_nearest_region_distance", rclcpp::ParameterValue(1.0));
  declare("region_constraint_tolerance", rclcpp::ParameterValue(0.15));
  declare("connector_path_half_width", rclcpp::ParameterValue(0.8));
  declare("connector_entry_clearance", rclcpp::ParameterValue(0.5));

  // 栅格规划参数
  declare("grid.tolerance", rclcpp::ParameterValue(0.2));
  declare("grid.use_astar", rclcpp::ParameterValue(false));
  declare("grid.allow_unknown", rclcpp::ParameterValue(false));
  declare("grid.use_final_approach_orientation", rclcpp::ParameterValue(true));

  node_->get_parameter(name_ + ".topology_yaml", topology_yaml_);
  node_->get_parameter(name_ + ".use_topology", use_topology_);
  node_->get_parameter(name_ + ".allow_nearest_region_fallback", allow_nearest_region_fallback_);
  node_->get_parameter(name_ + ".region_boundary_tolerance", region_boundary_tolerance_);
  node_->get_parameter(name_ + ".transform_tolerance", transform_tolerance_);
  node_->get_parameter(name_ + ".max_nearest_region_distance", max_nearest_region_distance_);
  node_->get_parameter(name_ + ".region_constraint_tolerance", region_constraint_tolerance_);
  node_->get_parameter(name_ + ".connector_path_half_width", connector_path_half_width_);
  node_->get_parameter(name_ + ".connector_entry_clearance", connector_entry_clearance_);
  if (!std::isfinite(connector_entry_clearance_) || connector_entry_clearance_ <= 0.0 ||
      !std::isfinite(connector_path_half_width_) || connector_path_half_width_ <= 0.0 ||
      !std::isfinite(region_constraint_tolerance_) || region_constraint_tolerance_ < 0.0)
  {
    throw std::invalid_argument("拓扑通道宽度或区域容差无效");
  }

  grid::GridPlanner::Options options;
  options.clearance_radius = clearance_radius;
  node_->get_parameter(name_ + ".grid.tolerance", options.tolerance);
  node_->get_parameter(name_ + ".grid.use_astar", options.use_astar);
  node_->get_parameter(name_ + ".grid.allow_unknown", options.allow_unknown);
  node_->get_parameter(
    name_ + ".grid.use_final_approach_orientation", options.use_final_approach_orientation);

  grid_planner_ = std::make_unique<grid::GridPlanner>(costmap_, global_frame_, clock_, options);
  RCLCPP_INFO(logger_, "栅格规划器：搜索方式=%s，路径提取=连续势场梯度，势场传播=快速行进法",
    options.use_astar ? "A*" : "Dijkstra");

  connector_debug_markers_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
    "TopoPlanner/connector_debug_markers", rclcpp::QoS(1).transient_local().reliable());

  current_region_pub_ =
    node_->create_publisher<std_msgs::msg::UInt8>("/TopoPlanner/current_region", rclcpp::QoS(10));

  current_region_timer_ = node_->create_wall_timer(
    std::chrono::milliseconds(100), std::bind(&TopologyGlobalPlanner::publishCurrentRegion, this));

  if (use_topology_) {
    if (topology_yaml_.empty() || !loadTopologyYaml(topology_yaml_) || regions_.empty() ||
        connectors_.empty())
    {
      throw std::runtime_error("已启用拓扑规划，但拓扑配置无效");
    }
    buildGraph();
    publishConnectorDebugMarkers();
  }
}

TopologyGlobalPlanner::~TopologyGlobalPlanner()
{
  current_region_timer_.reset();
  grid_planner_.reset();
}

void TopologyGlobalPlanner::publishCurrentRegion()
{
  if (!current_region_pub_ || !tf_) {
    return;
  }

  std_msgs::msg::UInt8 msg;
  msg.data = 0;

  try {
    const auto transform = tf_->lookupTransform(global_frame_,
      robot_base_frame_,
      tf2::TimePointZero,
      tf2::durationFromSec(transform_tolerance_));

    const auto & position = transform.transform.translation;
    const std::string region = findRegion(position.x, position.y);

    msg.data = regionIdToUInt8(region);

  } catch (const std::exception & e) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "无法取得机器人当前位置：%s", e.what());
  }

  current_region_pub_->publish(msg);
}

TopologyPlan TopologyGlobalPlanner::plan(const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  const std::optional<Segment> & active_connector,
  std::function<bool()> cancel_checker)
{
  if (!grid_planner_) {
    throw std::runtime_error("栅格规划器尚未初始化");
  }

  grid_planner_->beginRequest();
  struct RequestScope
  {
    grid::GridPlanner & planner;
    ~RequestScope() {planner.endRequest();}
  } scope{*grid_planner_};

  cancel_checker_ = cancel_checker ? std::move(cancel_checker) : []() {
    return false;
  };
  const auto start_global = normalizePoseFrame(start);
  const auto goal_global = normalizePoseFrame(goal);

  TopologyPlan prefix;
  auto route_start = start_global;
  std::string start_region;

  if (active_connector) {
    // 已进入的通道先按原方向走到出口
    // 换目标和重规划都不能绕过这一段
    const auto & active = *active_connector;
    const auto it = std::find_if(connectors_.begin(), connectors_.end(), [&](const Connector & c) {
      return c.id == active.connector_id;
    });
    if (it == connectors_.end() || active.type != SegmentType::CONNECTOR) {
      throw std::runtime_error("当前锁定的通道不存在");
    }

    const bool forward = it->from == active.from_region && it->to == active.to_region;
    const bool reverse =
      it->mode == "two_way" && it->to == active.from_region && it->from == active.to_region;
    if (!forward && !reverse) {
      throw std::runtime_error("当前锁定通道的通行方向无效");
    }

    const auto & wait = forward ? it->portal_start : it->portal_end;
    const auto & exit = forward ? it->portal_end : it->portal_start;

    auto segment = active;
    segment.wait_pose = makePoseFromPoint(wait, clock_->now());
    segment.exit_pose = makePoseFromPoint(exit, clock_->now());
    const double yaw = std::atan2(exit.y - wait.y, exit.x - wait.x);
    setYaw(segment.wait_pose, yaw);
    setYaw(segment.exit_pose, yaw);

    segment.path = makeConnectorPath(start_global, segment);
    prefix.segments.push_back(segment);
    appendSegment(prefix.full_path, segment.path);
    route_start = segment.exit_pose;
    start_region = segment.to_region;
  } else {
    start_region = findRegion(route_start.pose.position.x, route_start.pose.position.y);
  }

  if (!use_topology_) {
    auto path = makeInnerPlannerPath(route_start, goal_global, grid::GoalPolicy::WITHIN_TOLERANCE);
    Segment segment;
    segment.path = path;
    prefix.segments.push_back(std::move(segment));
    appendSegment(prefix.full_path, path);
    return prefix;
  }

  const auto goal_region = findRegion(goal_global.pose.position.x, goal_global.pose.position.y);
  if (start_region.empty() || goal_region.empty()) {
    throw PlanningError(PlanningErrorKind::OUTSIDE_REGION, "起点或目标点不在任何拓扑区域内");
  }

  const auto topology = searchTopology(start_region, goal_region, route_start, goal_global);
  if (!topology.success) {
    throw PlanningError(PlanningErrorKind::NO_TOPOLOGY_ROUTE, "按允许的通行方向找不到拓扑路线");
  }

  auto suffix = makePortalOptimizedTopologyPath(route_start, goal_global, topology);
  appendSegment(prefix.full_path, suffix.full_path);
  prefix.segments.insert(prefix.segments.end(), suffix.segments.begin(), suffix.segments.end());
  return prefix;
}

RegionalPlanResult TopologyGlobalPlanner::planWithinRegion(
  const TopologyPlan & existing_plan,
  size_t segment_index,
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & final_goal,
  const RegionalReplanOptions & options,
  std::function<bool()> cancel_checker)
{
  if (!grid_planner_ || !costmap_ || !costmap_->ready()) {
    throw PlanningError(PlanningErrorKind::MAP_UNAVAILABLE, "区域重规划缺少可用地图或栅格规划器");
  }
  if (segment_index >= existing_plan.segments.size() ||
      existing_plan.segments[segment_index].type != SegmentType::NORMAL ||
      existing_plan.segments[segment_index].path.poses.empty())
  {
    throw PlanningError(PlanningErrorKind::NO_TOPOLOGY_ROUTE, "当前分段不是可局部重规划的 NORMAL 段");
  }

  grid_planner_->beginRequest();
  struct RequestScope
  {
    grid::GridPlanner & planner;
    ~RequestScope() {planner.endRequest();}
  } scope{*grid_planner_};

  cancel_checker_ = cancel_checker ? std::move(cancel_checker) : []() {
    return false;
  };
  const auto start_global = normalizePoseFrame(start);
  const auto goal_global = normalizePoseFrame(final_goal);
  const auto & cur_seg = existing_plan.segments[segment_index];
  const auto & g = costmap_->geometry();
  const int width = static_cast<int>(g.width);
  const int height = static_cast<int>(g.height);

  std::string region_id = cur_seg.region_id;
  if (use_topology_ && region_id.empty()) {
    if (segment_index + 1 < existing_plan.segments.size() &&
        existing_plan.segments[segment_index + 1].type == SegmentType::CONNECTOR)
    {
      region_id = existing_plan.segments[segment_index + 1].from_region;
    } else if (segment_index > 0 &&
               existing_plan.segments[segment_index - 1].type == SegmentType::CONNECTOR)
    {
      region_id = existing_plan.segments[segment_index - 1].to_region;
    } else {
      region_id = findRegion(start_global.pose.position.x, start_global.pose.position.y);
    }
  }
  if (use_topology_ && region_id.empty()) {
    throw PlanningError(PlanningErrorKind::OUTSIDE_REGION, "局部重规划起点不在任何拓扑区域内");
  }

  const bool has_next_connector =
    segment_index + 1 < existing_plan.segments.size() &&
    existing_plan.segments[segment_index + 1].type == SegmentType::CONNECTOR;
  const geometry_msgs::msg::PoseStamped segment_target =
    has_next_connector ? existing_plan.segments[segment_index + 1].wait_pose : goal_global;
  const grid::GoalPolicy segment_policy =
    has_next_connector ? grid::GoalPolicy::EXACT : grid::GoalPolicy::WITHIN_TOLERANCE;

  const auto * cached_mask = getRegionMask(region_id, g);
  auto region_validator = [this, &region_id](const nav_msgs::msg::Path & candidate) {
    if (!use_topology_) {
      return true;
    }
    return pathInsideRegionWithTolerance(candidate, region_id, region_constraint_tolerance_);
  };

  auto makeWindowROI = [&](const geometry_msgs::msg::PoseStamped & a,
                           const geometry_msgs::msg::PoseStamped & b,
                           double margin_m) -> grid::SearchROI {
    grid::SearchROI roi;
    const double min_wx = std::min(a.pose.position.x, b.pose.position.x) - margin_m;
    const double max_wx = std::max(a.pose.position.x, b.pose.position.x) + margin_m;
    const double min_wy = std::min(a.pose.position.y, b.pose.position.y) - margin_m;
    const double max_wy = std::max(a.pose.position.y, b.pose.position.y) + margin_m;
    roi.min_x = std::clamp(static_cast<int>(std::floor((min_wx - g.origin_x) / g.resolution)), 0, width - 1);
    roi.min_y = std::clamp(static_cast<int>(std::floor((min_wy - g.origin_y) / g.resolution)), 0, height - 1);
    roi.max_x = std::clamp(static_cast<int>(std::ceil((max_wx - g.origin_x) / g.resolution)), 0, width - 1);
    roi.max_y = std::clamp(static_cast<int>(std::ceil((max_wy - g.origin_y) / g.resolution)), 0, height - 1);
    if (cached_mask) {
      roi.min_x = std::max(roi.min_x, cached_mask->min_x);
      roi.min_y = std::max(roi.min_y, cached_mask->min_y);
      roi.max_x = std::min(roi.max_x, cached_mask->max_x);
      roi.max_y = std::min(roi.max_y, cached_mask->max_y);
      roi.region_mask = &cached_mask->mask;
    }
    return roi;
  };

  // 计算起点在当前 NORMAL 段上的投影与剩余弧长
  const auto & orig_poses = cur_seg.path.poses;
  size_t proj_idx = 0;
  double best_d2 = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < orig_poses.size(); ++i) {
    const double dx = orig_poses[i].pose.position.x - start_global.pose.position.x;
    const double dy = orig_poses[i].pose.position.y - start_global.pose.position.y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_d2) {
      best_d2 = d2;
      proj_idx = i;
    }
  }
  std::vector<double> rem_arcs(orig_poses.size(), 0.0);
  for (size_t i = proj_idx + 1; i < orig_poses.size(); ++i) {
    const auto & p0 = orig_poses[i - 1].pose.position;
    const auto & p1 = orig_poses[i].pose.position;
    rem_arcs[i] = rem_arcs[i - 1] + std::hypot(p1.x - p0.x, p1.y - p0.y);
  }
  const double remaining_arc = rem_arcs.back();

  nav_msgs::msg::Path new_normal_path;
  bool used_local_window = false;
  bool reached_segment_end = true;

  // 逐级降级链 Stage 1 & 2：局部动态窗口 (8 m) -> 扩大窗口 (2x margin) -> 完整 Region 搜索。
  const auto field = costmap_->derivedMaps();
  const double stitch_clear_r = field ? (field->robot_radius_m + g.resolution * 1.5) : 0.30;
  if (options.use_local_window && remaining_arc > options.local_window_lookahead_m + 1.5) {
    size_t stitch_idx = 0;
    for (size_t i = proj_idx + 1; i + 1 < orig_poses.size(); ++i) {
      if (rem_arcs[i] < options.local_window_lookahead_m) {
        continue;
      }
      if (rem_arcs[i] > options.local_window_lookahead_m + 3.0) {
        break;
      }
      // 接近通道入口 1.0 m 内不切局部窗口，直接搜到入口 wait_pose。
      if (has_next_connector && (remaining_arc - rem_arcs[i]) < 1.2) {
        break;
      }
      const auto & p = orig_poses[i].pose.position;
      map_server::DistanceSample ds;
      unsigned int cx = 0, cy = 0;
      if (costmap_->worldToCell(p.x, p.y, cx, cy) &&
          (!cached_mask || cached_mask->mask[static_cast<size_t>(cy) * g.width + cx] != 0) &&
          costmap_->sampleDistance(p.x, p.y, ds) && ds.distance > stitch_clear_r)
      {
        stitch_idx = i;
        break;
      }
    }

    if (stitch_idx > proj_idx && stitch_idx + 1 < orig_poses.size()) {
      const auto & stitch_pose = orig_poses[stitch_idx];
      for (double margin_scale : {1.0, 2.0}) {
        if (cancel_checker_()) {
          throw PlanningError(PlanningErrorKind::CANCELLED, "局部重规划已撤销");
        }
        const auto roi = makeWindowROI(start_global, stitch_pose, options.local_window_margin_m * margin_scale);
        if (!roi.hasBounds(width, height)) {
          continue;
        }
        try {
          auto patch = makeInnerPlannerPath(
            start_global, stitch_pose, grid::GoalPolicy::EXACT, region_validator, &roi);
          if (!patch.poses.empty() && region_validator(patch)) {
            // 精确衔接局部补丁与原段未走后缀，消除接缝零长重复点
            new_normal_path = std::move(patch);
            new_normal_path.poses.back().pose = stitch_pose.pose;
            for (size_t k = stitch_idx + 1; k < orig_poses.size(); ++k) {
              new_normal_path.poses.push_back(orig_poses[k]);
            }
            used_local_window = true;
            reached_segment_end = false;
            break;
          }
        } catch (const grid::StartBlocked &) {
          throw;  // 起点受阻直接上报，不扩窗掩盖
        } catch (const PlanningError & e) {
          if (e.kind == PlanningErrorKind::CANCELLED || e.kind == PlanningErrorKind::MAP_UNAVAILABLE) {
            throw;
          }
        } catch (const std::exception &) {
          // 当前窗口无解，进入扩窗或完整 Region 降级
        }
      }
    }
  }

  // Stage 3：完整 Region Mask 搜索至本段终点（Connector wait_pose 或最终目标）
  if (new_normal_path.poses.empty()) {
    grid::SearchROI region_roi;
    const grid::SearchROI * roi_ptr = nullptr;
    if (cached_mask) {
      unsigned int sx = 0, sy = 0, tx = 0, ty = 0;
      if (costmap_->worldToCell(start_global.pose.position.x, start_global.pose.position.y, sx, sy) &&
          costmap_->worldToCell(segment_target.pose.position.x, segment_target.pose.position.y, tx, ty) &&
          cached_mask->mask[static_cast<size_t>(sy) * g.width + sx] != 0 &&
          cached_mask->mask[static_cast<size_t>(ty) * g.width + tx] != 0)
      {
        region_roi.min_x = cached_mask->min_x;
        region_roi.min_y = cached_mask->min_y;
        region_roi.max_x = cached_mask->max_x;
        region_roi.max_y = cached_mask->max_y;
        region_roi.region_mask = &cached_mask->mask;
        roi_ptr = &region_roi;
      }
    }
    new_normal_path = makeInnerPlannerPath(
      start_global, segment_target, segment_policy, region_validator, roi_ptr);
    if (new_normal_path.poses.empty() || !region_validator(new_normal_path)) {
      throw PlanningError(PlanningErrorKind::GOAL_UNREACHABLE, "当前区域内未找到有效绕行路径");
    }
    used_local_window = false;
    reached_segment_end = true;
  }

  // 原子重建 TopologyPlan：替换当前 NORMAL 段并复用下游全部已缓存的 CONNECTOR/Region 分段
  RegionalPlanResult output;
  output.used_local_window = used_local_window;
  output.reached_segment_end = reached_segment_end;
  output.region_id = region_id;

  Segment replaced;
  replaced.type = SegmentType::NORMAL;
  replaced.region_id = region_id;
  replaced.path = std::move(new_normal_path);
  if (has_next_connector && !existing_plan.segments[segment_index + 1].path.poses.empty()) {
    // 严格保证段交界位姿与下游 CONNECTOR 起点一致，满足 TaskManager::acceptRolling 不变量
    replaced.path.poses.back().pose =
      existing_plan.segments[segment_index + 1].path.poses.front().pose;
  }

  appendSegment(output.plan.full_path, replaced.path);
  output.plan.segments.push_back(std::move(replaced));
  for (size_t k = segment_index + 1; k < existing_plan.segments.size(); ++k) {
    auto seg_copy = existing_plan.segments[k];
    seg_copy.path.header = output.plan.full_path.header;
    appendSegment(output.plan.full_path, seg_copy.path);
    output.plan.segments.push_back(std::move(seg_copy));
  }
  return output;
}
}
