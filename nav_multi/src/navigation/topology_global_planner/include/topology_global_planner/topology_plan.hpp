#pragma once

#include <stdexcept>
#include <string>
#include <vector>
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"

namespace topology_global_planner
{
enum class PlanningErrorKind
{
  CANCELLED,
  MAP_UNAVAILABLE,
  TF_UNAVAILABLE,
  OUTSIDE_REGION,
  NO_TOPOLOGY_ROUTE,
  GOAL_UNREACHABLE,
  INTERNAL_ERROR
};

class PlanningError : public std::runtime_error
{
public:
  PlanningError(PlanningErrorKind kind_in, const std::string & message)
  : std::runtime_error(message), kind(kind_in) {}

  PlanningErrorKind kind;
};

enum class SegmentType
{
  NORMAL,
  CONNECTOR
};

struct Segment
{
  SegmentType type{SegmentType::NORMAL};
  nav_msgs::msg::Path path;
  // NORMAL 段所属拓扑区域 ID（L2 区域独立重规划使用）
  std::string region_id;
  std::string connector_id;
  std::string action;
  geometry_msgs::msg::PoseStamped wait_pose;
  geometry_msgs::msg::PoseStamped exit_pose;
  // 本次通行方向及两端区域
  std::string from_region;
  std::string to_region;
  double corridor_half_width{0.8};
};

struct RegionalReplanOptions
{
  bool use_local_window{true};
  double local_window_lookahead_m{8.0};
  double local_window_margin_m{3.0};
};

struct TopologyPlan
{
  // 控制器跟踪完整路径
  // 分段数据用于进度管理和通道行为判断
  nav_msgs::msg::Path full_path = nav_msgs::msg::Path();
  std::vector<Segment> segments;
};
}
