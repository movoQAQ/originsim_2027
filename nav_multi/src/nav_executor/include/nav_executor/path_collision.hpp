#pragma once

#include <limits>
#include <optional>
#include "map_server/map_view.hpp"
#include "nav_msgs/msg/path.hpp"
#include "topology_global_planner/topology_plan.hpp"

namespace nav_executor
{
bool nextConnectorBlocked(
  const topology_global_planner::TopologyPlan & plan, size_t segment_index,
  const map_server::MapView & grid, double radius);
// 调用方持有栅格锁，沿路径段扫描圆形车体轮廓
std::optional<double> findPathObstacle(const nav_msgs::msg::Path & path,
  const map_server::MapView & grid,
  double radius,
  double begin = 0.0,
  double end = std::numeric_limits<double>::infinity());
bool pathIsClear(
  const nav_msgs::msg::Path & path, const map_server::MapView & grid, double radius);
// 仅检查静态障碍（供远端缓存段复检，不因远处动态障碍移动拒绝近端有效绕行）。
bool pathIsClearStatic(
  const nav_msgs::msg::Path & path, const map_server::MapView & grid, double radius,
  double begin = 0.0);
} // 命名空间 nav_executor
