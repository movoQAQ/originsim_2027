#include "nav_executor/path_collision.hpp"

#include <algorithm>
#include <cmath>
#include "map_server/distance_field.hpp"

namespace nav_executor
{
std::optional<double> findPathObstacle(const nav_msgs::msg::Path & path,
  const map_server::MapView & grid,
  double robot_radius,
  double progress,
  double end)
{
  if (path.poses.empty() || grid.geometry().width == 0 || !std::isfinite(robot_radius) ||
      robot_radius <= 0.0)
  {
    return 0.0;
  }
  // 增加栅格半对角线余量以覆盖整个障碍栅格
  const double radius = robot_radius + grid.geometry().resolution * std::sqrt(0.5);
  const double resolution = grid.geometry().resolution;
  const auto & obstacles = grid.derived().fused_obstacles.data;
  // 最新动态层可能先于融合栅格到达，不能漏掉尚未进入 EDT 的新障碍。
  const bool pending_dynamic = grid.dynamicVersion() > grid.derived().dynamic_version;
  double blocked_ahead = -1.0;
  double arc = 0.0;
  auto previous = path.poses.front().pose.position;
  for (const auto & waypoint : path.poses) {
    const auto & point = waypoint.pose.position;
    const double length = std::hypot(point.x - previous.x, point.y - previous.y);
    const double begin_s = std::max(progress, arc);
    const double end_s = std::min(end, arc + length);
    if (end_s >= begin_s && arc + length >= progress && arc <= end) {
      const double ux = length > 1e-9 ? (point.x - previous.x) / length : 1.0;
      const double uy = length > 1e-9 ? (point.y - previous.y) / length : 0.0;
      const double ax = previous.x + (begin_s - arc) * ux;
      const double ay = previous.y + (begin_s - arc) * uy;
      const double bx = previous.x + (end_s - arc) * ux;
      const double by = previous.y + (end_s - arc) * uy;
      if (std::min(ax, bx) - robot_radius < grid.geometry().origin_x ||
        std::min(ay, by) - robot_radius < grid.geometry().origin_y ||
        std::max(ax, bx) + robot_radius >= grid.geometry().origin_x + grid.geometry().width * resolution ||
        std::max(ay, by) + robot_radius >= grid.geometry().origin_y + grid.geometry().height * resolution)
      {return std::max(0.0, begin_s - progress);}
      // EDT 保守快速放行：无未配对动态层且中点到最近障碍中心距离超出安全上界时直接跳过栅格扫描。
      if (!pending_dynamic) {
        map_server::DistanceSample sample;
        const double mid_x = 0.5 * (ax + bx);
        const double mid_y = 0.5 * (ay + by);
        const double half_len = 0.5 * (end_s - begin_s);
        if (grid.sampleDistance(mid_x, mid_y, sample) &&
          static_cast<double>(sample.distance) >
            radius + half_len + resolution * std::sqrt(0.5) + 1e-4)
        {
          if (arc >= end) {
            break;
          }
          arc += length;
          previous = point;
          continue;
        }
      }
      const double radius2 = radius * radius;
      const auto lower = [](double value, double origin, double resolution) {
        return std::floor((value - origin) / resolution);
      };
      const int x0 =
        static_cast<int>(std::clamp(lower(std::min(ax, bx) - radius, grid.geometry().origin_x, resolution),
          0.0,
          static_cast<double>(grid.geometry().width)));
      const int y0 =
        static_cast<int>(std::clamp(lower(std::min(ay, by) - radius, grid.geometry().origin_y, resolution),
          0.0,
          static_cast<double>(grid.geometry().height)));
      const int x1 =
        static_cast<int>(std::clamp(lower(std::max(ax, bx) + radius, grid.geometry().origin_x, resolution),
          -1.0,
          static_cast<double>(grid.geometry().width) - 1));
      const int y1 =
        static_cast<int>(std::clamp(lower(std::max(ay, by) + radius, grid.geometry().origin_y, resolution),
          -1.0,
          static_cast<double>(grid.geometry().height) - 1));
      for (int y = y0; y <= y1 && blocked_ahead < 0.0; ++y) {
        for (int x = x0; x <= x1; ++x) {
          const auto cost = obstacles[static_cast<size_t>(y) * grid.geometry().width + x];
          if (cost == 0 && (!pending_dynamic || !grid.latestOccupied(x, y))) {
            continue;
          }
          const double wx = grid.geometry().origin_x + (x + 0.5) * resolution;
          const double wy = grid.geometry().origin_y + (y + 0.5) * resolution;
          const double along = std::clamp((wx - ax) * ux + (wy - ay) * uy, 0.0, end_s - begin_s);
          const double dx = wx - ax - along * ux;
          const double dy = wy - ay - along * uy;
          if (dx * dx + dy * dy <= radius2) {
            blocked_ahead = begin_s - progress + along;
            break;
          }
        }
      }
    }
    if (blocked_ahead >= 0.0 || arc >= end) {
      break;
    }
    arc += length;
    previous = point;
  }
  if (blocked_ahead < 0.0) {
    return std::nullopt;
  }
  return blocked_ahead;
}

bool nextConnectorBlocked(
  const topology_global_planner::TopologyPlan & plan, size_t segment_index,
  const map_server::MapView & grid, double radius)
{
  if (segment_index >= plan.segments.size() || segment_index + 1 >= plan.segments.size()) {
    return false;
  }
  // 入口可能仍在 Region 内，按实际通行路径（含两端）判堵，不按障碍物所属区域。
  const auto & next = plan.segments[segment_index + 1];
  if (next.type != topology_global_planner::SegmentType::CONNECTOR) {return false;}
  if (!pathIsClear(next.path, grid, radius)) {return true;}

  // 平滑轨迹可在入口、出口截面横向偏移，FMM 仍会使用配置的通道端点。
  nav_msgs::msg::Path endpoint;
  endpoint.poses.push_back(next.wait_pose);
  if (!pathIsClear(endpoint, grid, radius)) {return true;}
  endpoint.poses.front() = next.exit_pose;
  return !pathIsClear(endpoint, grid, radius);
}

bool pathIsClear(
  const nav_msgs::msg::Path & path, const map_server::MapView & grid, double radius)
{
  if (path.poses.empty() || grid.geometry().width == 0 || !std::isfinite(radius) || radius <= 0.0)
  {
    return false;
  }
  for (const auto & waypoint : path.poses) {
    const auto & p = waypoint.pose.position;
    unsigned int x;
    unsigned int y;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !grid.worldToCell(p.x, p.y, x, y)) {
      return false;
    }
  }
  return !findPathObstacle(path, grid, radius);
}

bool pathIsClearStatic(
  const nav_msgs::msg::Path & path, const map_server::MapView & grid, double radius, double begin)
{
  if (path.poses.empty() || grid.geometry().width == 0 || !std::isfinite(radius) || radius <= 0.0) {
    return false;
  }
  const auto statics = grid.staticMap();
  if (!statics) {
    return pathIsClear(path, grid, radius);
  }
  const auto & g = grid.geometry();
  const double resolution = g.resolution;
  const double check_r = radius + resolution * std::sqrt(0.5);
  const double check_r2 = check_r * check_r;
  const auto & occ = statics->occupancy.data;

  double arc = 0.0;
  auto previous = path.poses.front().pose.position;
  for (const auto & waypoint : path.poses) {
    const auto & p = waypoint.pose.position;
    unsigned int cx = 0, cy = 0;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !grid.worldToCell(p.x, p.y, cx, cy)) {
      return false;
    }
    const double length = std::hypot(p.x - previous.x, p.y - previous.y);
    if (arc + length >= begin) {
      const double begin_s = std::max(begin, arc);
      const double ux = length > 1e-9 ? (p.x - previous.x) / length : 1.0;
      const double uy = length > 1e-9 ? (p.y - previous.y) / length : 0.0;
      const double ax = previous.x + (begin_s - arc) * ux;
      const double ay = previous.y + (begin_s - arc) * uy;
      const double bx = p.x;
      const double by = p.y;
      const double seg_len = std::max(0.0, arc + length - begin_s);

      const int x0 = std::clamp(
        static_cast<int>(std::floor((std::min(ax, bx) - check_r - g.origin_x) / resolution)),
        0, static_cast<int>(g.width) - 1);
      const int y0 = std::clamp(
        static_cast<int>(std::floor((std::min(ay, by) - check_r - g.origin_y) / resolution)),
        0, static_cast<int>(g.height) - 1);
      const int x1 = std::clamp(
        static_cast<int>(std::floor((std::max(ax, bx) + check_r - g.origin_x) / resolution)),
        0, static_cast<int>(g.width) - 1);
      const int y1 = std::clamp(
        static_cast<int>(std::floor((std::max(ay, by) + check_r - g.origin_y) / resolution)),
        0, static_cast<int>(g.height) - 1);
      for (int y = y0; y <= y1; ++y) {
        const size_t row = static_cast<size_t>(y) * g.width;
        for (int x = x0; x <= x1; ++x) {
          if (occ[row + static_cast<size_t>(x)] == 0) {
            continue;
          }
          const double wx = g.origin_x + (static_cast<double>(x) + 0.5) * resolution;
          const double wy = g.origin_y + (static_cast<double>(y) + 0.5) * resolution;
          const double along = std::clamp((wx - ax) * ux + (wy - ay) * uy, 0.0, seg_len);
          const double dx = wx - ax - along * ux;
          const double dy = wy - ay - along * uy;
          if (dx * dx + dy * dy <= check_r2) {
            return false;
          }
        }
      }
    }
    arc += length;
    previous = p;
  }
  return true;
}
} // namespace nav_executor
