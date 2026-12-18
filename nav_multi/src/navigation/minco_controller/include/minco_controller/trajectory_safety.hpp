#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "map_server/distance_field.hpp"
#include "map_server/map_view.hpp"
#include "map_server/footprint.hpp"
#include "map_server/velocity_field.hpp"
#include "minco_controller/mpc_types.hpp"
#include "minco_controller/recovery_profile.hpp"

namespace minco_controller
{

namespace collision_geometry
{
using Point = Eigen::Vector2d;
struct Separation
{
  double squared_distance{std::numeric_limits<double>::infinity()};
  Point polygon{0, 0}, obstacle{0, 0};
};
inline double cross(const Point & a, const Point & b) {return a.x() * b.y() - a.y() * b.x();}
inline Point project(const Point & p, const Point & a, const Point & b)
{
  const Point d = b - a;
  const double len2 = d.squaredNorm();
  const double t = len2 > 1e-24 ?
    std::clamp((p - a).dot(d) / len2, 0.0, 1.0) : 0.0;
  return a + t * d;
}
inline void update(Separation & result, const Point & p, const Point & q)
{
  const double squared = (p - q).squaredNorm();
  if (squared < result.squared_distance) {result = {squared, p, q};}
}
inline void segments(Separation & result, const Point & a, const Point & b,
  const Point & c, const Point & d)
{
  const Point ab = b - a, cd = d - c;
  const double denominator = cross(ab, cd);
  if (std::abs(denominator) > 1e-20) {
    const double t = cross(c - a, cd) / denominator;
    const double u = cross(c - a, ab) / denominator;
    if (t >= 0 && t <= 1 && u >= 0 && u <= 1) {
      const Point intersection = a + t * ab;
      update(result, intersection, intersection);
      return;
    }
  }
  update(result, a, project(a, c, d));
  update(result, b, project(b, c, d));
  update(result, project(c, a, b), c);
  update(result, project(d, a, b), d);
}
// 凸包内点判定兼容顺/逆时针；退化为线段时交由线段距离处理。
inline bool contains(const std::vector<Point> & polygon, const Point & point)
{
  bool positive = false, negative = false;
  double area = 0;
  for (size_t i = 0; i < polygon.size(); ++i) {
    const auto & a = polygon[i];
    const auto & b = polygon[(i + 1) % polygon.size()];
    area += cross(a, b);
    const double side = cross(b - a, point - a);
    positive = positive || side > 1e-14;
    negative = negative || side < -1e-14;
  }
  return std::abs(area) > 1e-18 && !(positive && negative);
}
inline Separation pointToSquare(const Point & p, const Point & lower, double size)
{
  const Point nearest = p.cwiseMax(lower).cwiseMin(lower + Point::Constant(size));
  return {(p - nearest).squaredNorm(), p, nearest};
}
inline Separation segmentToSquare(const Point & a, const Point & b, const Point & lower, double size)
{
  RecoveryTimer metric_timer(RecoveryMetric::SQUARE);
  const Point upper = lower + Point::Constant(size);
  const Point direction = b - a;
  double first = 0.0, last = 1.0;
  bool intersects = true;
  for (int axis = 0; axis < 2; ++axis) {
    if (std::abs(direction[axis]) < 1e-20) {
      if (a[axis] < lower[axis] || a[axis] > upper[axis]) {intersects = false; break;}
    } else {
      double lo = (lower[axis] - a[axis]) / direction[axis];
      double hi = (upper[axis] - a[axis]) / direction[axis];
      if (lo > hi) {std::swap(lo, hi);}
      first = std::max(first, lo);
      last = std::min(last, hi);
    }
  }
  if (intersects && first <= last) {
    const Point hit = a + first * direction;
    return {0.0, hit, hit};
  }
  Separation result = pointToSquare(a, lower, size);
  if (direction.squaredNorm() <= 1e-24) {return result;}
  update(result, b, b.cwiseMax(lower).cwiseMin(upper));
  const std::array<Point, 4> corners{{lower, Point(upper.x(), lower.y()),
    upper, Point(lower.x(), upper.y())}};
  for (const auto & corner : corners) {
    update(result, project(corner, a, b), corner);
  }
  return result;
}
// 连续凸多边形/线段到闭栅格方块的最近点，覆盖擦角和完全包含。
inline Separation square(const std::vector<Point> & polygon, const Point & lower, double size)
{
  RecoveryTimer metric_timer(RecoveryMetric::SQUARE);
  Separation result;
  const Point upper = lower + Point::Constant(size);
  const std::array<Point, 4> corners{{lower, Point(upper.x(), lower.y()),
    upper, Point(lower.x(), upper.y())}};
  for (const auto & point : polygon) {
    const Point nearest = point.cwiseMax(lower).cwiseMin(upper);
    update(result, point, nearest);
    // 第一个零距离已经是全局最小值；后续 update 使用严格小于，不可能再改变最近点。
    if (result.squared_distance == 0.0) {return result;}
  }
  if (polygon.size() >= 3) {
    for (const auto & corner : corners) {
      if (contains(polygon, corner)) {update(result, corner, corner); return result;}
    }
  }
  for (size_t i = 0; i < polygon.size(); ++i) {
    const Point & a = polygon[i];
    const Point & b = polygon[(i + 1) % polygon.size()];
    const Point direction = b - a;
    // 线段裁剪直接判断穿过栅格的情形，避免对四条栅格边反复求最近点。
    double first = 0.0, last = 1.0;
    bool intersects = true;
    for (int axis = 0; axis < 2; ++axis) {
      if (std::abs(direction[axis]) < 1e-20) {
        if (a[axis] < lower[axis] || a[axis] > upper[axis]) {intersects = false; break;}
      } else {
        double lo = (lower[axis] - a[axis]) / direction[axis];
        double hi = (upper[axis] - a[axis]) / direction[axis];
        if (lo > hi) {std::swap(lo, hi);}
        first = std::max(first, lo); last = std::min(last, hi);
      }
    }
    if (intersects && first <= last) {
      const Point hit = a + first * direction;
      update(result, hit, hit); return result;
    }
    // 非相交多边形最近点必有一侧是顶点；多边形顶点到栅格已在上面处理。
    for (const auto & corner : corners) {update(result, project(corner, a, b), corner);}
  }
  return result;
}

inline std::vector<Point> hull(std::vector<Point> points)
{
  RecoveryTimer metric_timer(RecoveryMetric::HULL);
  std::sort(points.begin(), points.end(), [](const auto & a, const auto & b) {
      return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
    });
  points.erase(std::unique(points.begin(), points.end(), [](const auto & a, const auto & b) {
      return a == b;
    }), points.end());
  if (points.size() <= 2) {return points;}
  std::vector<Point> result;
  result.reserve(points.size() + 1);
  for (const auto & point : points) {
    while (result.size() >= 2 && cross(result.back() - result[result.size() - 2],
      point - result.back()) <= 0) {result.pop_back();}
    result.push_back(point);
  }
  const size_t lower = result.size();
  for (size_t i = points.size() - 1; i > 0; --i) {
    const auto & point = points[i - 1];
    while (result.size() > lower && cross(result.back() - result[result.size() - 2],
      point - result.back()) <= 0) {result.pop_back();}
    result.push_back(point);
  }
  result.pop_back();
  return result;
}

// 凸轮廓直接使用；凹轮廓耳切为凸三角形，保留凹口而非用整体凸包填平。
inline std::vector<std::vector<Point>> convexParts(const map_server::Footprint & footprint)
{
  std::vector<Point> polygon;
  polygon.reserve(footprint.size());
  for (const auto & p : footprint) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      throw std::invalid_argument("车体轮廓含无效坐标");
    }
    const Point point(p.x, p.y);
    if (polygon.empty() || (point - polygon.back()).squaredNorm() > 1e-24) {
      polygon.push_back(point);
    }
  }
  if (polygon.size() > 1 && (polygon.front() - polygon.back()).squaredNorm() < 1e-24) {
    polygon.pop_back();
  }
  bool simplified = true;
  while (simplified && polygon.size() > 3) {
    simplified = false;
    for (size_t i = 0; i < polygon.size(); ++i) {
      const Point a = polygon[i] - polygon[(i + polygon.size() - 1) % polygon.size()];
      const Point b = polygon[(i + 1) % polygon.size()] - polygon[i];
      if (std::abs(cross(a, b)) < 1e-14 && a.dot(b) >= 0) {
        polygon.erase(polygon.begin() + static_cast<std::ptrdiff_t>(i)); simplified = true; break;
      }
    }
  }
  if (polygon.size() < 3) {throw std::invalid_argument("车体轮廓至少需要三个有效顶点");}
  double area = 0;
  for (size_t i = 0; i < polygon.size(); ++i) {
    area += cross(polygon[i], polygon[(i + 1) % polygon.size()]);
    for (size_t j = i + 1; j < polygon.size(); ++j) {
      if (j == i + 1 || (i == 0 && j == polygon.size() - 1)) {continue;}
      Separation separation;
      segments(separation, polygon[i], polygon[(i + 1) % polygon.size()],
        polygon[j], polygon[(j + 1) % polygon.size()]);
      if (separation.squared_distance < 1e-24) {
        throw std::invalid_argument("车体轮廓的边不能相互交叉");
      }
    }
  }
  if (std::abs(area) < 1e-14) {throw std::invalid_argument("车体轮廓面积为零");}
  if (area < 0) {std::reverse(polygon.begin(), polygon.end());}
  bool convex = true;
  for (size_t i = 0; i < polygon.size(); ++i) {
    convex = convex && cross(polygon[(i + 1) % polygon.size()] - polygon[i],
      polygon[(i + 2) % polygon.size()] - polygon[(i + 1) % polygon.size()]) >= -1e-14;
  }
  if (convex) {return {polygon};}
  std::vector<std::vector<Point>> result;
  while (polygon.size() > 3) {
    bool found = false;
    for (size_t i = 0; i < polygon.size(); ++i) {
      const size_t previous = (i + polygon.size() - 1) % polygon.size();
      const size_t next = (i + 1) % polygon.size();
      const std::vector<Point> triangle{polygon[previous], polygon[i], polygon[next]};
      if (cross(triangle[1] - triangle[0], triangle[2] - triangle[1]) <= 1e-14) {continue;}
      bool occupied = false;
      for (size_t j = 0; j < polygon.size(); ++j) {
        if (j == previous || j == i || j == next) {continue;}
        const auto & q = polygon[j];
        if (cross(triangle[1] - triangle[0], q - triangle[0]) >= -1e-14 &&
          cross(triangle[2] - triangle[1], q - triangle[1]) >= -1e-14 &&
          cross(triangle[0] - triangle[2], q - triangle[2]) >= -1e-14)
        {occupied = true; break;}
      }
      if (occupied) {continue;}
      result.push_back(triangle);
      polygon.erase(polygon.begin() + static_cast<std::ptrdiff_t>(i));
      found = true; break;
    }
    if (!found) {throw std::invalid_argument("无法对车体轮廓进行有效的凸分解");}
  }
  result.push_back(polygon);
  return result;
}

struct FootprintGeometry
{
  std::vector<std::vector<Point>> parts;
  double vertex_extent{0.0};
  bool is_circular{false};
  double circular_radius{0.0};

  static bool detectCircular(const std::vector<std::vector<Point>> & convex_parts, double & radius)
  {
    if (convex_parts.size() != 1 || convex_parts[0].size() < 16) {return false;}
    const auto & poly = convex_parts[0];
    double r_min = std::numeric_limits<double>::infinity();
    double r_max = 0.0;
    for (const auto & p : poly) {
      const double r = p.norm();
      r_min = std::min(r_min, r);
      r_max = std::max(r_max, r);
    }
    if (r_max <= 1e-6 || (r_max - r_min) > 1e-5 * r_max) {return false;}
    if (!contains(poly, Point(0.0, 0.0))) {return false;}
    const double max_chord = 2.0 * r_max * std::sin(std::acos(-1.0) / 16.0) + 1e-5;
    const double max_chord_sq = max_chord * max_chord;
    for (size_t i = 0; i < poly.size(); ++i) {
      const auto & a = poly[i];
      const auto & b = poly[(i + 1) % poly.size()];
      if ((b - a).squaredNorm() > max_chord_sq) {return false;}
    }
    radius = r_max;
    return true;
  }

  static FootprintGeometry build(const map_server::Footprint & footprint)
  {
    FootprintGeometry geom;
    geom.parts = convexParts(footprint);
    for (const auto & part : geom.parts) {
      for (const auto & p : part) {
        geom.vertex_extent = std::max(geom.vertex_extent, p.norm());
      }
    }
    geom.is_circular = detectCircular(geom.parts, geom.circular_radius);
    return geom;
  }
};
}  // namespace collision_geometry


class FootprintObstacleViolation : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

// EDT 仅提供软代价与保守快速放行；所有硬安全约束均由有朝向的 Footprint / 圆形胶囊和原始障碍栅格生成。
class TrajectorySafety
{
public:
  TrajectorySafety(const map_server::MapView & grid, const map_server::Footprint & footprint,
    double collision_margin, double trust_region = 0.15)
  : TrajectorySafety(grid, collision_geometry::FootprintGeometry::build(footprint),
      collision_margin, trust_region)
  {}

  TrajectorySafety(const map_server::MapView & grid,
    const collision_geometry::FootprintGeometry & geometry,
    double collision_margin, double trust_region = 0.15)
  : grid_(grid), field_(grid.derivedMaps()), parts_(geometry.parts),
    margin_(collision_margin), trust_region_(trust_region),
    vertex_extent_(geometry.vertex_extent), is_circular_(geometry.is_circular),
    circular_radius_(geometry.circular_radius)
  {
    if (!grid.ready() || !field_ || !std::isfinite(margin_) || margin_ < 0 ||
      !std::isfinite(trust_region_) || trust_region_ <= 0 ||
      grid.geometry().width < 3 || grid.geometry().height < 3)
    {throw std::invalid_argument("Footprint 避障需要有效的地图快照、车体轮廓及安全余量");}
    // 已配对的动态几何完整包含在 fused_obstacles；仅不配对时额外查询最新层。
    // 这避免每个预测面片对同一批点云重复做栅格投影，不改变碰撞几何。
    unpaired_dynamic_ = grid.dynamicObstacles() &&
      grid.derived().dynamic_version != grid.dynamicVersion();
    if (!unpaired_dynamic_) {
      occupied_rows_.resize(field_->geometry.height);
      occupied_row_built_.assign(field_->geometry.height, 0);
    }
  }

  double vertexExtent() const {return vertex_extent_;}

  // 返回连续扫掠轮廓到闭障碍栅格的保守净空，截断仅影响评分。
  double clearance(const State & a, const State & b, double cap = 1.0) const
  {
    if (!finite(a) || !finite(b)) {throw std::runtime_error("净空计算收到无效运动");}
    const Point ca(a.x, a.y), cb(b.x, b.y);
    const Point mid = 0.5 * (ca + cb);
    const double half_len = 0.5 * (cb - ca).norm();
    if (edtSafe(mid, vertex_extent_ + half_len, cap)) {return cap - margin_;}

    double result = cap;
    const auto & g = field_->geometry;
    const double res = g.resolution;
    const double map_max_x = g.origin_x + g.width * res;
    const double map_max_y = g.origin_y + g.height * res;

    if (is_circular_) {
      const Point lower_bb = ca.cwiseMin(cb);
      const Point upper_bb = ca.cwiseMax(cb);
      result = std::min({result,
        lower_bb.x() - circular_radius_ - g.origin_x,
        lower_bb.y() - circular_radius_ - g.origin_y,
        map_max_x - (upper_bb.x() + circular_radius_),
        map_max_y - (upper_bb.y() + circular_radius_)});
      visitObstaclesBox(lower_bb, upper_bb, circular_radius_ + cap, [&](int x, int y) {
          const Point lower(g.origin_x + x * res, g.origin_y + y * res);
          const double d = std::sqrt(
            collision_geometry::segmentToSquare(ca, cb, lower, res).squared_distance) -
            circular_radius_;
          result = std::min(result, d);
          return true;
        });
      return result - margin_;
    }

    const std::vector<MotionVertex> vertices{{ca, a.yaw, 0}, {ca, a.yaw, 1}};
    if (!patches(vertices, motionCommand(a, b, 1), [&](const Patch & patch, const auto &) {
      Point lower_bb = patch.body.front(), upper_bb = lower_bb;
      for (const auto & p : patch.body) {
        lower_bb = lower_bb.cwiseMin(p);
        upper_bb = upper_bb.cwiseMax(p);
      }
      result = std::min({result,
        lower_bb.x() - g.origin_x, lower_bb.y() - g.origin_y,
        map_max_x - upper_bb.x(), map_max_y - upper_bb.y()});
      return visitObstaclesBox(lower_bb, upper_bb, cap, [&](int x, int y) {
        const Point lower(g.origin_x + x * res, g.origin_y + y * res);
        result = std::min(result, std::sqrt(collision_geometry::square(
          patch.body, lower, res).squared_distance) - patch.error);
        return true;
      });
    })) {throw std::runtime_error("净空计算收到无效运动");}
    return result - margin_;
  }

  float getDistance(double x, double y) const
  {
    map_server::DistanceSample value;
    if (!map_server::sampleDistance(*field_, x, y, value)) {throw std::out_of_range("无法在该位置查询有效障碍距离");}
    return value.distance;
  }
  Eigen::Vector2d getGradient(double x, double y) const
  {
    map_server::DistanceSample value;
    if (!map_server::sampleDistance(*field_, x, y, value)) {throw std::out_of_range("无法在该位置查询有效距离梯度");}
    return {value.dx, value.dy};
  }

  bool sample(const Eigen::Vector2d & position, CostLinearization & result) const
  {
    return sample(position, -1.0, result, 0.0, 0.0, 0.0);
  }

  // 时空联合采样：preview_t < 0 仅采静态基础 EDT；
  // preview_t >= 0 时额外叠加 MOVING 目标的阻尼 CA 预测距离惩罚、velocity_delta 提前侧移势场及动态分离平面。
  bool sample(
    const Eigen::Vector2d & position,
    double preview_t,
    CostLinearization & result,
    double dynamic_cost_scale = 1.0,
    double velocity_field_scale = 0.6,
    double dynamic_margin = 0.08,
    const map_server::VelocityFieldGenerator * velocity_field = nullptr) const
  {
    map_server::DistanceSample value;
    if (!map_server::sampleDistance(*field_, position.x(), position.y(), value)) {return false;}
    const auto penalty = map_server::distancePenalty(value.distance, field_->robot_radius_m,
      field_->inflation_radius_m, field_->cost_scaling_factor);
    result.position = position;
    result.cost = penalty.cost;
    result.gradient = penalty.derivative * Eigen::Vector2d(value.dx, value.dy);
    result.dynamic_cost = 0.0;
    result.dynamic_gradient.setZero();
    result.safety_planes.clear();

    const auto dynamic = grid_.dynamicObstacles();
    if (preview_t >= 0.0 && dynamic && !dynamic->tracks.empty())
    {
      const double robot_r = field_->robot_radius_m + std::max(0.0, dynamic_margin);
      const double infl_r = std::max(robot_r + 0.15, field_->inflation_radius_m + std::max(0.0, dynamic_margin));
      const double hard_robot_r = std::max(field_->robot_radius_m, vertex_extent_) + margin_;
      // 与静态 samplePatches 一致，为 QP 平面加 2 mm 数值余量，覆盖 dt 离散步间弦误差。
      constexpr double kDynamicPlaneBuffer = 0.002;

      for (const auto & track : dynamic->tracks) {
        if (track.state != map_server::TrackState::MOVING) {
          continue;
        }
        const Eigen::Vector2d pred_pos = track.predictPosition(preview_t);
        const double pred_r = track.predictRadius(preview_t);
        const Eigen::Vector2d diff = position - pred_pos;
        const double center_dist = diff.norm();
        Eigen::Vector2d normal(1.0, 0.0);
        if (center_dist > 1e-4) {
          normal = diff / center_dist;
        } else if (track.velocity.norm() > 1e-4) {
          // 正好重合时沿目标速度法向推开，避免零梯度死锁。
          const Eigen::Vector2d u = track.velocity.normalized();
          normal = Eigen::Vector2d(-u.y(), u.x());
        }
        const double surface_dist = std::max(0.0, center_dist - pred_r);
        if (dynamic_cost_scale > 0.0) {
          const auto dyn_pen = map_server::distancePenalty(
            surface_dist, robot_r, infl_r, field_->cost_scaling_factor);
          if (dyn_pen.cost > 0.0) {
            result.dynamic_cost += dynamic_cost_scale * dyn_pen.cost;
            result.dynamic_gradient += dynamic_cost_scale * dyn_pen.derivative * normal;
          }
        }
        // 无条件为所有可能触及或已深入未来动态占区的步生成硬时空分离半平面；
        // MpcSolver 会针对深度穿透步自动放宽局部 Trust Region，确保硬约束绝不被静默跳过。
        const double required_dist = hard_robot_r + pred_r + kDynamicPlaneBuffer;
        const double reach = required_dist + std::sqrt(2.0) * trust_region_;
        if (center_dist < reach) {
          SafetyPlane plane;
          plane.normal = normal;
          plane.offset = normal.dot(pred_pos) + required_dist;
          plane.preview_time = 0.0;
          plane.origin_offset.setZero();
          result.safety_planes.push_back(plane);
        }
      }

      // 叠加非对称 velocity_delta 光滑方向势场，引导机器人在接触前提前平滑侧移绕到对手后方。
      if (velocity_field_scale > 0.0) {
        static const map_server::VelocityFieldGenerator kDefaultVelField{};
        const auto & vel_field = velocity_field ? *velocity_field : kDefaultVelField;
        const auto vf = vel_field.evaluatePoint(position, dynamic->tracks);
        if (vf.phi > 0.0 && vf.grad_phi.allFinite()) {
          result.dynamic_cost += velocity_field_scale * vf.phi;
          result.dynamic_gradient += velocity_field_scale * vf.grad_phi;
        }
      }
    }

    return std::isfinite(result.cost) && result.gradient.allFinite() &&
      std::isfinite(result.dynamic_cost) && result.dynamic_gradient.allFinite();
  }

  bool sampleMotion(
    const State & a,
    const State & b,
    double dt,
    std::vector<SafetyPlane> & planes,
    const std::unordered_set<size_t> * initial_contacts = nullptr) const
  {
    RecoveryTimer timer(RecoveryMetric::SAMPLE_MOTION);
    planes.clear();
    if (!std::isfinite(dt) || dt <= 0 || !finite(a) || !finite(b)) {return false;}
    const auto command = motionCommand(a, b, dt);
    const std::vector<MotionVertex> vertices{{{a.x, a.y}, a.yaw, 0}, {{a.x, a.y}, a.yaw, dt}};
    const size_t before = active_recovery_profile ? active_recovery_profile->obstacle_candidates : 0;
    const bool valid = samplePatches(vertices, command, {a.x, a.y}, dt, planes, initial_contacts);
    if (auto * profile = active_recovery_profile) {
      const size_t visited = profile->obstacle_candidates - before;
      profile->sample_obstacles += visited;
      profile->sample_obstacles_max = std::max(profile->sample_obstacles_max, visited);
      profile->sample_planes += planes.size();
      profile->sample_planes_max = std::max(profile->sample_planes_max, planes.size());
    }
    return valid;
  }

  bool sampleEnvelope(
    const State & observed,
    const Control & command,
    double delay,
    double period,
    double dt,
    std::vector<SafetyPlane> & planes,
    const std::unordered_set<size_t> * initial_contacts = nullptr) const
  {
    RecoveryTimer timer(RecoveryMetric::SAMPLE_ENVELOPE);
    planes.clear();
    const auto vertices = envelopeVertices(observed, delay, period);
    const Eigen::Vector2d delayed = Eigen::Vector2d(observed.x, observed.y) +
      delay * Eigen::Vector2d(observed.vx, observed.vy);
    return samplePatches(vertices, command, delayed, dt, planes, initial_contacts);
  }

  // 返回实际轮廓接触的唯一障碍栅格数；无效位姿或越界返回 -1。
  int collisionCellCount(const State & pose,
    std::unordered_set<size_t> * contact_cells = nullptr) const
  {
    RecoveryTimer timer(RecoveryMetric::COLLISION);
    if (contact_cells) {contact_cells->clear();}
    if (!finite(pose)) {return -1;}
    if (edtSafe(Point(pose.x, pose.y), vertex_extent_, margin_)) {return 0;}
    // 缓存仅属于本对象冻结的地图和轮廓，使用精确坐标键，不进行近似匹配。
    const std::array<double, 3> key{{pose.x, pose.y, is_circular_ ? 0.0 : pose.yaw}};
    const auto cached = collision_cache_.find(key);
    if (cached != collision_cache_.end()) {
      if (active_recovery_profile) {++active_recovery_profile->collision_cache_hits;}
      if (contact_cells) {
        contact_cells->insert(cached->second.begin(), cached->second.end());
      }
      return static_cast<int>(cached->second.size());
    }
    const auto & g = field_->geometry;
    const double res = g.resolution;
    std::vector<size_t> cells;
    bool valid = true;
    if (is_circular_) {
      const Point center(pose.x, pose.y);
      const double total_r = circular_radius_ + margin_;
      if (center.x() - total_r < g.origin_x || center.y() - total_r < g.origin_y ||
        center.x() + total_r >= g.origin_x + g.width * res ||
        center.y() + total_r >= g.origin_y + g.height * res)
      {
        valid = false;
      } else {
        const double total_r2 = total_r * total_r;
        valid = visitObstaclesBox(center, center, total_r, [&](int x, int y) {
            const Point lower(g.origin_x + x * res, g.origin_y + y * res);
            if (collision_geometry::pointToSquare(center, lower, res).squared_distance <= total_r2) {
              cells.push_back(static_cast<size_t>(y) * g.width + x);
            }
            return true;
          });
      }
    } else {
      const std::vector<MotionVertex> vertices{
        {{pose.x, pose.y}, pose.yaw, 0}, {{pose.x, pose.y}, pose.yaw, 1}};
      valid = patches(vertices, Control{}, [&](const Patch & patch, const auto &) {
          Point lower_bb = patch.body.front(), upper_bb = lower_bb;
          for (const auto & p : patch.body) {
            lower_bb = lower_bb.cwiseMin(p);
            upper_bb = upper_bb.cwiseMax(p);
          }
          if (lower_bb.x() - margin_ < g.origin_x || lower_bb.y() - margin_ < g.origin_y ||
            upper_bb.x() + margin_ >= g.origin_x + g.width * res ||
            upper_bb.y() + margin_ >= g.origin_y + g.height * res)
          {return false;}
          const double margin2 = margin_ * margin_;
          return visitObstaclesBox(lower_bb, upper_bb, margin_, [&](int x, int y) {
              const Point lower(g.origin_x + x * res, g.origin_y + y * res);
              if (collision_geometry::square(patch.body, lower, res).squared_distance <= margin2) {
                cells.push_back(static_cast<size_t>(y) * g.width + x);
              }
              return true;
            });
        });
    }
    if (!valid) {return -1;}
    if (cells.size() > 1) {
      std::sort(cells.begin(), cells.end());
      cells.erase(std::unique(cells.begin(), cells.end()), cells.end());
    }
    if (contact_cells) {contact_cells->insert(cells.begin(), cells.end());}
    const int count = static_cast<int>(cells.size());
    // 限制每个冻结查询对象的内存，不缓存无效位姿；命中与否不影响判断。
    if (collision_cache_.size() < 512) {collision_cache_.emplace(key, std::move(cells));}
    return count;
  }

  // 采样检查趋势，并用连续扫掠阻止采样点之间接触新的栅格。
  bool checkEscapeMotion(const State & start, const State & end,
    const std::unordered_set<size_t> * initial_contacts = nullptr) const
  {
    RecoveryTimer timer(RecoveryMetric::ESCAPE);
    if (!finite(start) || !finite(end)) {return false;}
    const Point ca(start.x, start.y), cb(end.x, end.y);
    const Point mid = 0.5 * (ca + cb);
    const double half_len = 0.5 * (cb - ca).norm();
    if (edtSafe(mid, vertex_extent_ + half_len, margin_)) {return true;}

    std::unordered_set<size_t> local_contacts;
    int last_count = collisionCellCount(start, &local_contacts);
    if (last_count < 0) {return false;}
    const auto & allowed = initial_contacts ? *initial_contacts : local_contacts;
    for (const auto cell : local_contacts) {
      if (!allowed.count(cell)) {return false;}
    }
    const double distance = std::hypot(end.x - start.x, end.y - start.y) +
      vertex_extent_ * std::abs(end.yaw - start.yaw);
    const double count = std::ceil(distance / std::min(0.025, field_->geometry.resolution * 0.5));
    if (!std::isfinite(count) || count > 10000) {return false;}
    const int steps = std::max(1, static_cast<int>(count));
    State previous = start;
    bool escaped = (last_count == 0);
    try {
      for (int i = 1; i <= steps; ++i) {
        const double t = static_cast<double>(i) / steps;
        State pose = start;
        pose.x += (end.x - start.x) * t;
        pose.y += (end.y - start.y) * t;
        pose.yaw += (end.yaw - start.yaw) * t;
        const int contacts = collisionCellCount(pose);
        if (contacts < 0) {return false;}
        if (escaped && contacts > 0) {return false;}
        // 允许在初始冻结接触面（含定位抖动边界）内平滑脱离，禁止碰触任何新障碍或脱离后二次碰撞。
        checkMotion(previous, pose, "Recovery 连续脱困检查", escaped ? nullptr : &allowed);
        if (contacts == 0) {escaped = true;}
        previous = pose;
      }
    } catch (const std::runtime_error &) {return false;}
    return true;
  }

  // 覆盖 [0, delay] 的执行延迟；每条时间有序分支都不能恶化接触。
  void checkEscapeEnvelope(const State & observed, const Control & command,
    double delay, double period, const std::unordered_set<size_t> & contacts) const
  {
    checkEnvelope(observed, command, delay, period, "Recovery 指令延迟包络", &contacts);
    const double travel = delay * (std::hypot(observed.vx, observed.vy) +
      std::hypot(command.vx, command.vy) + vertex_extent_ *
      (std::abs(observed.omega) + std::abs(command.omega)));
    const double count = std::ceil(travel / std::min(0.025, field_->geometry.resolution * 0.5));
    if (!std::isfinite(count) || count > 10000) {
      throw std::runtime_error("Recovery 延迟检查超出预算");
    }
    const int steps = std::max(1, static_cast<int>(count));
    for (int i = 0; i <= steps; ++i) {
      const double latency = delay * i / steps;
      State delayed = observed;
      delayed.x += observed.vx * latency;
      delayed.y += observed.vy * latency;
      delayed.yaw += observed.omega * latency;
      State held = delayed;
      held.x += command.vx * (delay + period - latency);
      held.y += command.vy * (delay + period - latency);
      held.yaw += command.omega * (delay + period - latency);
      if (!checkEscapeMotion(observed, delayed, &contacts) ||
        !checkEscapeMotion(delayed, held, &contacts))
      {throw std::runtime_error("Recovery 延迟或指令保持期间接触恶化");}
    }
  }

  // 先保持当前速度等待停车命令生效，再按保守减速度制动；同时覆盖实际转动。
  void checkBrakingMotion(const State & start, double latency, double braking,
    double alpha, const std::unordered_set<size_t> & contacts) const
  {
    RecoveryTimer timer(RecoveryMetric::BRAKING);
    if (!Eigen::Vector3d(start.vx, start.vy, start.omega).allFinite() ||
      !std::isfinite(latency) || latency < 0 || !std::isfinite(braking) || braking <= 0 ||
      !std::isfinite(alpha) || alpha <= 0)
    {throw std::runtime_error("Recovery 制动参数无效");}
    const double speed = std::hypot(start.vx, start.vy);
    const double duration = latency + std::max(speed / braking, std::abs(start.omega) / alpha);
    const double travel = duration * (speed + vertex_extent_ * std::abs(start.omega));
    const double count = std::ceil(travel / std::min(0.025, field_->geometry.resolution * 0.5));
    if (!std::isfinite(count) || count > 10000) {
      throw std::runtime_error("Recovery 制动检查超出预算");
    }
    const int steps = std::max(1, static_cast<int>(count));
    const auto distance = [latency](double t, double velocity, double acceleration) {
        const double coast = std::min(t, latency);
        const double brake = std::min(std::max(0.0, t - latency), std::abs(velocity) / acceleration);
        return velocity * coast + std::copysign(std::abs(velocity) * brake -
          0.5 * acceleration * brake * brake, velocity);
      };
    State previous = start;
    for (int i = 1; i <= steps; ++i) {
      const double t = duration * i / steps;
      State pose = start;
      const double translation = distance(t, speed, braking);
      if (speed > 0) {
        pose.x += start.vx / speed * translation;
        pose.y += start.vy / speed * translation;
      }
      pose.yaw += distance(t, start.omega, alpha);
      if (!checkEscapeMotion(previous, pose, &contacts)) {
        throw std::runtime_error("Recovery 惯性制动接触恶化");
      }
      // 平移和转动的制动时长不同，矩形参数包络覆盖两者的全部组合。
      const std::vector<MotionVertex> vertices{
        {{previous.x, previous.y}, previous.yaw, 0},
        {{pose.x, pose.y}, previous.yaw, 0},
        {{pose.x, pose.y}, pose.yaw, 0},
        {{previous.x, previous.y}, pose.yaw, 0}};
      checkPatches(vertices, Control{}, "Recovery 制动连续包络",
        collisionCellCount(previous) > 0 ? &contacts : nullptr);
      previous = pose;
    }
  }

  // 独立连续时空碰撞校验：验证自车预测运动段 [a->b] 在时间段 [t_a, t_b] 内
  // 与所有 MOVING 目标的阻尼 CA 预测轨迹不发生连续时空交叠。
  void checkDynamicMotion(
    const State & a,
    const State & b,
    double t_a,
    double t_b,
    const std::string & stage) const
  {
    const auto dynamic = grid_.dynamicObstacles();
    if (!dynamic || dynamic->tracks.empty()) {return;}
    if (!finite(a) || !finite(b) || !std::isfinite(t_a) || !std::isfinite(t_b) ||
      t_a < 0.0 || t_b < t_a)
    {
      throw std::runtime_error(stage + "：动态时空检查收到无效状态或时间区间");
    }
    const double hard_robot_r = std::max(field_->robot_radius_m, vertex_extent_) + margin_;
    const Point pa(a.x, a.y), pb(b.x, b.y);
    const Point dp = pb - pa;
    for (const auto & track : dynamic->tracks) {
      if (track.state != map_server::TrackState::MOVING) {
        continue;
      }
      const Point obs_a = track.predictPosition(t_a);
      const Point obs_b = track.predictPosition(t_b);
      const Point r0 = pa - obs_a;
      const Point v_rel = dp - (obs_b - obs_a);
      const double v_sq = v_rel.squaredNorm();
      const double s = (v_sq > 1e-18) ? std::clamp(-r0.dot(v_rel) / v_sq, 0.0, 1.0) : 0.0;
      const double min_dist = (r0 + s * v_rel).norm();
      const double t_star = t_a + s * (t_b - t_a);
      const double required = hard_robot_r + track.predictRadius(t_star);
      if (min_dist <= required) {
        throw FootprintObstacleViolation(
          stage + "：与动态目标 ID=" + std::to_string(track.id) +
          " 在未来时刻 t=" + std::to_string(t_star) +
          " 秒存在时空碰撞风险，最小中心距=" + std::to_string(min_dist) +
          " 米，安全距离要求=" + std::to_string(required) + " 米");
      }
    }
  }

  // 覆盖 [0, delay] 延迟段与 [delay, delay + period] 指令保持段的动态目标时空碰撞校验。
  void checkDynamicEnvelope(
    const State & observed,
    const Control & command,
    double delay,
    double period,
    const std::string & stage) const
  {
    const auto dynamic = grid_.dynamicObstacles();
    if (!dynamic || dynamic->tracks.empty()) {return;}
    if (!finite(observed) || !Eigen::Vector3d(observed.vx, observed.vy, observed.omega).allFinite() ||
      !Eigen::Vector3d(command.vx, command.vy, command.omega).allFinite() ||
      !std::isfinite(delay) || delay < 0.0 || !std::isfinite(period) || period <= 0.0)
    {
      throw std::invalid_argument("动态延迟时空安全检查参数无效");
    }
    constexpr int kDelaySamples = 4;
    const int steps = (delay > 1e-6) ? kDelaySamples : 0;
    for (int i = 0; i <= steps; ++i) {
      const double latency = (steps > 0) ? (delay * static_cast<double>(i) / steps) : 0.0;
      State delayed = observed;
      delayed.x += observed.vx * latency;
      delayed.y += observed.vy * latency;
      delayed.yaw += observed.omega * latency;
      if (latency > 1e-6) {
        checkDynamicMotion(observed, delayed, 0.0, latency, stage);
      }
      const double hold_duration = delay + period - latency;
      State held = delayed;
      held.x += command.vx * hold_duration;
      held.y += command.vy * hold_duration;
      held.yaw += command.omega * hold_duration;
      checkDynamicMotion(delayed, held, latency, delay + period, stage);
    }
  }

  // 正常行驶分支显式制动包络检查：验证自车在 latency 反应延迟后按保守减速度制动至停稳的全过程，
  // 同时覆盖静态轮廓连续扫掠与移动障碍阻尼 CA 预测时空碰撞。
  void checkNormalBrakingMotion(
    const State & start,
    double latency,
    double braking,
    double alpha,
    double start_time,
    const std::string & stage) const
  {
    if (!finite(start) || !Eigen::Vector3d(start.vx, start.vy, start.omega).allFinite() ||
      !std::isfinite(latency) || latency < 0.0 || !std::isfinite(braking) || braking <= 0.0 ||
      !std::isfinite(alpha) || alpha <= 0.0 || !std::isfinite(start_time) || start_time < 0.0)
    {
      throw std::invalid_argument(stage + "：正常制动包络参数无效");
    }
    const double speed = std::hypot(start.vx, start.vy);
    const double omega_abs = std::abs(start.omega);
    if (speed < 0.10 && omega_abs < 0.10) {
      return;
    }
    const double stop_time = std::max(speed / braking, omega_abs / alpha);
    const double duration = latency + stop_time;
    const double travel = speed * latency + 0.5 * speed * speed / braking +
      vertex_extent_ * (omega_abs * latency + 0.5 * omega_abs * omega_abs / alpha);
    // 兼顾计算效率与安全性：每步弧长约 0.12 m（最多 32 步），由连续扫掠 checkMotion 覆盖步间几何。
    const int steps = std::clamp(
      static_cast<int>(std::ceil(travel / 0.12)), 2, 32);
    const auto distance = [latency](double t, double velocity, double decel) {
        const double coast = std::min(t, latency);
        const double brake = std::min(std::max(0.0, t - latency), std::abs(velocity) / decel);
        return velocity * coast + std::copysign(
          std::abs(velocity) * brake - 0.5 * decel * brake * brake, velocity);
      };
    State previous = start;
    double prev_t = start_time;
    for (int i = 1; i <= steps; ++i) {
      const double local_t = duration * static_cast<double>(i) / static_cast<double>(steps);
      State pose = start;
      const double trans = distance(local_t, speed, braking);
      if (speed > 1e-9) {
        pose.x += (start.vx / speed) * trans;
        pose.y += (start.vy / speed) * trans;
      }
      pose.yaw += distance(local_t, start.omega, alpha);
      checkMotion(previous, pose, stage);
      const double cur_t = start_time + local_t;
      checkDynamicMotion(previous, pose, prev_t, cur_t, stage);
      previous = pose;
      prev_t = cur_t;
    }
  }

  void checkPose(const State & state, const std::string & stage) const
  {
    checkMotion(state, state, stage);
  }

  void checkMotion(
    const State & a,
    const State & b,
    const std::string & stage,
    const std::unordered_set<size_t> * allowed_contacts = nullptr) const
  {
    RecoveryTimer timer(RecoveryMetric::MOTION);
    if (!finite(a) || !finite(b)) {throw std::runtime_error("Footprint 检查收到无效位姿");}
    const std::vector<MotionVertex> vertices{{{a.x, a.y}, a.yaw, 0}, {{a.x, a.y}, a.yaw, 1}};
    checkPatches(vertices, motionCommand(a, b, 1), stage, allowed_contacts);
  }
  void checkEnvelope(
    const State & observed,
    const Control & command,
    double delay,
    double period,
    const std::string & stage,
    const std::unordered_set<size_t> * allowed_contacts = nullptr) const
  {
    checkPatches(envelopeVertices(observed, delay, period), command, stage, allowed_contacts);
  }

private:
  using Point = collision_geometry::Point;
  struct MotionVertex
  {
    Point origin;
    double heading, time;
  };
  struct Patch
  {
    std::vector<MotionVertex> vertices;
    std::vector<Point> body;
    double error{0};
  };
  struct SectorPlaneFilter
  {
    static constexpr int kSectors = 24;
    struct VertexSlot
    {
      std::array<int, kSectors> index;
      std::array<double, kSectors> best_slack;
      VertexSlot()
      {
        index.fill(-1);
        best_slack.fill(std::numeric_limits<double>::infinity());
      }
    };

    static int sectorOf(const Point & normal)
    {
      constexpr double kTwoPi = 6.28318530717958647692;
      double angle = std::atan2(normal.y(), normal.x());
      if (angle < 0.0) {angle += kTwoPi;}
      int bucket = static_cast<int>(angle * (kSectors / kTwoPi));
      if (bucket >= kSectors) {bucket = kSectors - 1;}
      if (bucket < 0) {bucket = 0;}
      return bucket;
    }

    static void insert(
      std::vector<SafetyPlane> & planes,
      VertexSlot & slot,
      const Point & center,
      const SafetyPlane & plane)
    {
      RecoveryTimer metric_timer(RecoveryMetric::APPEND);
      const int sector = sectorOf(plane.normal);
      const double slack = plane.normal.dot(center) - plane.offset;
      if (active_recovery_profile) {++active_recovery_profile->plane_comparisons;}
      if (slot.index[static_cast<size_t>(sector)] < 0) {
        slot.index[static_cast<size_t>(sector)] = static_cast<int>(planes.size());
        slot.best_slack[static_cast<size_t>(sector)] = slack;
        planes.push_back(plane);
      } else {
        if (active_recovery_profile) {++active_recovery_profile->plane_duplicates;}
        if (slack < slot.best_slack[static_cast<size_t>(sector)]) {
          slot.best_slack[static_cast<size_t>(sector)] = slack;
          planes[static_cast<size_t>(slot.index[static_cast<size_t>(sector)])] = plane;
        }
      }
    }
  };

  static bool finite(const State & s)
  {return Eigen::Vector3d(s.x, s.y, s.yaw).allFinite();}
  static Point rotate(const Point & p, double yaw)
  {
    const double c = std::cos(yaw), s = std::sin(yaw);
    return {c * p.x() - s * p.y(), s * p.x() + c * p.y()};
  }
  static MotionVertex midpoint(const MotionVertex & a, const MotionVertex & b)
  {return {0.5 * (a.origin + b.origin), 0.5 * (a.heading + b.heading), 0.5 * (a.time + b.time)};}
  static Control motionCommand(const State & a, const State & b, double duration)
  {return {(b.x - a.x) / duration, (b.y - a.y) / duration, (b.yaw - a.yaw) / duration};}
  static std::vector<MotionVertex> envelopeVertices(const State & s, double delay, double period)
  {
    if (!finite(s) || !Eigen::Vector3d(s.vx, s.vy, s.omega).allFinite() ||
      !std::isfinite(delay) || delay < 0 || !std::isfinite(period) || period <= 0)
    {throw std::invalid_argument("延迟 Footprint 安全检查参数无效");}
    const Point origin(s.x, s.y), delayed = origin + delay * Point(s.vx, s.vy);
    return {{origin, s.yaw, 0}, {origin, s.yaw, delay + period},
      {delayed, s.yaw + delay * s.omega, period}, {delayed, s.yaw + delay * s.omega, 0}};
  }

  bool edtSafe(const Point & center, double bound_radius, double query_margin) const
  {
    if (unpaired_dynamic_) {return false;}
    map_server::DistanceSample sample;
    if (!map_server::sampleDistance(*field_, center.x(), center.y(), sample)) {return false;}
    // 双线性插值误差 (<= sqrt(2)/2*res) + 障碍栅格半对角线 (sqrt(2)/2*res) = sqrt(2)*res，
    // 叠加浮点余量与非圆形旋转线性化最大误差界，保证绝不漏检近障碍或地图边界。
    const double rot_err = is_circular_ ? 0.0 : (vertex_extent_ * 0.05 * 0.05 / 8.0);
    const double safe_threshold = bound_radius + query_margin + rot_err +
      std::sqrt(2.0) * field_->geometry.resolution + 1e-4;
    return static_cast<double>(sample.distance) > safe_threshold;
  }

  // 平移是精确仿射映射；旋转的线性插值误差由 |顶点|*角度跨度^2/8 保守覆盖。
  // vertex_extent_ 只用于这个微小插值误差界，不作为车体碰撞圆半径。
  template<typename Visitor>
  bool patches(const std::vector<MotionVertex> & vertices, const Control & command,
    const Visitor & visitor) const
  {
    if (!Eigen::Vector3d(command.vx, command.vy, command.omega).allFinite()) {return false;}
    std::vector<std::vector<MotionVertex>> pending{vertices};
    size_t work = 0;
    while (!pending.empty()) {
      if (++work > 65536) {throw std::runtime_error("Footprint 转动检查超出计算预算，拒绝控制");}
      auto current = std::move(pending.back()); pending.pop_back();
      double span = 0; size_t first = 0, second = 0;
      for (size_t i = 0; i < current.size(); ++i) {
        for (size_t j = i + 1; j < current.size(); ++j) {
          const double delta = std::abs(current[i].heading - current[j].heading +
            command.omega * (current[i].time - current[j].time));
          if (delta > span) {span = delta; first = i; second = j;}
        }
      }
      if (span > 0.05) {
        if (current.size() == 4) {
          pending.push_back({current[0], current[1], current[2]});
          pending.push_back({current[0], current[2], current[3]});
        } else if (current.size() == 2) {
          const auto middle = midpoint(current[0], current[1]);
          pending.push_back({current[0], middle}); pending.push_back({middle, current[1]});
        } else {
          const size_t other = 3 - first - second;
          const auto middle = midpoint(current[first], current[second]);
          pending.push_back({current[first], middle, current[other]});
          pending.push_back({middle, current[second], current[other]});
        }
        continue;
      }
      for (const auto & part : parts_) {
        Patch patch;
        patch.vertices = current;
        patch.error = vertex_extent_ * span * span / 8.0;
        patch.body.reserve(current.size() * part.size());
        for (const auto & v : current) {
          const Point center = v.origin + v.time * Point(command.vx, command.vy);
          const double angle = v.heading + v.time * command.omega;
          const double ca = std::cos(angle), sa = std::sin(angle);
          for (const auto & p : part) {
            patch.body.emplace_back(
              center.x() + ca * p.x() - sa * p.y(),
              center.y() + sa * p.x() + ca * p.y());
          }
        }
        patch.body = collision_geometry::hull(std::move(patch.body));
        if (!visitor(patch, part)) {return false;}
      }
    }
    return true;
  }

  static double minimumProjection(const std::vector<Point> & part, const Point & normal, double yaw)
  {
    RecoveryTimer metric_timer(RecoveryMetric::PROJECTION);
    double value = std::numeric_limits<double>::infinity();
    const Point local_normal = rotate(normal, -yaw);
    for (const auto & p : part) {value = std::min(value, local_normal.dot(p));}
    return value;
  }

  bool samplePatches(
    const std::vector<MotionVertex> & vertices,
    const Control & command,
    const Point & base,
    double dt,
    std::vector<SafetyPlane> & planes,
    const std::unordered_set<size_t> * initial_contacts = nullptr) const
  {
    if (!Eigen::Vector3d(command.vx, command.vy, command.omega).allFinite() || vertices.empty()) {
      return false;
    }
    const Point cmd_vel(command.vx, command.vy);
    std::vector<Point> centers;
    centers.reserve(vertices.size());
    Point centroid(0.0, 0.0);
    for (const auto & v : vertices) {
      const Point c = v.origin + v.time * cmd_vel;
      centers.push_back(c);
      centroid += c;
    }
    centroid /= static_cast<double>(centers.size());
    double max_center_dist = 0.0;
    for (const auto & c : centers) {
      max_center_dist = std::max(max_center_dist, (c - centroid).norm());
    }
    const double base_margin = margin_ + (initial_contacts ? 0.0 : 0.001);
    const double base_reach = base_margin + std::sqrt(2.0) * trust_region_;
    if (edtSafe(centroid, vertex_extent_ + max_center_dist, base_reach)) {
      return true;
    }

    const auto & g = field_->geometry;
    const double res = g.resolution;
    const double map_max_x = g.origin_x + g.width * res;
    const double map_max_y = g.origin_y + g.height * res;

    if (is_circular_) {
      const double margin = base_margin;
      const double reach = base_reach;
      const double total_reach = circular_radius_ + reach;
      const double total_reach2 = total_reach * total_reach;
      Point lower_bb = centers.front(), upper_bb = lower_bb;
      for (const auto & c : centers) {
        lower_bb = lower_bb.cwiseMin(c);
        upper_bb = upper_bb.cwiseMax(c);
      }
      std::vector<SectorPlaneFilter::VertexSlot> slots(vertices.size());
      const auto add_circular = [&](const Point & normal, double obstacle_projection) {
          const double offset = obstacle_projection + margin + circular_radius_;
          for (size_t vi = 0; vi < vertices.size(); ++vi) {
            SectorPlaneFilter::insert(planes, slots[vi], centers[vi],
              {normal, offset, vertices[vi].time - dt, vertices[vi].origin - base});
          }
        };
      if (lower_bb.x() - g.origin_x <= total_reach) {add_circular({1, 0}, g.origin_x);}
      if (map_max_x - upper_bb.x() <= total_reach) {add_circular({-1, 0}, -map_max_x);}
      if (lower_bb.y() - g.origin_y <= total_reach) {add_circular({0, 1}, g.origin_y);}
      if (map_max_y - upper_bb.y() <= total_reach) {add_circular({0, -1}, -map_max_y);}

      const bool is_segment = (centers.size() == 2);
      std::vector<Point> center_hull;
      if (!is_segment) {
        center_hull = collision_geometry::hull(centers);
      }
      return visitObstaclesBox(lower_bb, upper_bb, total_reach, [&](int x, int y) {
          if (initial_contacts) {
            const size_t index = static_cast<size_t>(y) * g.width + x;
            if (initial_contacts->count(index) > 0) {return true;}
          }
          const Point lower(g.origin_x + x * res, g.origin_y + y * res);
          auto separation = is_segment ?
            collision_geometry::segmentToSquare(centers[0], centers[1], lower, res) :
            collision_geometry::square(center_hull, lower, res);
          if (separation.squared_distance > total_reach2) {return true;}
          if (separation.squared_distance < 1e-20) {
            separation = collision_geometry::pointToSquare(centers[0], lower, res);
          }
          if (separation.squared_distance < 1e-20) {return false;}
          const Point normal = (separation.polygon - separation.obstacle).normalized();
          const double support = normal.dot(lower) + res *
            (std::max(0.0, normal.x()) + std::max(0.0, normal.y()));
          add_circular(normal, support);
          return true;
        });
    }

    return patches(vertices, command, [&](const Patch & patch, const std::vector<Point> & part) {
        // Recovery 刚脱离时仍可能处于 1mm 内；不能用普通求解器的额外数值缓冲
        // 拒绝已经满足真实安全余量且正在远离的起点。最终连续几何检查仍保留。
        const double margin = margin_ + patch.error + (initial_contacts ? 0.0 : 0.001);
        const double reach = margin + std::sqrt(2.0) * trust_region_;
        const double reach2 = reach * reach;
        Point lower_bb = patch.body.front(), upper_bb = lower_bb;
        for (const auto & p : patch.body) {
          lower_bb = lower_bb.cwiseMin(p);
          upper_bb = upper_bb.cwiseMax(p);
        }
        std::vector<Point> vertex_centers;
        vertex_centers.reserve(patch.vertices.size());
        for (const auto & v : patch.vertices) {
          vertex_centers.push_back(v.origin + v.time * cmd_vel);
        }
        std::vector<SectorPlaneFilter::VertexSlot> slots(patch.vertices.size());
        const auto add = [&](const Point & normal, double obstacle_projection) {
            for (size_t vi = 0; vi < patch.vertices.size(); ++vi) {
              const auto & vertex = patch.vertices[vi];
              const double yaw = vertex.heading + vertex.time * command.omega;
              SectorPlaneFilter::insert(planes, slots[vi], vertex_centers[vi],
                {normal, obstacle_projection + margin - minimumProjection(part, normal, yaw),
                  vertex.time - dt, vertex.origin - base});
            }
          };
        // 仅当距地图边界不超过 reach 时添加边界平面，避免每步产生冗余约束行。
        if (lower_bb.x() - g.origin_x <= reach) {add({1, 0}, g.origin_x);}
        if (map_max_x - upper_bb.x() <= reach) {add({-1, 0}, -map_max_x);}
        if (lower_bb.y() - g.origin_y <= reach) {add({0, 1}, g.origin_y);}
        if (map_max_y - upper_bb.y() <= reach) {add({0, -1}, -map_max_y);}

        std::vector<Point> anchor;
        return visitObstaclesBox(lower_bb, upper_bb, reach, [&](int x, int y) {
            // Recovery：初始已经接触的障碍栅格, 暂时不生成分离平面
            if (initial_contacts) {
              const size_t index = static_cast<size_t>(y) * g.width + x;
              if (initial_contacts->count(index) > 0) {return true;}
            }
            const Point lower(g.origin_x + x * res, g.origin_y + y * res);
            auto separation = collision_geometry::square(patch.body, lower, res);
            if (separation.squared_distance > reach2) {return true;}
            if (separation.squared_distance < 1e-20) {
              // 种子移动区域穿过障碍时，从该段起始轮廓选择安全侧，仍由同一 Footprint 决定。
              if (anchor.empty()) {
                const auto & v = patch.vertices.front();
                const Point center = v.origin + v.time * cmd_vel;
                const double angle = v.heading + v.time * command.omega;
                const double ca = std::cos(angle), sa = std::sin(angle);
                anchor.reserve(part.size());
                for (const auto & p : part) {
                  anchor.emplace_back(
                    center.x() + ca * p.x() - sa * p.y(),
                    center.y() + sa * p.x() + ca * p.y());
                }
              }
              separation = collision_geometry::square(anchor, lower, res);
            }
            if (separation.squared_distance < 1e-20) {return false;}
            const Point normal = (separation.polygon - separation.obstacle).normalized();
            const double support = normal.dot(lower) + res *
              (std::max(0.0, normal.x()) + std::max(0.0, normal.y()));
            add(normal, support);
            return true;
          });
      });
  }

  void checkPatches(
    const std::vector<MotionVertex> & vertices,
    const Control & command,
    const std::string & stage,
    const std::unordered_set<size_t> * allowed_contacts = nullptr) const
  {
    if (!Eigen::Vector3d(command.vx, command.vy, command.omega).allFinite() || vertices.empty()) {
      throw std::runtime_error(stage + "：车体轮廓移动检查失败");
    }
    const Point cmd_vel(command.vx, command.vy);
    std::vector<Point> centers;
    centers.reserve(vertices.size());
    Point centroid(0.0, 0.0);
    for (const auto & v : vertices) {
      const Point c = v.origin + v.time * cmd_vel;
      centers.push_back(c);
      centroid += c;
    }
    centroid /= static_cast<double>(centers.size());
    double max_center_dist = 0.0;
    for (const auto & c : centers) {
      max_center_dist = std::max(max_center_dist, (c - centroid).norm());
    }
    if (edtSafe(centroid, vertex_extent_ + max_center_dist, margin_)) {
      return;
    }

    const auto & g = field_->geometry;
    const double res = g.resolution;
    const double map_max_x = g.origin_x + g.width * res;
    const double map_max_y = g.origin_y + g.height * res;

    if (is_circular_) {
      const double total_r = circular_radius_ + margin_;
      const double total_r2 = total_r * total_r;
      Point lower_bb = centers.front(), upper_bb = lower_bb;
      for (const auto & c : centers) {
        lower_bb = lower_bb.cwiseMin(c);
        upper_bb = upper_bb.cwiseMax(c);
      }
      if (lower_bb.x() - total_r < g.origin_x || lower_bb.y() - total_r < g.origin_y ||
        upper_bb.x() + total_r >= map_max_x || upper_bb.y() + total_r >= map_max_y)
      {
        throw std::runtime_error(stage + "：车体轮廓及安全余量超出地图范围");
      }
      const bool is_segment = (centers.size() == 2);
      std::vector<Point> center_hull;
      if (!is_segment) {
        center_hull = collision_geometry::hull(centers);
      }
      visitObstaclesBox(lower_bb, upper_bb, total_r, [&](int x, int y) {
          const Point lower(g.origin_x + x * res, g.origin_y + y * res);
          const auto separation = is_segment ?
            collision_geometry::segmentToSquare(centers[0], centers[1], lower, res) :
            collision_geometry::square(center_hull, lower, res);
          if (separation.squared_distance <= total_r2) {
            const size_t index = static_cast<size_t>(y) * g.width + x;
            if (allowed_contacts && allowed_contacts->count(index) > 0) {
              return true;
            }
            const double dist = std::max(0.0, std::sqrt(separation.squared_distance) - circular_radius_);
            throw FootprintObstacleViolation(stage + "：车体轮廓与" +
              std::string("障碍或未知栅格") +
              "相交或净空不足，轮廓间距=" + std::to_string(dist) +
              "米，安全余量=" + std::to_string(margin_) + "米，转动检查误差上界=0.000000米，栅格索引=(" +
              std::to_string(x) + "," + std::to_string(y) + ")");
          }
          return true;
        });
      return;
    }

    const bool valid = patches(vertices, command, [&](const Patch & patch, const std::vector<Point> &) {
        const double margin = margin_ + patch.error;
        const double margin2 = margin * margin;
        Point lower_bb = patch.body.front(), upper_bb = lower_bb;
        for (const auto & p : patch.body) {
          lower_bb = lower_bb.cwiseMin(p);
          upper_bb = upper_bb.cwiseMax(p);
        }
        if (lower_bb.x() - margin < g.origin_x || lower_bb.y() - margin < g.origin_y ||
          upper_bb.x() + margin >= map_max_x || upper_bb.y() + margin >= map_max_y)
        {
          throw std::runtime_error(stage + "：车体轮廓及安全余量超出地图范围");
        }
        return visitObstaclesBox(lower_bb, upper_bb, margin, [&](int x, int y) {
            const Point lower(g.origin_x + x * res, g.origin_y + y * res);
            const auto separation = collision_geometry::square(patch.body, lower, res);

            if (separation.squared_distance <= margin2) {
              // Recovery：只允许初始已经接触的栅格
              const size_t index = static_cast<size_t>(y) * g.width + x;
              if (allowed_contacts && allowed_contacts->count(index) > 0) {
                return true;
              }
              throw FootprintObstacleViolation(stage + "：车体轮廓与" +
                std::string("障碍或未知栅格") +
                "相交或净空不足，轮廓间距=" + std::to_string(std::sqrt(separation.squared_distance)) +
                "米，安全余量=" + std::to_string(margin_) + "米，转动检查误差上界=" +
                std::to_string(patch.error) + "米，栅格索引=(" + std::to_string(x) + "," + std::to_string(y) + ")");
            }
            return true;
          });
      });
    if (!valid) {throw std::runtime_error(stage + "：车体轮廓移动检查失败");}
  }

  template<typename Visitor>
  bool visitObstaclesBox(const Point & lower, const Point & upper, double margin,
    const Visitor & visitor) const
  {
    RecoveryTimer metric_timer(RecoveryMetric::VISIT);
    const auto & g = field_->geometry;
    const double r = g.resolution;
    const auto index = [&](double v, double origin, unsigned count) {
        return static_cast<int>(std::clamp(std::floor((v - origin) / r), 0.0, static_cast<double>(count - 1)));
      };
    const int x0 = std::max(0, index(lower.x() - margin, g.origin_x, g.width) - 1);
    const int y0 = std::max(0, index(lower.y() - margin, g.origin_y, g.height) - 1);
    const int x1 = index(upper.x() + margin, g.origin_x, g.width);
    const int y1 = index(upper.y() + margin, g.origin_y, g.height);
    for (int y = y0; y <= y1; ++y) {
      if (!unpaired_dynamic_) {
        // 扁平数组按需索引查询到的行，零哈希查找，保留原来的 y/x 访问顺序。
        const size_t row_idx = static_cast<size_t>(y);
        if (!occupied_row_built_[row_idx]) {
          auto & occupied = occupied_rows_[row_idx];
          const size_t offset = row_idx * g.width;
          const auto * data = field_->fused_obstacles.data.data() + offset;
          for (unsigned x = 0; x < g.width; ++x) {
            if (data[x] != 0) {occupied.push_back(static_cast<int>(x));}
          }
          occupied_row_built_[row_idx] = 1;
        }
        const auto & row = occupied_rows_[row_idx];
        for (auto it = std::lower_bound(row.begin(), row.end(), x0);
          it != row.end() && *it <= x1; ++it)
        {
          if (active_recovery_profile) {++active_recovery_profile->obstacle_candidates;}
          if (!visitor(*it, y)) {return false;}
        }
      } else {
        // 尚未配对的最新动态层继续逐格查询原始谓词，不能用旧索引排除新障碍。
        const size_t offset = static_cast<size_t>(y) * g.width;
        for (int x = x0; x <= x1; ++x) {
          const auto raw = field_->fused_obstacles.data[offset + static_cast<size_t>(x)];
          if (raw != 0 || grid_.latestOccupied(static_cast<unsigned>(x), static_cast<unsigned>(y))) {
            if (active_recovery_profile) {++active_recovery_profile->obstacle_candidates;}
            if (!visitor(x, y)) {return false;}
          }
        }
      }
    }
    return true;
  }

  // 实例不跨地图/轮廓复用：地图版本、动态视图或轮廓变化自然建立新缓存。
  mutable std::vector<std::vector<int>> occupied_rows_;
  mutable std::vector<uint8_t> occupied_row_built_;
  mutable std::map<std::array<double, 3>, std::vector<size_t>> collision_cache_;
  bool unpaired_dynamic_{false};
  map_server::MapView grid_;
  std::shared_ptr<const map_server::DerivedMaps> field_;
  std::vector<std::vector<Point>> parts_;
  double margin_, trust_region_, vertex_extent_{0};
  bool is_circular_{false};
  double circular_radius_{0.0};
};

// 按地图快照版本与轮廓缓存 TrajectorySafety；即使地图更新，只要轮廓未变也复用已分解的凸几何。
class TrajectorySafetyCache
{
public:
  const TrajectorySafety & get(
    const map_server::MapView & grid,
    const map_server::Footprint & footprint,
    double collision_margin,
    double trust_region = 0.15)
  {
    const auto derived = grid.derivedMaps();
    const auto statics = grid.staticMap();
    const auto dynamic = grid.dynamicObstacles();
    const uint64_t dynamic_version = grid.dynamicVersion();
    const bool footprint_match = has_footprint_ && sameFootprint(footprint_, footprint);
    if (!footprint_match) {
      geometry_ = collision_geometry::FootprintGeometry::build(footprint);
      footprint_ = footprint;
      has_footprint_ = true;
    }
    if (!cached_ || !footprint_match ||
      derived_ != derived ||
      static_ != statics ||
      dynamic_ != dynamic ||
      dynamic_version_ != dynamic_version ||
      margin_ != collision_margin ||
      trust_region_ != trust_region)
    {
      cached_.emplace(grid, geometry_, collision_margin, trust_region);
      derived_ = derived;
      static_ = statics;
      dynamic_ = dynamic;
      dynamic_version_ = dynamic_version;
      margin_ = collision_margin;
      trust_region_ = trust_region;
    }
    return *cached_;
  }

  void clear()
  {
    cached_.reset();
    derived_.reset();
    static_.reset();
    dynamic_.reset();
    footprint_.clear();
    has_footprint_ = false;
  }

private:
  static bool sameFootprint(const map_server::Footprint & a, const map_server::Footprint & b)
  {
    if (a.size() != b.size()) {return false;}
    for (size_t i = 0; i < a.size(); ++i) {
      if (a[i].x != b[i].x || a[i].y != b[i].y) {return false;}
    }
    return true;
  }

  std::optional<TrajectorySafety> cached_;
  std::shared_ptr<const map_server::DerivedMaps> derived_;
  std::shared_ptr<const map_server::StaticMap> static_;
  std::shared_ptr<const map_server::DynamicObstacleView> dynamic_;
  uint64_t dynamic_version_{0};
  double margin_{0.0}, trust_region_{0.0};
  map_server::Footprint footprint_;
  collision_geometry::FootprintGeometry geometry_;
  bool has_footprint_{false};
};

// 两层独立复检共享相同的冻结规则；地图变化不能扩大初始接触权限。
struct RecoveryContacts
{
  std::unordered_set<size_t> cells;
  map_server::GridGeometry geometry;
  uint64_t producer{0};
  State previous;
  int count{0};
  bool ready{false};

  void initialize(const map_server::MapView & map, const TrajectorySafety & safety,
    const State & start)
  {
    *this = RecoveryContacts{};
    std::unordered_set<size_t> seed_cells;
    count = safety.collisionCellCount(start, &seed_cells);
    if (count < 0) {throw std::runtime_error("Recovery 初始接触集合初始化失败");}
    geometry = map.geometry();
    producer = map.status().producer_id;
    previous = start;
    cells = seed_cells;

    // 吸收 LIO/GICP 厘米级定位抖动导致的同障碍边界栅格闪烁（仅限与初始接触 8 邻域连通的同一障碍面）。
    if (count > 0 && geometry.width > 0 && geometry.height > 0) {
      const double jitter = std::min(0.025, 0.5 * geometry.resolution);
      const double offsets[3] = {-jitter, 0.0, jitter};
      const int w = geometry.width;
      const int h = geometry.height;
      auto adjacent_to_seed = [&](size_t idx) {
          if (seed_cells.count(idx)) {return true;}
          const int cx = static_cast<int>(idx % static_cast<size_t>(w));
          const int cy = static_cast<int>(idx / static_cast<size_t>(w));
          for (int dy = -1; dy <= 1; ++dy) {
            const int ny = cy + dy;
            if (ny < 0 || ny >= h) {continue;}
            for (int dx = -1; dx <= 1; ++dx) {
              const int nx = cx + dx;
              if (nx < 0 || nx >= w) {continue;}
              if (seed_cells.count(static_cast<size_t>(ny) * static_cast<size_t>(w) +
                static_cast<size_t>(nx)))
              {
                return true;
              }
            }
          }
          return false;
        };
      for (const double dx : offsets) {
        for (const double dy : offsets) {
          if (dx == 0.0 && dy == 0.0) {continue;}
          State shifted = start;
          shifted.x += dx;
          shifted.y += dy;
          std::unordered_set<size_t> jitter_cells;
          if (safety.collisionCellCount(shifted, &jitter_cells) > 0) {
            for (const auto idx : jitter_cells) {
              if (adjacent_to_seed(idx)) {cells.insert(idx);}
            }
          }
        }
      }
    }

    ready = true;
    if (!safety.checkEscapeMotion(start, start, &cells)) {
      ready = false;
      throw std::runtime_error("Recovery 初始轮廓检查失败");
    }
  }

  void update(const map_server::MapView & map, const TrajectorySafety & safety,
    const State & observed)
  {
    const auto & current_geometry = map.geometry();
    if (!ready || geometry.width != current_geometry.width ||
      geometry.height != current_geometry.height || geometry.resolution != current_geometry.resolution ||
      geometry.origin_x != current_geometry.origin_x || geometry.origin_y != current_geometry.origin_y ||
      producer != map.status().producer_id) {
      throw std::runtime_error("Recovery 初始集合未就绪、地图几何变化或生产端重启");
    }
    std::unordered_set<size_t> current_cells;
    const int current = safety.collisionCellCount(observed, &current_cells);
    State from = previous;
    // TF 的 yaw 在 ±π 处折返，跨周期复检使用相邻的实际朝向。
    from.yaw = observed.yaw + std::atan2(std::sin(previous.yaw - observed.yaw),
      std::cos(previous.yaw - observed.yaw));
    const bool escaped_already = (count == 0);
    bool has_new_contact = false;
    if (current > 0) {
      for (const auto idx : current_cells) {
        if (!cells.count(idx)) {
          has_new_contact = true;
          break;
        }
      }
    }
    if (current < 0 || (escaped_already && current > 0) || has_new_contact ||
      !safety.checkEscapeMotion(from, observed, escaped_already ? nullptr : &cells))
    {throw std::runtime_error("Recovery 实际接触增加、新接触或脱离后重新碰撞");}
    count = current;
    previous = observed;
    // 实际完全脱离后，本次运动永久恢复严格约束。
    if (count == 0) {cells.clear();}
  }
};
}  // namespace minco_controller
