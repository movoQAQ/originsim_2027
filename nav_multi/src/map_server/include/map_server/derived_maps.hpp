#pragma once
#include "map_server/radar_target_cache.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>
namespace map_server
{
struct DynamicHealth
{
  SourceStatus cloud{SourceStatus::MISSING}, radar_allies{SourceStatus::MISSING},
      radar_enemies{SourceStatus::MISSING};
  double cloud_observation_age_s{INFINITY}, ally_observation_age_s{INFINITY},
      enemy_observation_age_s{INFINITY};
  bool self_filter_verified{false}, radar_time_degraded{false}, map_error{false};
};
struct ObstacleCircle
{
  Eigen::Vector2d center;
  double radius_m;
};
enum class TrackState : uint8_t
{
  TENTATIVE = 0,
  MOVING = 1,
  QUASI_STATIC = 2
};
struct TrackedObstacle
{
  uint32_t id{0};
  TrackState state{TrackState::TENTATIVE};
  Eigen::Vector2d position{0.0, 0.0};
  double z_center{0.3};
  Eigen::Vector2d velocity{0.0, 0.0};
  Eigen::Vector2d acceleration{0.0, 0.0};
  double radius_m{0.3};
  Eigen::Vector3d bbox_size{0.6, 0.6, 0.6};
  double confidence{0.0};
  double accel_damping{1.8};
  double uncertainty_rate_mps{0.08};
  double max_uncertainty_m{0.45};

  double speed() const
  {
    return velocity.norm();
  }

  Eigen::Vector2d predictPosition(double dt) const
  {
    if (!std::isfinite(dt) || dt <= 0.0)
    {
      return position;
    }
    const double lambda = accel_damping;
    double a_coeff = 0.5 * dt * dt;
    if (std::isfinite(lambda) && lambda > 1e-4)
    {
      const double lt = lambda * dt;
      a_coeff = (lt - 1.0 + std::exp(-lt)) / (lambda * lambda);
    }
    return position + velocity * dt + acceleration * a_coeff;
  }

  double predictRadius(double dt) const
  {
    if (!std::isfinite(dt) || dt <= 0.0)
    {
      return radius_m;
    }
    const double grow = std::clamp(uncertainty_rate_mps * dt, 0.0, max_uncertainty_m);
    return radius_m + grow;
  }
};
struct DynamicObstacleView
{
  uint64_t input_version{0}, version{0};
  double stamp_s{0.0};
  std::shared_ptr<const BinaryGrid> cloud_mask;
  std::vector<ObstacleCircle> circles;
  std::vector<TrackedObstacle> tracks;
};
// 动态几何变化与输入心跳分离；静态环境不因收到同样的观测而重算 EDT。
inline bool sameDynamicGeometry(const DynamicObstacleView &a, const DynamicObstacleView &b)
{
  if (bool(a.cloud_mask) != bool(b.cloud_mask) || a.circles.size() != b.circles.size() ||
      a.tracks.size() != b.tracks.size())
  {
    return false;
  }
  if (a.cloud_mask && (!(a.cloud_mask->geometry == b.cloud_mask->geometry) ||
                       a.cloud_mask->data != b.cloud_mask->data))
  {
    return false;
  }
  for (size_t i = 0; i < a.circles.size(); ++i)
  {
    if (a.circles[i].center != b.circles[i].center ||
        a.circles[i].radius_m != b.circles[i].radius_m)
    {
      return false;
    }
  }
  for (size_t i = 0; i < a.tracks.size(); ++i)
  {
    const auto &ta = a.tracks[i];
    const auto &tb = b.tracks[i];
    if (ta.id != tb.id || ta.state != tb.state ||
        (ta.position - tb.position).squaredNorm() > 1e-6 ||
        (ta.velocity - tb.velocity).squaredNorm() > 1e-4 ||
        (ta.acceleration - tb.acceleration).squaredNorm() > 1e-3 ||
        std::abs(ta.radius_m - tb.radius_m) > 1e-3)
    {
      return false;
    }
  }
  return true;
}
struct DerivedMaps
{
  uint64_t version{0}, input_version{0}; // version = obstacle_version = derived_version
  uint64_t dynamic_version{0}; // 生成本地图时使用的动态几何水位，允许最新动态层继续前进。
  std::shared_ptr<const DynamicObstacleView> dynamic_obstacles;
  double robot_radius_m{0.15}, inflation_radius_m{0.55}, cost_scaling_factor{5.0};
  GridGeometry geometry;
  BinaryGrid fused_obstacles;
  DistanceGrid distance_field;
  CostGrid costmap;
  BinaryGrid collision_mask;
  double generated_at_s{0}, hard_radius_m{0}, grid_margin_m{0};
  double fusion_ms{0}, edt_ms{0}, costmap_ms{0}, cloud_ms{0};
};
} // namespace map_server
