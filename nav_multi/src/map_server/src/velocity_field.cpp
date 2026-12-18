#include "map_server/velocity_field.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_map>

namespace map_server
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
} // namespace

void VelocityFieldOptions::validate() const
{
  for (double v : {min_speed_mps, forward_horizon_s, max_forward_length_m, core_margin_m,
                   back_margin_m, lateral_margin_m, lateral_speed_gain_s, cost_weight,
                   delta_base_m, delta_speed_gain_s, max_delta_m, viz_threshold})
  {
    if (!std::isfinite(v) || v < 0.0)
    {
      throw std::invalid_argument("Invalid VelocityField parameter");
    }
  }
  if (viz_threshold >= 1.0)
  {
    throw std::invalid_argument("VelocityField viz_threshold must be < 1.0");
  }
}

VelocityFieldGenerator::VelocityFieldGenerator(VelocityFieldOptions options) : options_(options)
{
  options_.validate();
}

bool VelocityFieldGenerator::buildKernel(const TrackedObstacle &track, KernelParams &out) const
{
  if (!options_.enabled || track.state != TrackState::MOVING)
  {
    return false;
  }
  const double speed = track.velocity.norm();
  if (!std::isfinite(speed) || speed < options_.min_speed_mps)
  {
    return false;
  }
  out.origin = track.position;
  out.u = track.velocity / speed;
  out.n = Eigen::Vector2d(-out.u.y(), out.u.x());
  const double fwd_stretch = std::min(speed * options_.forward_horizon_s, options_.max_forward_length_m);
  out.a_fwd = std::max(0.15, track.radius_m + options_.core_margin_m + fwd_stretch);
  out.a_back = std::max(0.15, track.radius_m + options_.back_margin_m);
  out.b_lat = std::max(0.15, track.radius_m + options_.lateral_margin_m +
                                 options_.lateral_speed_gain_s * speed);
  out.delta_amp =
      std::min(options_.max_delta_m, options_.delta_base_m + options_.delta_speed_gain_s * speed);
  return true;
}

void VelocityFieldGenerator::evalKernel(const Eigen::Vector2d &point, const KernelParams &k,
                                        double &phi, Eigen::Vector2d *grad_phi)
{
  const Eigen::Vector2d rel = point - k.origin;
  const double x_par = rel.dot(k.u);
  const double y_perp = rel.dot(k.n);
  const double a = (x_par >= 0.0) ? k.a_fwd : k.a_back;
  const double b = k.b_lat;

  const double nx = x_par / a;
  const double ny = y_perp / b;
  const double rho_sq = nx * nx + ny * ny;
  if (rho_sq >= 1.0)
  {
    phi = 0.0;
    if (grad_phi)
    {
      grad_phi->setZero();
    }
    return;
  }

  const double rho = std::sqrt(rho_sq);
  // Hann 余弦核：rho=0 处 phi=1 且梯度为 0；rho=1 处 phi=0 且梯度为 0，全场 C1 光滑。
  phi = 0.5 * (1.0 + std::cos(kPi * rho));

  if (grad_phi)
  {
    // sin(pi*rho) / rho 在 rho -> 0 时平滑趋于 pi，无奇异点。
    const double sinc_pi = (rho > 1e-6) ? (std::sin(kPi * rho) / rho) : kPi;
    const double scale = -0.5 * kPi * sinc_pi;
    *grad_phi = scale * ((x_par / (a * a)) * k.u + (y_perp / (b * b)) * k.n);
  }
}

VelocityFieldSample
VelocityFieldGenerator::evaluatePoint(const Eigen::Vector2d &point,
                                      const std::vector<TrackedObstacle> &tracks) const
{
  VelocityFieldSample best;
  if (!options_.enabled || tracks.empty() || !point.allFinite())
  {
    return best;
  }
  for (const auto &track : tracks)
  {
    KernelParams k;
    if (!buildKernel(track, k))
    {
      continue;
    }
    double phi = 0.0;
    Eigen::Vector2d grad(0.0, 0.0);
    evalKernel(point, k, phi, &grad);
    const double delta = k.delta_amp * phi;
    if (phi > best.phi)
    {
      best.phi = phi;
      best.delta_m = delta;
      best.grad_phi = grad;
    }
  }
  return best;
}

std::shared_ptr<const VelocityDeltaSnapshot>
VelocityFieldGenerator::applyToCostmap(const std::vector<TrackedObstacle> &tracks, double stamp_s,
                                       CostGrid &costmap, const BinaryGrid &collision_mask,
                                       bool capture_viz) const
{
  if (!options_.enabled || tracks.empty())
  {
    return capture_viz
               ? std::make_shared<const VelocityDeltaSnapshot>(
                     VelocityDeltaSnapshot{stamp_s, costmap.geometry.resolution, {}})
               : nullptr;
  }

  const auto &g = costmap.geometry;
  const double res = g.resolution;
  const int width = static_cast<int>(g.width);
  const int height = static_cast<int>(g.height);

  std::vector<KernelParams> kernels;
  kernels.reserve(tracks.size());
  for (const auto &t : tracks)
  {
    KernelParams k;
    if (buildKernel(t, k))
    {
      kernels.push_back(k);
    }
  }
  if (kernels.empty())
  {
    return capture_viz
               ? std::make_shared<const VelocityDeltaSnapshot>(
                     VelocityDeltaSnapshot{stamp_s, res, {}})
               : nullptr;
  }

  // 多目标可能重叠，记录受影响栅格的最大 phi / delta，保证同一格只叠加一次。
  struct Accum
  {
    float phi{0.0f};
    float delta_m{0.0f};
  };
  std::unordered_map<size_t, Accum> active;
  active.reserve(kernels.size() * 1500);

  for (const auto &k : kernels)
  {
    // 计算倾斜非对称椭球的保守 AABB
    const Eigen::Vector2d corners[4] = {
        k.origin + k.a_fwd * k.u + k.b_lat * k.n,
        k.origin + k.a_fwd * k.u - k.b_lat * k.n,
        k.origin - k.a_back * k.u + k.b_lat * k.n,
        k.origin - k.a_back * k.u - k.b_lat * k.n,
    };
    double min_x = corners[0].x(), max_x = corners[0].x();
    double min_y = corners[0].y(), max_y = corners[0].y();
    for (int c = 1; c < 4; ++c)
    {
      min_x = std::min(min_x, corners[c].x());
      max_x = std::max(max_x, corners[c].x());
      min_y = std::min(min_y, corners[c].y());
      max_y = std::max(max_y, corners[c].y());
    }

    const int x0 = std::clamp(static_cast<int>(std::floor((min_x - g.origin_x) / res)), 0, width - 1);
    const int x1 = std::clamp(static_cast<int>(std::ceil((max_x - g.origin_x) / res)), 0, width - 1);
    const int y0 = std::clamp(static_cast<int>(std::floor((min_y - g.origin_y) / res)), 0, height - 1);
    const int y1 = std::clamp(static_cast<int>(std::ceil((max_y - g.origin_y) / res)), 0, height - 1);

    for (int y = y0; y <= y1; ++y)
    {
      const double wy = g.origin_y + (static_cast<double>(y) + 0.5) * res;
      const size_t row_off = static_cast<size_t>(y) * static_cast<size_t>(width);
      for (int x = x0; x <= x1; ++x)
      {
        const double wx = g.origin_x + (static_cast<double>(x) + 0.5) * res;
        double phi = 0.0;
        evalKernel(Eigen::Vector2d(wx, wy), k, phi, nullptr);
        if (phi <= 0.0)
        {
          continue;
        }
        const size_t idx = row_off + static_cast<size_t>(x);
        auto &entry = active[idx];
        const float phi_f = static_cast<float>(phi);
        const float delta_f = static_cast<float>(k.delta_amp * phi);
        if (phi_f > entry.phi)
        {
          entry.phi = phi_f;
          entry.delta_m = delta_f;
        }
      }
    }
  }

  std::shared_ptr<VelocityDeltaSnapshot> viz;
  if (capture_viz)
  {
    viz = std::make_shared<VelocityDeltaSnapshot>();
    viz->stamp_s = stamp_s;
    viz->resolution = res;
    viz->cells.reserve(active.size());
  }

  for (const auto &kv : active)
  {
    const size_t idx = kv.first;
    const float phi = kv.second.phi;
    // 软代价只叠加在非硬碰撞的有限代价栅格上，保持 collision_mask == isinf(costmap) 不变式。
    if (!collision_mask.data[idx] && std::isfinite(costmap.data[idx]) && options_.cost_weight > 0.0)
    {
      costmap.data[idx] += static_cast<float>(options_.cost_weight * phi);
    }
    if (viz && phi > static_cast<float>(options_.viz_threshold))
    {
      const auto p = g.center(idx);
      viz->cells.push_back(VelocityDeltaCell{static_cast<float>(p.x()), static_cast<float>(p.y()),
                                             phi, kv.second.delta_m});
    }
  }

  return viz;
}

} // namespace map_server
