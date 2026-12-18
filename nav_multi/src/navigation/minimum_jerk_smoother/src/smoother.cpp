#include "minimum_jerk_smoother/smoother.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <utility>
#include <vector>

#include "map_server/map_view.hpp"
#include "map_server/velocity_field.hpp"
#include "tdt/minimumSnap.hpp"

namespace minimum_jerk_smoother
{
namespace
{
using Plan = topology_global_planner::TopologyPlan;
using Segment = topology_global_planner::Segment;
using Type = topology_global_planner::SegmentType;
using Pose = geometry_msgs::msg::PoseStamped;
using Clock = std::chrono::steady_clock;

struct Axis
{
  double x, y, ux, uy, length;
  explicit Axis(const Segment & segment)
  {
    x = segment.wait_pose.pose.position.x;
    y = segment.wait_pose.pose.position.y;
    const auto & end = segment.exit_pose.pose.position;
    length = std::hypot(end.x - x, end.y - y);
    if (!std::isfinite(length) || length <= 1e-6) {
      throw std::invalid_argument("Invalid connector axis");
    }
    ux = (end.x - x) / length;
    uy = (end.y - y) / length;
  }
  double along(const Pose & pose) const
  {
    const auto & p = pose.pose.position;
    return (p.x - x) * ux + (p.y - y) * uy;
  }
  double lateral(const Pose & pose) const
  {
    const auto & p = pose.pose.position;
    return std::abs((p.y - y) * ux - (p.x - x) * uy);
  }
};

// 精确插入入口/出口截面交点，两个 Segment 共享同一个位姿和朝向。
size_t crossing(std::vector<Pose> & points, size_t begin, const Axis & axis, double plane)
{
  if (std::abs(axis.along(points.at(begin)) - plane) < 1e-7) {
    return begin;
  }
  for (size_t i = begin + 1; i < points.size(); ++i) {
    const double a = axis.along(points[i - 1]), b = axis.along(points[i]);
    if (a <= plane && b >= plane && b - a > 1e-9) {
      const double f = (plane - a) / (b - a);
      auto pose = points[i - 1];
      pose.pose.position.x += f * (points[i].pose.position.x - pose.pose.position.x);
      pose.pose.position.y += f * (points[i].pose.position.y - pose.pose.position.y);
      points.insert(points.begin() + i, pose);
      return i;
    }
  }
  throw std::runtime_error("Trajectory missed a directed connector section");
}

Plan split(const Plan & original, nav_msgs::msg::Path curve, double radius)
{
  Plan result;
  result.full_path.header = curve.header;
  size_t begin = 0;
  for (size_t i = 0; i < original.segments.size(); ++i) {
    auto segment = original.segments[i];
    size_t end = curve.poses.size() - 1;
    if (segment.type == Type::CONNECTOR) {
      const Axis axis(segment);
      if (!std::isfinite(segment.corridor_half_width) || segment.corridor_half_width <= radius) {
        throw std::runtime_error("Connector is narrower than the robot footprint");
      }
      end = crossing(curve.poses, begin, axis, axis.length);
      double previous = axis.along(curve.poses[begin]);
      const double original_begin = axis.along(segment.path.poses.front());
      for (size_t j = begin; j <= end; ++j) {
        const double along = axis.along(curve.poses[j]);
        // 车体外接圆必须完全位于通道边界内，禁止逆向及越过入口后回退。
        if (along < std::min(0.0, original_begin) - 1e-5 || along < previous - 1e-6 ||
            axis.lateral(curve.poses[j]) + radius > segment.corridor_half_width) {
          throw std::runtime_error("Trajectory violates directed connector body clearance");
        }
        previous = along;
      }
    } else if (i + 1 < original.segments.size()) {
      if (original.segments[i + 1].type != Type::CONNECTOR) {
        throw std::runtime_error("Unexpected adjacent NORMAL segments");
      }
      end = crossing(curve.poses, begin, Axis(original.segments[i + 1]), 0.0);
    }
    segment.path.header = curve.header;
    segment.path.poses.assign(curve.poses.begin() + begin, curve.poses.begin() + end + 1);
    result.full_path.poses.insert(
      result.full_path.poses.end(), segment.path.poses.begin(), segment.path.poses.end());
    result.segments.push_back(std::move(segment));
    begin = end;
  }
  if (begin + 1 != curve.poses.size()) {
    throw std::runtime_error("Unassigned trajectory suffix");
  }
  return result;
}

Failure mapSolverFailure(tdt::MinimumSnap::Failure failure)
{
  using SolverFailure = tdt::MinimumSnap::Failure;
  switch (failure) {
    case SolverFailure::None:
      return Failure::NONE;
    case SolverFailure::Cancelled:
      return Failure::CANCELLED;
    case SolverFailure::TimeLimitReached:
      return Failure::TIMED_OUT;
    case SolverFailure::NoInputPath:
    case SolverFailure::InvalidControlPoint:
    case SolverFailure::OutsideManualCorridor:
    case SolverFailure::VelocityUnreachable:
    case SolverFailure::InvalidSpeedLimit:
    case SolverFailure::InvalidTimeAllocation:
    case SolverFailure::BackendMismatch:
    case SolverFailure::InvalidBackend:
    case SolverFailure::CorridorSizeMismatch:
    case SolverFailure::InvalidCorridorBounds:
      return Failure::INVALID_INPUT;
    case SolverFailure::ControlPointBudgetExceeded:
      return Failure::CONTROL_POINT_BUDGET_EXCEEDED;
    case SolverFailure::SolverInitFailed:
      return Failure::SOLVER_INIT_FAILED;
    case SolverFailure::NotConverged:
      return Failure::SOLVER_NOT_CONVERGED;
    case SolverFailure::InfeasibleSolution:
      return Failure::SOLVER_INFEASIBLE;
    case SolverFailure::ConstraintRowDegenerate:
    case SolverFailure::EqualityRowDegenerate:
    case SolverFailure::EqualitySolveFailed:
    case SolverFailure::NonFiniteSolution:
    case SolverFailure::RefinementFailed:
    case SolverFailure::ContinuityResidualExceeded:
    case SolverFailure::SampleBudgetExceeded:
    case SolverFailure::InvalidSampledCurve:
    case SolverFailure::DimensionMismatch:
      return Failure::SOLVER_NUMERICAL_ERROR;
    case SolverFailure::CollisionRemains:
      return Failure::COLLISION_REMAINS;
  }
  return Failure::INTERNAL_ERROR;
}

// 仅对缩小走廊可能改善的几何/数值失败继续尝试；取消、超时、输入/规模类失败直接回退。
bool isRetryableWithNarrowerCorridor(tdt::MinimumSnap::Failure failure)
{
  using SolverFailure = tdt::MinimumSnap::Failure;
  switch (failure) {
    case SolverFailure::CollisionRemains:
    case SolverFailure::NotConverged:
    case SolverFailure::InfeasibleSolution:
    case SolverFailure::NonFiniteSolution:
    case SolverFailure::RefinementFailed:
    case SolverFailure::ContinuityResidualExceeded:
    case SolverFailure::SampleBudgetExceeded:
    case SolverFailure::InvalidSampledCurve:
      return true;
    default:
      return false;
  }
}

std::string formatSolverReason(tdt::MinimumSnap::Failure failure, const std::string & detail)
{
  const std::string tag = tdt::MinimumSnap::failureName(failure);
  if (detail.empty()) {
    return tag;
  }
  return "[" + tag + "] " + detail;
}

// 从 TopologyPlan 中提取 CONNECTOR 段对应的累计弧长区间。
std::vector<std::pair<double, double>> extractConnectorArcRanges(const Plan & original)
{
  std::vector<std::pair<double, double>> ranges;
  double arc = 0.0;
  for (const auto & seg : original.segments) {
    const double start_arc = arc;
    for (size_t i = 1; i < seg.path.poses.size(); ++i) {
      const auto & a = seg.path.poses[i - 1].pose.position;
      const auto & b = seg.path.poses[i].pose.position;
      arc += std::hypot(b.x - a.x, b.y - a.y);
    }
    if (seg.type == Type::CONNECTOR) {
      // 保留入口前余量，确保后向扫描将入口限速平滑衔接。
      ranges.emplace_back(std::max(0.0, start_arc - 0.15), arc + 0.10);
    }
  }
  return ranges;
}

bool inAnyRange(double s, const std::vector<std::pair<double, double>> & ranges)
{
  for (const auto & r : ranges) {
    if (s >= r.first && s <= r.second) {
      return true;
    }
  }
  return false;
}

// 基于曲率、通道限速与前后向加速度扫描重写初始时间分配，替代逐段停-起失真模型。
bool allocateVelocityProfileTimes(
  const std::vector<Eigen::Vector2f> & controls,
  const std::vector<std::pair<double, double>> & connector_ranges,
  const Config & config,
  const BoundaryState & boundary,
  std::vector<double> & out_times,
  std::vector<double> & out_control_arcs,
  std::string & out_reason)
{
  const size_t n = controls.size();
  if (n < 2) {
    out_reason = "Fewer than 2 control points for time allocation";
    return false;
  }

  out_control_arcs.assign(n, 0.0);
  for (size_t i = 1; i < n; ++i) {
    const double ds = static_cast<double>((controls[i] - controls[i - 1]).norm());
    out_control_arcs[i] = out_control_arcs[i - 1] + ds;
  }

  // 1. 构造速度上限曲线：max_speed、三点曲率限速、CONNECTOR 限速与折返停车。
  std::vector<double> v_lim(n, config.max_speed);
  for (size_t i = 0; i < n; ++i) {
    if (inAnyRange(out_control_arcs[i], connector_ranges)) {
      v_lim[i] = std::min(v_lim[i], config.connector_speed);
    }
  }
  for (size_t i = 1; i + 1 < n; ++i) {
    const Eigen::Vector2d a = (controls[i] - controls[i - 1]).cast<double>();
    const Eigen::Vector2d b = (controls[i + 1] - controls[i]).cast<double>();
    const Eigen::Vector2d c = (controls[i + 1] - controls[i - 1]).cast<double>();
    const double la = a.norm(), lb = b.norm(), lc = c.norm();
    if (la > 1e-6 && lb > 1e-6) {
      if (a.dot(b) < -0.95 * la * lb) {
        v_lim[i] = 0.0;
        continue;
      }
      const double denom = la * lb * lc;
      if (denom > 1e-8) {
        const double cross = std::abs(a.x() * c.y() - a.y() * c.x());
        const double kappa = 2.0 * cross / denom;
        if (std::isfinite(kappa) && kappa > 1e-4) {
          v_lim[i] = std::min(v_lim[i], std::sqrt(config.max_lateral_acceleration / kappa));
        }
      }
    }
  }

  // 2. 起终点边界速度
  double v0_req = 0.0;
  if (boundary.use_init_vel) {
    Eigen::Vector2d t0(1.0, 0.0);
    for (size_t i = 1; i < n; ++i) {
      const Eigen::Vector2d d = (controls[i] - controls[0]).cast<double>();
      if (d.norm() > 1e-6) {
        t0 = d.normalized();
        break;
      }
    }
    v0_req = std::clamp(boundary.init_vel.dot(t0), 0.0, config.max_speed);
  }
  double vend_req = v_lim.back();
  if (boundary.fix_end_vel) {
    vend_req = std::clamp(boundary.end_vel.norm(), 0.0, v_lim.back());
  }

  std::vector<double> v = v_lim;
  v.front() = std::min(v.front(), v0_req);
  v.back() = std::min(v.back(), vend_req);

  // 3. 前向与后向加速度扫描
  const double a_acc = config.max_acceleration;
  const double a_dec = config.max_acceleration;
  for (size_t i = 1; i < n; ++i) {
    const double ds = std::max(0.0, out_control_arcs[i] - out_control_arcs[i - 1]);
    v[i] = std::min(v[i], std::sqrt(v[i - 1] * v[i - 1] + 2.0 * a_acc * ds));
  }
  for (size_t i = n - 1; i > 0; --i) {
    const double ds = std::max(0.0, out_control_arcs[i] - out_control_arcs[i - 1]);
    v[i - 1] = std::min(v[i - 1], std::sqrt(v[i] * v[i] + 2.0 * a_dec * ds));
  }

  // 若给定初速度显著超过后向扫描可安全减速的起点可行速度，显式报告边界不可行，禁止静默归零。
  if (boundary.use_init_vel && v0_req > v.front() + 0.65) {
    out_reason = "Initial velocity (" + std::to_string(v0_req) +
      " m/s) exceeds backward-feasible start speed (" + std::to_string(v.front()) + " m/s)";
    return false;
  }

  // 4. 分段物理时长 T_i = 2 * ds / (v_i + v_{i+1})（零速极短段使用起停剖面）
  out_times.resize(n - 1);
  for (size_t i = 0; i + 1 < n; ++i) {
    const double ds = std::max(1e-5, out_control_arcs[i + 1] - out_control_arcs[i]);
    const double v_sum = v[i] + v[i + 1];
    double dt = (v_sum > 1e-3) ? (2.0 * ds / v_sum) : (2.0 * std::sqrt(ds / a_acc));
    dt = std::max(dt, 0.02);
    if (!std::isfinite(dt) || dt <= 0.0) {
      out_reason = "Non-finite segment duration during time allocation";
      return false;
    }
    out_times[i] = dt;
  }
  return true;
}

// 解析评估多项式段的速度/加速度峰值并返回所需时间缩放系数。
double evaluateKinematicScale(
  const std::vector<double> & durations,
  const std::vector<Eigen::Matrix<double, 6, 2>> & coeffs,
  const std::vector<std::pair<double, double>> & connector_ranges,
  double max_speed,
  double max_accel,
  double connector_speed,
  std::vector<double> & per_seg_scale)
{
  per_seg_scale.assign(durations.size(), 1.0);
  double max_scale = 1.0;
  double cumulative_arc = 0.0;
  constexpr int kSamples = 8;
  for (size_t seg = 0; seg < durations.size() && seg < coeffs.size(); ++seg) {
    const double T = durations[seg];
    const auto & c = coeffs[seg];
    double v_peak = 0.0;
    double a_peak = 0.0;
    Eigen::Vector2d prev_p(c(0, 0), c(0, 1));
    double seg_len = 0.0;
    for (int k = 0; k <= kSamples; ++k) {
      const double t = T * static_cast<double>(k) / static_cast<double>(kSamples);
      const double t2 = t * t, t3 = t2 * t, t4 = t3 * t, t5 = t4 * t;
      const Eigen::Vector2d p(
        c(0, 0) + c(1, 0) * t + c(2, 0) * t2 + c(3, 0) * t3 + c(4, 0) * t4 + c(5, 0) * t5,
        c(0, 1) + c(1, 1) * t + c(2, 1) * t2 + c(3, 1) * t3 + c(4, 1) * t4 + c(5, 1) * t5);
      if (k > 0) {
        seg_len += (p - prev_p).norm();
      }
      prev_p = p;
      const double vx = c(1, 0) + 2.0 * c(2, 0) * t + 3.0 * c(3, 0) * t2 + 4.0 * c(4, 0) * t3 + 5.0 * c(5, 0) * t4;
      const double vy = c(1, 1) + 2.0 * c(2, 1) * t + 3.0 * c(3, 1) * t2 + 4.0 * c(4, 1) * t3 + 5.0 * c(5, 1) * t4;
      const double ax = 2.0 * c(2, 0) + 6.0 * c(3, 0) * t + 12.0 * c(4, 0) * t2 + 20.0 * c(5, 0) * t3;
      const double ay = 2.0 * c(2, 1) + 6.0 * c(3, 1) * t + 12.0 * c(4, 1) * t2 + 20.0 * c(5, 1) * t3;
      v_peak = std::max(v_peak, std::hypot(vx, vy));
      a_peak = std::max(a_peak, std::hypot(ax, ay));
    }
    const double mid_arc = cumulative_arc + 0.5 * seg_len;
    cumulative_arc += seg_len;
    const double v_cap = inAnyRange(mid_arc, connector_ranges)
      ? std::min(max_speed, connector_speed)
      : max_speed;
    // 允许少量优化弹性（v 8%，a 25%），显著超限时触发时间放大重解。
    const double sv = v_peak / std::max(0.1, v_cap * 1.08);
    const double sa = std::sqrt(a_peak / std::max(0.1, max_accel * 1.25));
    const double s = std::max(1.0, std::max(sv, sa));
    per_seg_scale[seg] = std::min(s, 1.8);
    max_scale = std::max(max_scale, per_seg_scale[seg]);
  }
  return max_scale;
}

// 计算路径在当前速度扩散场上的积分风险 J_phi = \int phi(p(s)) ds 与峰值 phi_max。
std::pair<double, double> computeVelocityFieldRisk(
  const nav_msgs::msg::Path & path,
  const map_server::VelocityFieldGenerator & vf,
  const std::vector<map_server::TrackedObstacle> & tracks)
{
  double integral = 0.0;
  double max_phi = 0.0;
  for (size_t i = 1; i < path.poses.size(); ++i) {
    const auto & a = path.poses[i - 1].pose.position;
    const auto & b = path.poses[i].pose.position;
    const double ds = std::hypot(b.x - a.x, b.y - a.y);
    if (ds <= 1e-6) {
      continue;
    }
    const int steps = std::max(1, static_cast<int>(std::ceil(ds / 0.10)));
    const double sub_ds = ds / static_cast<double>(steps);
    for (int k = 0; k < steps; ++k) {
      const double f = (static_cast<double>(k) + 0.5) / static_cast<double>(steps);
      const Eigen::Vector2d pt(a.x + f * (b.x - a.x), a.y + f * (b.y - a.y));
      const auto sample = vf.evaluatePoint(pt, tracks);
      integral += sample.phi * sub_ds;
      max_phi = std::max(max_phi, sample.phi);
    }
  }
  return {integral, max_phi};
}

// 校验 TimedTrajectory 与 CA-KF 预测轨迹的时空碰撞距离。
bool checkSpacetimeTracksClear(
  const std::vector<double> & durations,
  const std::vector<Eigen::Matrix<double, 6, 2>> & coeffs,
  const std::vector<map_server::TrackedObstacle> & tracks,
  double body_radius,
  double horizon_s)
{
  if (durations.empty() || durations.size() != coeffs.size() || tracks.empty()) {
    return true;
  }
  double elapsed = 0.0;
  constexpr double kStep = 0.05;
  for (size_t seg = 0; seg < durations.size() && elapsed <= horizon_s; ++seg) {
    const double T = durations[seg];
    const auto & c = coeffs[seg];
    const double seg_end = std::min(T, horizon_s - elapsed);
    const int steps = std::max(1, static_cast<int>(std::ceil(seg_end / kStep)));
    for (int k = 0; k <= steps; ++k) {
      const double tau = seg_end * static_cast<double>(k) / static_cast<double>(steps);
      const double t_global = elapsed + tau;
      const double t2 = tau * tau, t3 = t2 * tau, t4 = t3 * tau, t5 = t4 * tau;
      const Eigen::Vector2d pos(
        c(0, 0) + c(1, 0) * tau + c(2, 0) * t2 + c(3, 0) * t3 + c(4, 0) * t4 + c(5, 0) * t5,
        c(0, 1) + c(1, 1) * tau + c(2, 1) * t2 + c(3, 1) * t3 + c(4, 1) * t4 + c(5, 1) * t5);
      for (const auto & tr : tracks) {
        if (tr.state != map_server::TrackState::MOVING) {
          continue;
        }
        const double req = body_radius + tr.predictRadius(t_global);
        if ((pos - tr.predictPosition(t_global)).squaredNorm() <= req * req) {
          return false;
        }
      }
    }
    elapsed += T;
  }
  return true;
}

// 评估路径相对最近移动目标的绕行侧（-1 左，+1 右，0 无显著侧向）。
int evaluateAvoidanceSide(
  const nav_msgs::msg::Path & path,
  const std::vector<map_server::TrackedObstacle> & tracks)
{
  if (path.poses.size() < 2 || tracks.empty()) {
    return 0;
  }
  const Eigen::Vector2d start(
    path.poses.front().pose.position.x, path.poses.front().pose.position.y);
  const map_server::TrackedObstacle * nearest = nullptr;
  double best_d2 = 64.0;  // 8 m 内威胁
  for (const auto & tr : tracks) {
    if (tr.state != map_server::TrackState::MOVING) {
      continue;
    }
    const double d2 = (tr.position - start).squaredNorm();
    if (d2 < best_d2 && d2 > 0.04) {
      best_d2 = d2;
      nearest = &tr;
    }
  }
  if (!nearest) {
    return 0;
  }
  const Eigen::Vector2d to_obs = (nearest->position - start).normalized();
  const Eigen::Vector2d left_n(-to_obs.y(), to_obs.x());
  double signed_lat = 0.0;
  double min_dist2 = std::numeric_limits<double>::infinity();
  for (const auto & pose : path.poses) {
    const Eigen::Vector2d p(pose.pose.position.x, pose.pose.position.y);
    const double d2 = (p - nearest->position).squaredNorm();
    if (d2 < min_dist2) {
      min_dist2 = d2;
      signed_lat = (p - nearest->position).dot(left_n);
    }
  }
  if (std::abs(signed_lat) < 0.15) {
    return 0;
  }
  return (signed_lat > 0.0) ? -1 : 1;
}
}  // namespace

const char * failureName(Failure failure)
{
  switch (failure) {
    case Failure::NONE: return "NONE";
    case Failure::DISABLED: return "DISABLED";
    case Failure::INVALID_INPUT: return "INVALID_INPUT";
    case Failure::CONTROL_POINT_BUDGET_EXCEEDED: return "CONTROL_POINT_BUDGET_EXCEEDED";
    case Failure::CANCELLED: return "CANCELLED";
    case Failure::TIMED_OUT: return "TIMED_OUT";
    case Failure::SOLVER_INIT_FAILED: return "SOLVER_INIT_FAILED";
    case Failure::SOLVER_NOT_CONVERGED: return "SOLVER_NOT_CONVERGED";
    case Failure::SOLVER_INFEASIBLE: return "SOLVER_INFEASIBLE";
    case Failure::SOLVER_NUMERICAL_ERROR: return "SOLVER_NUMERICAL_ERROR";
    case Failure::COLLISION_REMAINS: return "COLLISION_REMAINS";
    case Failure::ENDPOINT_COLLISION: return "ENDPOINT_COLLISION";
    case Failure::TOPOLOGY_VIOLATED: return "TOPOLOGY_VIOLATED";
    case Failure::KINEMATIC_LIMIT_EXCEEDED: return "KINEMATIC_LIMIT_EXCEEDED";
    case Failure::VELOCITY_FIELD_REGRESSED: return "VELOCITY_FIELD_REGRESSED";
    case Failure::DYNAMIC_COLLISION: return "DYNAMIC_COLLISION";
    case Failure::INTERNAL_ERROR: return "INTERNAL_ERROR";
  }
  return "UNKNOWN";
}

Smoother::Smoother(Config config) : config_(config)
{
  for (double value : {config.timeout, config.control_spacing, config.corridor_range,
         config.max_speed, config.max_acceleration, config.max_lateral_acceleration,
         config.connector_speed, config.velocity_field_alpha, config.dynamic_check_horizon_s}) {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument("Path smoother numerical parameters must be finite and positive");
    }
  }
  if (!std::isfinite(config.velocity_field_epsilon) || config.velocity_field_epsilon < 0.0 ||
      config.time_scaling_iterations < 0 || config.time_scaling_iterations > 5) {
    throw std::invalid_argument("Path smoother dynamic protection or time scaling parameter is out of range");
  }
  if (config.collision_iterations < 1 || config.collision_iterations > 20 ||
      config.topology_iterations < 1 || config.topology_iterations > 10) {
    throw std::invalid_argument("Path smoother iteration count is out of range");
  }
}

Result Smoother::smooth(const Plan & original, const map_server::MapView & map,
  double body_radius, Validate topology_valid, Cancel cancelled,
  const BoundaryState & boundary) const
{
  Result fallback;
  fallback.plan = original;
  fallback.smoothed = false;
  fallback.reason = "disabled";
  fallback.failure = Failure::DISABLED;
  if (!config_.enabled) {
    return fallback;
  }
  auto is_cancelled = [&]() { return cancelled && cancelled(); };
  const auto deadline = Clock::now() + std::chrono::duration<double>(config_.timeout);
  auto interrupted = [&]() { return is_cancelled() || Clock::now() >= deadline; };
  auto finalize_interrupt = [&]() {
    if (is_cancelled()) {
      fallback.failure = Failure::CANCELLED;
      fallback.reason = "Smoothing cancelled";
    } else if (Clock::now() >= deadline) {
      fallback.failure = Failure::TIMED_OUT;
      fallback.reason = "Smoothing timed out";
    }
  };
  fallback.failure = Failure::INTERNAL_ERROR;
  fallback.reason = "Optimization failed or exceeded its deadline";
  try {
    if (interrupted()) {
      finalize_interrupt();
      return fallback;
    }
    if (!std::isfinite(body_radius) || body_radius <= 0 || !topology_valid ||
        original.full_path.poses.size() < 2 || original.segments.empty() ||
        map.geometry().width < 3 || map.geometry().height < 3) {
      fallback.failure = Failure::INVALID_INPUT;
      fallback.reason = "Invalid smoothing input or map geometry";
      return fallback;
    }
    for (const auto & segment : original.segments) {
      if (segment.path.poses.empty()) {
        fallback.failure = Failure::INVALID_INPUT;
        fallback.reason = "Original plan contains an empty segment";
        return fallback;
      }
    }
    // 与前端共用地图语义；额外膨胀覆盖障碍栅格面积和多项式采样间隙。
    const double resolution = map.geometry().resolution;
    const double padding = body_radius + std::sqrt(0.5) * resolution;
    const auto blocked = map.clearanceMask(padding);
    tdt::MinimumSnap::Map binary(map.geometry().height, map.geometry().width);
    for (unsigned int y = 0; y < map.geometry().height; ++y) {
      if (interrupted()) {
        finalize_interrupt();
        return fallback;
      }
      for (unsigned int x = 0; x < map.geometry().width; ++x) {
        binary(y, x) = blocked.data[static_cast<size_t>(y) * map.geometry().width + x] ? 0 : 255;
      }
    }
    tdt::MinimumSnap solver;
    solver.setMap(binary, resolution, map.geometry().origin_x, map.geometry().origin_y);
    solver.setOrder(6);  // 六个系数，即五次多项式。
    solver.setMaxDx(3);  // 最小化 jerk，跨全部 NORMAL/CONNECTOR 保证 C2 连续。
    solver.setStrictCollision(true);
    solver.setDt(resolution * 0.25);
    // 仅传递外部取消给求解器；超时由 setTL 独立区分，避免将超时误判为取消。
    solver.setCancelChecker(is_cancelled);
    // 按原始折线弧长选点，保留转角；只去掉重复位置及短共线边。
    std::vector<Eigen::Vector2f> points;
    for (const auto & pose : original.full_path.poses) {
      const auto & p = pose.pose.position;
      Eigen::Vector2f next(p.x, p.y);
      if (!next.allFinite()) {
        fallback.failure = Failure::INVALID_INPUT;
        fallback.reason = "Original path contains non-finite coordinates";
        return fallback;
      }
      if (!points.empty() && (next - points.back()).norm() < 1e-5) {
        continue;
      }
      if (points.size() >= 2) {
        const auto a = points.back() - points[points.size() - 2];
        const auto b = next - points.back();
        if (a.dot(b) > 0 && std::abs(a.x() * b.y() - a.y() * b.x()) < 1e-4 * a.norm() * b.norm() &&
            (next - points[points.size() - 2]).norm() < config_.control_spacing) {
          points.pop_back();
        }
      }
      points.push_back(next);
    }
    if (interrupted()) {
      finalize_interrupt();
      return fallback;
    }
    if (points.size() < 2 || points.size() > 100000) {
      fallback.failure = points.size() > 100000
        ? Failure::CONTROL_POINT_BUDGET_EXCEEDED
        : Failure::INVALID_INPUT;
      fallback.reason = points.size() > 100000
        ? "Original path point count exceeds simplification limit"
        : "Original path collapsed to fewer than 2 distinct points";
      return fallback;
    }
    // Douglas-Peucker 简化保留拐角，随后按距离补点，控制稠密 QP 的规模。
    std::vector<bool> keep(points.size(), false);
    keep.front() = keep.back() = true;
    std::function<void(size_t, size_t, int)> simplify = [&](size_t first, size_t last, int depth) {
      if (depth > 48) {
        throw std::runtime_error("Path simplification budget exceeded");
      }
      if (last <= first + 1 || interrupted()) {
        return;
      }
      const Eigen::Vector2f delta = points[last] - points[first];
      double maximum = 0.;
      size_t selected = (first + last) / 2;
      for (size_t j = first + 1; j < last; ++j) {
        const double f = delta.squaredNorm() > 1e-12
                           ? std::clamp(static_cast<double>((points[j] - points[first]).dot(delta) /
                                                            delta.squaredNorm()),
                               0.0, 1.0)
                           : 0.0;
        const double distance = (points[j] - points[first] - f * delta).norm();
        if (distance > maximum) {
          maximum = distance;
          selected = j;
        }
      }
      if (maximum > std::min(0.04, config_.control_spacing * 0.1) ||
          solver.lineInObsticle(points[first], points[last])) {
        keep[selected] = true;
        simplify(first, selected, depth + 1);
        simplify(selected, last, depth + 1);
      }
    };
    simplify(0, points.size() - 1, 0);
    if (interrupted()) {
      finalize_interrupt();
      return fallback;
    }
    std::vector<Eigen::Vector2f> controls{points.front()};
    for (size_t i = 1; i < points.size(); ++i) {
      if (!keep[i]) {
        continue;
      }
      const Eigen::Vector2f start = controls.back();
      const double length = (points[i] - start).norm();
      const size_t count =
        std::max(1, static_cast<int>(std::ceil(length / config_.control_spacing)));
      if (controls.size() + count > 256) {
        fallback.failure = Failure::CONTROL_POINT_BUDGET_EXCEEDED;
        fallback.reason = "Control point budget exceeded";
        return fallback;
      }
      for (size_t j = 1; j <= count; ++j) {
        controls.push_back(start + (points[i] - start) * (static_cast<float>(j) / count));
      }
    }
    points = std::move(controls);
    const auto connector_ranges = extractConnectorArcRanges(original);
    std::vector<double> base_times;
    std::vector<double> control_arcs;
    std::string time_alloc_reason;
    if (!allocateVelocityProfileTimes(
          points, connector_ranges, config_, boundary, base_times, control_arcs, time_alloc_reason))
    {
      fallback.failure = Failure::KINEMATIC_LIMIT_EXCEEDED;
      fallback.reason = time_alloc_reason;
      return fallback;
    }

    // 若当前快照含 MOVING 动态障碍，预计算原始 FMM 路径的速度场积分风险基线。
    const auto dyn_obs = map.dynamicObstacles();
    bool has_moving_tracks = false;
    if (dyn_obs) {
      for (const auto & tr : dyn_obs->tracks) {
        if (tr.state == map_server::TrackState::MOVING) {
          has_moving_tracks = true;
          break;
        }
      }
    }
    const map_server::VelocityFieldGenerator vf_gen(config_.velocity_field);
    std::pair<double, double> fmm_vf_risk{0.0, 0.0};
    if (has_moving_tracks && config_.velocity_field.enabled) {
      fmm_vf_risk = computeVelocityFieldRisk(original.full_path, vf_gen, dyn_obs->tracks);
    }

    for (int attempt = 0; attempt < config_.topology_iterations && !interrupted(); ++attempt) {
      std::vector<double> current_times = base_times;
      tdt::MinimumSnap::SolveOutput output;
      bool solved_within_kinematics = false;

      for (int scale_round = 0; scale_round <= config_.time_scaling_iterations && !interrupted(); ++scale_round) {
        tdt::MinimumSnap::SolveInput input;
        input.setPath(points, false);
        input.setBackend(tdt::MinimumSnap::Backend::OSQPCorridor);
        input.setNormTime(true);
        input.setTimeAllocated(current_times);
        input.setMaxSpeed(static_cast<float>(config_.max_speed));
        input.setMaxAcc(static_cast<float>(config_.max_acceleration));
        input.setCollisionCheckIter(config_.collision_iterations);
        input.setMaxCorridorRange(static_cast<float>(config_.corridor_range * std::pow(0.5, attempt)));
        if (boundary.use_init_vel) {
          input.setInitVel(boundary.init_vel.cast<float>());
        } else {
          input.setInitVel(Eigen::Vector2f::Zero());
        }
        if (boundary.use_init_acc) {
          input.setInitAcc(boundary.init_acc.cast<float>());
        }
        if (boundary.fix_end_vel) {
          input.setEndVel(boundary.end_vel.cast<float>());
        } else {
          input.clearEndVel();
        }

        solver.setTL(std::max(1e-6, std::chrono::duration<double>(deadline - Clock::now()).count()));
        output = solver.solve(input);
        if (!output.success || output.path.size() < 2 || interrupted()) {
          break;
        }

        // 解析复检峰值速度、峰值加速度与通道限速，超限时轻量时间缩放重解（最多 1~2 次）。
        if (!output.polyCoeffs.empty() && output.polyCoeffs.size() == output.segmentDurations.size()) {
          std::vector<double> per_seg_scale;
          const double max_scale = evaluateKinematicScale(
            output.segmentDurations, output.polyCoeffs, connector_ranges,
            config_.max_speed, config_.max_acceleration, config_.connector_speed, per_seg_scale);
          if (max_scale <= 1.02) {
            solved_within_kinematics = true;
            break;
          }
          if (scale_round < config_.time_scaling_iterations) {
            if (per_seg_scale.size() == current_times.size()) {
              for (size_t k = 0; k < current_times.size(); ++k) {
                current_times[k] *= per_seg_scale[k];
              }
            } else {
              const double uniform = std::min(max_scale, 1.5);
              for (auto & t : current_times) {
                t *= uniform;
              }
            }
            continue;
          }
          // 缩放次数耗尽后仍超速/超加速度：若仅轻度超限（<=1.25x）且边界有效仍可放行，否则拒绝。
          if (max_scale <= 1.25) {
            solved_within_kinematics = true;
          } else {
            fallback.failure = Failure::KINEMATIC_LIMIT_EXCEEDED;
            fallback.reason = "Smoothed trajectory exceeds kinematic limits after time scaling";
          }
          break;
        } else {
          solved_within_kinematics = true;
          break;
        }
      }

      if (!output.success || output.path.size() < 2 || interrupted()) {
        const auto solver_failure = output.failure != tdt::MinimumSnap::Failure::None
          ? output.failure
          : solver.getLastFailure();
        if (solver_failure != tdt::MinimumSnap::Failure::None) {
          fallback.failure = mapSolverFailure(solver_failure);
          fallback.reason = formatSolverReason(solver_failure, solver.getLastError());
        } else if (output.path.size() < 2) {
          fallback.failure = Failure::SOLVER_NUMERICAL_ERROR;
          fallback.reason = "Solver returned fewer than 2 trajectory samples";
        }
        if (interrupted() || !isRetryableWithNarrowerCorridor(solver_failure)) {
          break;
        }
        continue;
      }
      if (!solved_within_kinematics) {
        continue;
      }

      nav_msgs::msg::Path curve;
      curve.header = original.full_path.header;
      for (size_t j = 0; j < output.path.size(); ++j) {
        Pose pose;
        pose.header = curve.header;
        pose.pose.position.x = output.path[j].x();
        pose.pose.position.y = output.path[j].y();
        const auto delta = j + 1 < output.path.size() ? output.path[j + 1] - output.path[j]
                                                      : output.path[j] - output.path[j - 1];
        const double yaw = std::atan2(delta.y(), delta.x());
        pose.pose.orientation.z = std::sin(yaw * 0.5);
        pose.pose.orientation.w = std::cos(yaw * 0.5);
        curve.poses.push_back(pose);
      }
      curve.poses.front() = original.full_path.poses.front();
      curve.poses.back() = original.full_path.poses.back();
      // 端点精确恢复后再完整复检；不允许采样或浮点误差绕过地图检查。
      bool clear = true;
      for (size_t j = 1; j < curve.poses.size() && clear; ++j) {
        const auto & a = curve.poses[j - 1].pose.position;
        const auto & b = curve.poses[j].pose.position;
        clear = !solver.lineInObsticle(Eigen::Vector2f(a.x, a.y), Eigen::Vector2f(b.x, b.y));
        if (j % 128 == 0 && interrupted()) {
          finalize_interrupt();
          return fallback;
        }
      }
      if (!clear) {
        fallback.failure = Failure::ENDPOINT_COLLISION;
        fallback.reason = "Smoothed curve collided after endpoint restoration";
        continue;
      }

      // 动态速度场绕行保护（不无条件硬化，通过积分代价门控 + 绕行侧检查 + CA-KF 时空复检）。
      if (has_moving_tracks) {
        if (config_.velocity_field.enabled) {
          const auto smooth_vf_risk = computeVelocityFieldRisk(curve, vf_gen, dyn_obs->tracks);
          if (smooth_vf_risk.first > config_.velocity_field_alpha * fmm_vf_risk.first +
                config_.velocity_field_epsilon)
          {
            fallback.failure = Failure::VELOCITY_FIELD_REGRESSED;
            fallback.reason = "Smoothed trajectory regressed velocity-field integral risk (" +
              std::to_string(smooth_vf_risk.first) + " vs FMM " + std::to_string(fmm_vf_risk.first) + ")";
            continue;
          }
          if (boundary.locked_avoidance_side != 0) {
            const int candidate_side = evaluateAvoidanceSide(curve, dyn_obs->tracks);
            if (candidate_side != 0 && candidate_side != boundary.locked_avoidance_side) {
              fallback.failure = Failure::VELOCITY_FIELD_REGRESSED;
              fallback.reason = "Smoothed trajectory flipped locked avoidance side";
              continue;
            }
          }
        }
        if (!output.polyCoeffs.empty() &&
            !checkSpacetimeTracksClear(output.segmentDurations, output.polyCoeffs,
              dyn_obs->tracks, body_radius, config_.dynamic_check_horizon_s))
        {
          fallback.failure = Failure::DYNAMIC_COLLISION;
          fallback.reason = "TimedTrajectory intersects predicted moving obstacle trajectory";
          continue;
        }
      }

      try {
        auto candidate = split(original, std::move(curve), body_radius + resolution * 0.25);
        if (topology_valid(candidate) && !interrupted()) {
          Result ok;
          ok.plan = std::move(candidate);
          ok.smoothed = true;
          ok.failure = Failure::NONE;
          if (!output.polyCoeffs.empty() && output.polyCoeffs.size() == output.segmentDurations.size()) {
            ok.segment_durations = std::move(output.segmentDurations);
            ok.poly_coeffs = std::move(output.polyCoeffs);
            ok.total_duration_s = std::accumulate(
              ok.segment_durations.begin(), ok.segment_durations.end(), 0.0);
            ok.has_timed_trajectory = ok.total_duration_s > 0.0;
          }
          return ok;
        }
        fallback.failure = Failure::TOPOLOGY_VIOLATED;
        fallback.reason = "Smoothed path violates topology";
      } catch (const std::exception & error) {
        fallback.failure = Failure::TOPOLOGY_VIOLATED;
        fallback.reason = error.what();
      }
    }
  } catch (const std::exception & error) {
    fallback.failure = Failure::INTERNAL_ERROR;
    fallback.reason = error.what();
  }
  finalize_interrupt();
  return fallback;
}
}  // namespace minimum_jerk_smoother
