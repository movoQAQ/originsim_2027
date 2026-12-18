#include "nav_executor/route_monitor.hpp"
#include "minco_controller/trajectory_safety.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace nav_executor
{
RouteMonitor::RouteMonitor(RouteMonitorConfig config)
: config_(config), velocity_field_(config.velocity_field)
{
  for (const double value : {config.deviation_distance,
         config.deviation_duration,
         config.stall_duration,
         config.minimum_command_speed,
         config.minimum_progress,
         config.maximum_sample_gap,
         config.blocked_lookahead_distance,
         config.blocked_maximum_sample_gap,
         config.dynamic_lookahead_distance,
         config.ca_prediction_horizon_s})
  {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument(
        "RouteMonitor thresholds and durations must be finite and positive");
    }
  }
  if (!std::isfinite(config.blocked_safety_margin) || config.blocked_safety_margin < 0.0 ||
      config.blocked_confirmations < 1 || !std::isfinite(config.dynamic_trigger_phi) ||
      config.dynamic_trigger_phi <= 0.0 || config.dynamic_trigger_phi >= 1.0)
  {
    throw std::invalid_argument("Invalid path blocked margin or confirmation count");
  }
}

void RouteMonitor::reset()
{
  identity_.reset();
  previous_sample_.reset();
  deviation_since_.reset();
  stall_since_.reset();
  progress_anchor_ = 0.0;
  observe_segment_hint_.reset();
  cached_path_identity_.reset();
  path_arcs_.clear();
  resetBlocked();
}

void RouteMonitor::resetBlocked()
{
  blocked_identity_.reset();
  blocked_map_stamp_.reset();
  blocked_sample_.reset();
  blocked_since_.reset();
  blocked_count_ = 0;
  blocked_segment_hint_.reset();
}

bool RouteMonitor::ensurePathArcs(const nav_msgs::msg::Path & path, PlanIdentity identity)
{
  const auto & first = path.poses.front().pose.position;
  const auto & last = path.poses.back().pose.position;
  if (cached_path_identity_ && *cached_path_identity_ == identity &&
    path_arcs_.size() == path.poses.size() &&
    cached_first_.x == first.x && cached_first_.y == first.y &&
    cached_last_.x == last.x && cached_last_.y == last.y)
  {
    return true;
  }
  path_arcs_.clear();
  path_arcs_.reserve(path.poses.size());
  double arc = 0.0;
  auto previous = first;
  for (size_t i = 0; i < path.poses.size(); ++i) {
    const auto & point = path.poses[i].pose.position;
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
      cached_path_identity_.reset();
      path_arcs_.clear();
      return false;
    }
    if (i > 0) {
      arc += std::hypot(point.x - previous.x, point.y - previous.y);
    }
    path_arcs_.push_back(arc);
    previous = point;
  }
  cached_path_identity_ = identity;
  cached_first_ = first;
  cached_last_ = last;
  observe_segment_hint_.reset();
  blocked_segment_hint_.reset();
  return true;
}

bool RouteMonitor::projectToPath(
  const nav_msgs::msg::Path & path,
  PlanIdentity identity,
  const geometry_msgs::msg::Point & position,
  std::optional<size_t> & hint_segment,
  double & out_distance,
  double & out_progress)
{
  if (!ensurePathArcs(path, identity)) {
    return false;
  }
  const size_t count = path.poses.size();
  if (count == 1) {
    const auto & p = path.poses.front().pose.position;
    out_distance = std::hypot(position.x - p.x, position.y - p.y);
    out_progress = 0.0;
    hint_segment = 0;
    return true;
  }

  double best_dist2 = std::numeric_limits<double>::infinity();
  double best_progress = 0.0;
  size_t best_idx = 1;

  const auto evaluateSegment = [&](size_t i) {
    const auto & a = path.poses[i - 1].pose.position;
    const auto & b = path.poses[i].pose.position;
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double length = path_arcs_[i] - path_arcs_[i - 1];
    const double fraction = length > 1e-9 ?
      std::clamp(((position.x - a.x) * dx + (position.y - a.y) * dy) / (length * length), 0.0, 1.0) :
      0.0;
    const double ex = position.x - a.x - fraction * dx;
    const double ey = position.y - a.y - fraction * dy;
    const double dist2 = ex * ex + ey * ey;
    if (dist2 < best_dist2) {
      best_dist2 = dist2;
      best_progress = path_arcs_[i - 1] + fraction * length;
      best_idx = i;
    }
  };

  size_t window_lo = 1;
  size_t window_hi = count;
  bool used_local_window = false;
  if (hint_segment && *hint_segment >= 1 && *hint_segment < count) {
    const double center_arc = path_arcs_[*hint_segment];
    const double lo_arc = std::max(0.0, center_arc - 2.0);
    const double hi_arc = std::min(path_arcs_.back(), center_arc + 3.0);
    const auto it_lo = std::lower_bound(path_arcs_.begin() + 1, path_arcs_.end(), lo_arc);
    const auto it_hi = std::upper_bound(path_arcs_.begin() + 1, path_arcs_.end(), hi_arc);
    window_lo = std::max<size_t>(1, static_cast<size_t>(it_lo - path_arcs_.begin()));
    window_hi = std::min(count, static_cast<size_t>(it_hi - path_arcs_.begin()) + 1);
    used_local_window = true;
    for (size_t i = window_lo; i < window_hi; ++i) {
      evaluateSegment(i);
    }
  }

  const double fallback_thresh2 = config_.deviation_distance * config_.deviation_distance;
  if (!used_local_window || best_dist2 > fallback_thresh2) {
    for (size_t i = 1; i < window_lo; ++i) {
      evaluateSegment(i);
    }
    for (size_t i = window_hi; i < count; ++i) {
      evaluateSegment(i);
    }
    if (!used_local_window) {
      for (size_t i = window_lo; i < window_hi; ++i) {
        evaluateSegment(i);
      }
    }
  }

  hint_segment = best_idx;
  out_distance = std::sqrt(best_dist2);
  out_progress = best_progress;
  return true;
}

std::optional<ReplanEvent> RouteMonitor::observeBlocked(const nav_msgs::msg::Path & path,
  PlanIdentity identity,
  const geometry_msgs::msg::PoseStamped & pose,
  const map_server::MapView & grid,
  int64_t map_stamp,
  const map_server::Footprint & footprint,
  TaskManager::Clock::time_point now,
  const std::shared_ptr<const minco_controller::TimedTrajectory> & timed_trajectory,
  int64_t ros_now_ns,
  double nominal_speed_mps)
{
  const auto & position = pose.pose.position;
  if (!config_.enabled || !config_.path_blocked_enabled || path.poses.empty() ||
      path.header.frame_id.empty() || path.header.frame_id != pose.header.frame_id ||
      !std::isfinite(position.x) || !std::isfinite(position.y) || footprint.size() < 3 || map_stamp <= 0 || grid.geometry().width == 0 ||
      grid.geometry().height == 0)
  {
    resetBlocked();
    return std::nullopt;
  }
  if (!blocked_identity_ || *blocked_identity_ != identity ||
      (blocked_sample_ &&
        (now < *blocked_sample_ || std::chrono::duration<double>(now - *blocked_sample_).count() >
                                     config_.blocked_maximum_sample_gap)))
  {
    resetBlocked();
    blocked_identity_ = identity;
  }
  if (blocked_map_stamp_ && map_stamp <= *blocked_map_stamp_) {
    if (map_stamp < *blocked_map_stamp_) {
      resetBlocked();
    }
    return std::nullopt;
  }
  blocked_map_stamp_ = map_stamp;
  blocked_sample_ = now;

  // 将机器人投影到路径后沿前向弧长检查，兼容重复路点与曲线路径
  double best_distance = 0.0;
  double progress = 0.0;
  if (!projectToPath(path, identity, position, blocked_segment_hint_, best_distance, progress)) {
    resetBlocked();
    return std::nullopt;
  }
  const double total_arc = path_arcs_.back();
  const double end = std::min(total_arc, progress + config_.blocked_lookahead_distance);
  double blocked_ahead = -1.0;
  const auto & safety = safety_cache_.get(grid, footprint, config_.blocked_safety_margin);
  const double yaw = tf2::getYaw(pose.pose.orientation);
  if (path.poses.size() > 1) {
    const auto start_it = std::lower_bound(path_arcs_.begin() + 1, path_arcs_.end(), progress);
    for (size_t i = static_cast<size_t>(start_it - path_arcs_.begin()); i < path.poses.size(); ++i) {
      const double seg_start = path_arcs_[i - 1];
      if (seg_start > end) {
        break;
      }
      const double seg_end = path_arcs_[i];
      const double length = seg_end - seg_start;
      if (length > 1e-9 && seg_end >= progress) {
        const auto & previous = path.poses[i - 1].pose.position;
        const auto & point = path.poses[i].pose.position;
        const double lo = std::clamp((progress - seg_start) / length, 0.0, 1.0);
        const double hi = std::clamp((end - seg_start) / length, 0.0, 1.0);
        minco_controller::State a, b;
        a.x = previous.x + lo * (point.x - previous.x);
        a.y = previous.y + lo * (point.y - previous.y);
        b.x = previous.x + hi * (point.x - previous.x);
        b.y = previous.y + hi * (point.y - previous.y);
        a.yaw = b.yaw = yaw;
        try {safety.checkMotion(a, b, "RouteMonitor 前向轨迹");}
        catch (const std::runtime_error &) {blocked_ahead = std::max(0.0, seg_start - progress); break;}
      }
    }
  }
  if (blocked_ahead < 0.0) {
    blocked_count_ = 0;
    blocked_since_.reset();
    // 静态/瞬时硬碰撞未阻断时，前瞻检查前方路径是否将穿过移动障碍预测区或速度扩散核心区，
    // 提前触发行进间无停顿绕行规划，避免等障碍贴脸才急刹。
    if (config_.dynamic_avoidance_enabled && path.poses.size() > 1) {
      const auto dyn = grid.dynamicObstacles();
      if (dyn && !dyn->tracks.empty()) {
        bool has_moving = false;
        for (const auto & tr : dyn->tracks) {
          if (tr.state == map_server::TrackState::MOVING) {
            has_moving = true;
            break;
          }
        }
        if (has_moving) {
          const double body_r = safety.vertexExtent() + config_.blocked_safety_margin;

          // 1. 优先直接基于 TimedTrajectory 按统一 ROS 时间轴采样计算自车与 CA-KF 的真实时空交会。
          if (timed_trajectory && timed_trajectory->valid() && ros_now_ns > 0) {
            const double total_dur = timed_trajectory->duration();
            const double t0 = std::clamp(
              static_cast<double>(ros_now_ns - timed_trajectory->startRosNs()) * 1e-9,
              0.0, total_dur);
            const double horizon = std::min(config_.ca_prediction_horizon_s, total_dur - t0);
            if (horizon > 0.05) {
              constexpr double kDt = 0.05;
              const int steps = std::max(1, static_cast<int>(std::ceil(horizon / kDt)));
              double arc_ahead = 0.0;
              Eigen::Vector2d prev_p = timed_trajectory->sampleLocal(t0).pos;
              for (int k = 1; k <= steps; ++k) {
                const double dt_ahead = horizon * static_cast<double>(k) / static_cast<double>(steps);
                const Eigen::Vector2d p_robot = timed_trajectory->sampleLocal(t0 + dt_ahead).pos;
                arc_ahead += (p_robot - prev_p).norm();
                prev_p = p_robot;
                if (arc_ahead > config_.dynamic_lookahead_distance) {
                  break;
                }
                for (const auto & tr : dyn->tracks) {
                  if (tr.state != map_server::TrackState::MOVING) {
                    continue;
                  }
                  const double req = body_r + tr.predictRadius(dt_ahead) + 0.05;
                  if ((p_robot - tr.predictPosition(dt_ahead)).squaredNorm() <= req * req) {
                    return ReplanEvent{identity,
                      ReplanReason::DYNAMIC_AVOIDANCE,
                      arc_ahead,
                      progress,
                      0.0,
                      1u};
                  }
                }
              }
            }
          }

          // 2. 沿前瞻弧长扫描速度扩散场（以及无 TimedTrajectory 时的按速估计时空交会）。
          const double dyn_start = progress + 0.20;
          const double dyn_end = std::min(total_arc, progress + config_.dynamic_lookahead_distance);
          const double est_speed = std::max(0.5, std::isfinite(nominal_speed_mps) ? nominal_speed_mps : 2.5);
          const bool check_fallback_ca = !(timed_trajectory && timed_trajectory->valid() && ros_now_ns > 0);
          if (dyn_end > dyn_start + 1e-3) {
            const auto start_it = std::lower_bound(path_arcs_.begin() + 1, path_arcs_.end(), dyn_start);
            double next_sample_arc = dyn_start;
            constexpr double kSampleStep = 0.15;
            for (size_t i = static_cast<size_t>(start_it - path_arcs_.begin());
                 i < path.poses.size(); ++i)
            {
              const double seg_start = path_arcs_[i - 1];
              if (seg_start > dyn_end) {
                break;
              }
              const double seg_end = path_arcs_[i];
              const double length = seg_end - seg_start;
              if (length <= 1e-9 || seg_end < next_sample_arc) {
                continue;
              }
              const auto & previous = path.poses[i - 1].pose.position;
              const auto & point = path.poses[i].pose.position;
              while (next_sample_arc <= std::min(seg_end, dyn_end) + 1e-9) {
                const double ratio = std::clamp((next_sample_arc - seg_start) / length, 0.0, 1.0);
                const Eigen::Vector2d sample_pt(
                  previous.x + ratio * (point.x - previous.x),
                  previous.y + ratio * (point.y - previous.y));
                const double s_ahead = next_sample_arc - progress;
                const auto vf = velocity_field_.evaluatePoint(sample_pt, dyn->tracks);
                bool conflict = (vf.phi >= config_.dynamic_trigger_phi);
                if (!conflict && check_fallback_ca) {
                  const double t_est = s_ahead / est_speed;
                  if (t_est <= config_.ca_prediction_horizon_s) {
                    for (const auto & tr : dyn->tracks) {
                      if (tr.state != map_server::TrackState::MOVING) {
                        continue;
                      }
                      const double req = body_r + tr.predictRadius(t_est) + 0.05;
                      if ((sample_pt - tr.predictPosition(t_est)).squaredNorm() <= req * req) {
                        conflict = true;
                        break;
                      }
                    }
                  }
                }
                if (conflict) {
                  return ReplanEvent{identity,
                    ReplanReason::DYNAMIC_AVOIDANCE,
                    s_ahead,
                    progress,
                    0.0,
                    1u};
                }
                next_sample_arc += kSampleStep;
              }
            }
          }
        }
      }
    }
    return std::nullopt;
  }
  if (!blocked_since_) {
    blocked_since_ = now;
  }
  ++blocked_count_;
  if (blocked_count_ < static_cast<unsigned int>(config_.blocked_confirmations)) {
    return std::nullopt;
  }
  return ReplanEvent{identity,
    ReplanReason::PATH_BLOCKED,
    blocked_ahead,
    progress,
    std::chrono::duration<double>(now - *blocked_since_).count(),
    blocked_count_};
}

std::optional<ReplanEvent> RouteMonitor::observe(const nav_msgs::msg::Path & path,
  PlanIdentity identity,
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & command,
  TaskManager::Clock::time_point now)
{
  const auto & position = pose.pose.position;
  if (!config_.enabled || path.poses.empty() || path.header.frame_id.empty() ||
      pose.header.frame_id != path.header.frame_id || !std::isfinite(position.x) ||
      !std::isfinite(position.y) || !std::isfinite(command.linear.x) ||
      !std::isfinite(command.linear.y))
  {
    reset();
    return std::nullopt;
  }
  if (!identity_ || *identity_ != identity ||
      (previous_sample_ && (now <= *previous_sample_ ||
                             std::chrono::duration<double>(now - *previous_sample_).count() >
                               config_.maximum_sample_gap)))
  {
    // 跟踪反馈与地图快照频率不同，首次反馈或反馈间隔过长时保留有效的阻塞证据
    previous_sample_.reset();
    deviation_since_.reset();
    stall_since_.reset();
    observe_segment_hint_.reset();
    progress_anchor_ = 0.0;
    if (blocked_identity_ && *blocked_identity_ != identity) {
      resetBlocked();
    }
    identity_ = identity;
  }
  previous_sample_ = now;

  // 向路径段投影，兼容稀疏路点与重复顶点
  double distance = 0.0;
  double progress = 0.0;
  if (!projectToPath(path, identity, position, observe_segment_hint_, distance, progress)) {
    reset();
    return std::nullopt;
  }
  if (distance > config_.deviation_distance) {
    if (!deviation_since_) {
      deviation_since_ = now;
    }
    const double duration = std::chrono::duration<double>(now - *deviation_since_).count();
    if (duration >= config_.deviation_duration) {
      return ReplanEvent{identity, ReplanReason::PATH_DEVIATION, distance, progress, duration};
    }
  } else {
    deviation_since_.reset();
  }

  // 原地旋转与主动制动不计为平移停滞
  if (std::hypot(command.linear.x, command.linear.y) < config_.minimum_command_speed) {
    stall_since_.reset();
  } else {
    if (!stall_since_ || progress - progress_anchor_ >= config_.minimum_progress) {
      stall_since_ = now;
      progress_anchor_ = progress;
    }
    const double duration = std::chrono::duration<double>(now - *stall_since_).count();
    if (duration >= config_.stall_duration) {
      return ReplanEvent{
        identity, ReplanReason::EXECUTION_STALLED, distance, progress - progress_anchor_, duration};
    }
  }
  return std::nullopt;
}
} // 命名空间 nav_executor
