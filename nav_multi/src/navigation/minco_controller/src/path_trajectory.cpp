#include "minco_controller/path_trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace minco_controller
{
namespace
{
double wrap(double angle) {return std::atan2(std::sin(angle), std::cos(angle));}

// MPC 曲率降速默认常量（最大向心加速度已参数化传入）
constexpr double kCurvatureWindow = 0.35;        // 估计曲率时，前后各取多远的路径点
constexpr double kCurvatureEpsilon = 1e-4;       // 小于该曲率就不启用曲率限速
constexpr double kLocalNearestSearchArc = 2.0;   // nearestTime 局部前向弧长窗口，避免自交/发夹弯跳点
constexpr double kNearestFallbackDistSq = 0.25;  // 偏离局部窗口超过 0.5 m 时回退全路径搜索
}


void PathTrajectory::setPath(
  const std::vector<ReferencePoint> & points,
  double speed,
  double acceleration,
  double yaw_rate,
  bool track_yaw,
  const std::vector<std::pair<double, double>> & connector_ranges,
  double connector_speed,
  double max_lateral_acceleration,
  const Eigen::Vector2d & initial_velocity,
  double end_speed_hint)
{
  clear();

  if (points.empty() || !std::isfinite(speed) || speed <= 0.0 ||
    !std::isfinite(acceleration) || acceleration <= 0.0 ||
    !std::isfinite(yaw_rate) || yaw_rate <= 0.0 ||
    !std::isfinite(max_lateral_acceleration) || max_lateral_acceleration <= 0.0 ||
    !initial_velocity.allFinite() || !std::isfinite(end_speed_hint) || end_speed_hint < 0.0)
  {
    throw std::invalid_argument("局部参考路径或参考运动上限无效");
  }

  for (const auto & point : points) {
    if (!point.pos.allFinite() || !std::isfinite(point.heading_yaw)) {
      throw std::invalid_argument("局部路径包含无效坐标或朝向");
    }
  }

  knots_.reserve(points.size());
  knots_.push_back({points.front().pos, track_yaw ? points.front().heading_yaw : 0.0});

  for (size_t i = 1; i < points.size(); ++i) {
    const auto previous = knots_.back();
    const auto delta = points[i].pos - previous.position;

    const double distance = delta.norm();
    const double yaw_delta = track_yaw ? wrap(points[i].heading_yaw - previous.yaw) : 0.0;

    if (distance < 1e-9 && std::abs(yaw_delta) < 1e-9) {
      continue;
    }

    // 避免对本就密集的规划/平滑路径做无条件 2x 细分。
    const double subdivisions = std::max({1.0, std::ceil(distance / 0.05), std::ceil(std::abs(yaw_delta) / 0.1)});

    if (subdivisions + knots_.size() > 100000) {
      throw std::invalid_argument("局部参考路径点数超过十万个，拒绝执行");
    }

    const int count = static_cast<int>(subdivisions);
    for (int j = 1; j <= count; ++j) {
      const double fraction = static_cast<double>(j) / count;
      knots_.push_back({previous.position + fraction * delta,
        previous.yaw + fraction * yaw_delta, previous.distance + fraction * distance});
    }
  }

  const double length = knots_.back().distance;

  // 双滑动指针 O(N) 弧长插值与曲率估计，避免每节点三次二分查找。
  const auto interpolateWithHint = [this](double s, size_t & idx) -> Eigen::Vector2d {
    const size_t n = knots_.size();
    if (n <= 1 || s <= 0.0) {return knots_.front().position;}
    if (s >= knots_.back().distance) {return knots_.back().position;}
    while (idx + 1 < n && knots_[idx + 1].distance < s) {
      ++idx;
    }
    const auto & prev = knots_[idx];
    const auto & next = knots_[idx + 1];
    const double ds = next.distance - prev.distance;
    if (ds < 1e-9) {return next.position;}
    const double ratio = std::clamp((s - prev.distance) / ds, 0.0, 1.0);
    return prev.position + ratio * (next.position - prev.position);
  };

  // 计算起点二维初速度沿首段切向的可行投影，热切轨时不再强行归零。
  double v0 = 0.0;
  for (size_t i = 1; i < knots_.size(); ++i) {
    const Eigen::Vector2d d = knots_[i].position - knots_[0].position;
    const double norm = d.norm();
    if (norm > 1e-6) {
      v0 = std::clamp(initial_velocity.dot(d / norm), 0.0, speed);
      break;
    }
  }
  const double v_end = std::clamp(end_speed_hint, 0.0, speed);

  size_t left_idx = 0;
  size_t right_idx = 0;
  for (size_t i = 0; i < knots_.size(); ++i) {
    auto & knot = knots_[i];
    const double start_ramp = std::sqrt(v0 * v0 + 2.0 * acceleration * std::max(0.0, knot.distance));
    const double end_ramp = std::sqrt(v_end * v_end + 2.0 * acceleration * std::max(0.0, length - knot.distance));
    knot.speed = std::min({speed, start_ramp, end_ramp});

    const double s = knot.distance;
    const Eigen::Vector2d p0 = interpolateWithHint(std::max(0.0, s - kCurvatureWindow), left_idx);
    const Eigen::Vector2d & p1 = knot.position;
    const Eigen::Vector2d p2 = interpolateWithHint(std::min(length, s + kCurvatureWindow), right_idx);

    const Eigen::Vector2d a = p1 - p0;
    const Eigen::Vector2d b = p2 - p1;
    const Eigen::Vector2d c = p2 - p0;
    const double denominator = a.norm() * b.norm() * c.norm();
    if (denominator >= 1e-8) {
      const double cross = a.x() * c.y() - a.y() * c.x();
      const double curvature = 2.0 * std::abs(cross) / denominator;
      if (std::isfinite(curvature) && curvature > kCurvatureEpsilon) {
        const double curve_speed = std::sqrt(max_lateral_acceleration / curvature);
        knot.speed = std::min(knot.speed, curve_speed);
      }
    }
  }

  // Connector 路段限速
  if (!connector_ranges.empty()) {
    for (auto & knot : knots_) {
      for (const auto & range : connector_ranges) {
        if (knot.distance >= range.first && knot.distance <= range.second) {
          knot.speed = std::min(knot.speed, connector_speed);
          break;
        }
      }
    }
  }

  // 找到接近 180 度折返的位置，并要求在那里停下来
  Eigen::Vector2d previous_delta(0.0, 0.0);
  bool have_previous_delta = false;

  for (size_t i = 1; i < knots_.size(); ++i) {
    const auto delta = knots_[i].position - knots_[i - 1].position;

    // 同一个位置、只有朝向变化的点，先跳过。
    if (delta.norm() < 1e-9) {
      continue;
    }

    // 前后两段的移动方向几乎相反，说明这里需要折返
    if (have_previous_delta &&
        previous_delta.dot(delta) < -0.95 * previous_delta.norm() * delta.norm())
    {
      knots_[i - 1].stop = true;
      knots_[i - 1].speed = 0.0;
    }

    previous_delta = delta;
    have_previous_delta = true;
  }

  // 纯原地转向段与角速度耦合限速
  bool need_midpoint = false;
  for (size_t i = 1; i < knots_.size(); ++i) {
    auto & a = knots_[i - 1];
    auto & b = knots_[i];
    const double ds = b.distance - a.distance;
    const double dyaw = std::abs(b.yaw - a.yaw);
    if (ds < 1e-9) {
      a.speed = b.speed = 0.0;
    } else if (dyaw > 1e-9) {
      const double yaw_speed_limit = yaw_rate * ds / dyaw;
      a.speed = std::min(a.speed, yaw_speed_limit);
      b.speed = std::min(b.speed, yaw_speed_limit);
    }
    if (ds > 1e-9 && a.speed <= 1e-9 && b.speed <= 1e-9) {
      need_midpoint = true;
    }
  }

  // 若存在间距 > 0 但两端均被强制限速为 0 的路段（如两点极短路径或连续折返点），
  // 插入中点提供平滑起停速度剖面，彻底避免后续 2*ds/(a.speed+b.speed) 除零。
  if (need_midpoint) {
    std::vector<Knot> refined;
    refined.reserve(knots_.size() + 4);
    refined.push_back(knots_.front());
    for (size_t i = 1; i < knots_.size(); ++i) {
      const auto & a = knots_[i - 1];
      const auto & b = knots_[i];
      const double ds = b.distance - a.distance;
      if (ds > 1e-9 && a.speed <= 1e-9 && b.speed <= 1e-9) {
        Knot mid;
        mid.position = 0.5 * (a.position + b.position);
        mid.yaw = 0.5 * (a.yaw + b.yaw);
        mid.distance = 0.5 * (a.distance + b.distance);
        double v_mid = std::min(speed, std::sqrt(acceleration * ds));
        const double dyaw = std::abs(b.yaw - a.yaw);
        if (dyaw > 1e-9) {
          v_mid = std::min(v_mid, yaw_rate * ds / dyaw);
        }
        for (const auto & range : connector_ranges) {
          if (mid.distance >= range.first && mid.distance <= range.second) {
            v_mid = std::min(v_mid, connector_speed);
            break;
          }
        }
        mid.speed = v_mid;
        mid.stop = false;
        refined.push_back(mid);
      }
      refined.push_back(b);
    }
    knots_ = std::move(refined);
  }

  // 前向加速度约束
  for (size_t i = 1; i < knots_.size(); ++i) {
    const auto & a = knots_[i - 1];
    auto & b = knots_[i];
    const double ds = b.distance - a.distance;
    b.speed = std::min(b.speed, std::sqrt(a.speed * a.speed + 2.0 * acceleration * ds));
  }

  // 后向加速度约束
  for (size_t i = knots_.size(); i > 1; --i) {
    auto & a = knots_[i - 2];
    const auto & b = knots_[i - 1];
    a.speed = std::min(a.speed, std::sqrt(b.speed * b.speed +
        2.0 * acceleration * (b.distance - a.distance)));
  }

  for (size_t i = 1; i < knots_.size(); ++i) {
    const auto & a = knots_[i - 1];
    auto & b = knots_[i];
    const double ds = b.distance - a.distance;
    double dt = 0.0;
    if (ds > 1e-9) {
      const double speed_sum = a.speed + b.speed;
      dt = speed_sum > 1e-12 ? (2.0 * ds / speed_sum) : (2.0 * std::sqrt(ds / acceleration));
    } else {
      dt = std::abs(b.yaw - a.yaw) / yaw_rate;
    }
    if (!std::isfinite(dt) || dt <= 0.0) {
      throw std::invalid_argument("局部路径有无法分配有效运行时间的路段");
    }
    b.time = a.time + dt;
  }

  // 缓存所有折返停车点时刻，使 nextStopTime 降为 O(log K)。
  stop_times_.clear();
  for (const auto & knot : knots_) {
    if (knot.stop) {
      stop_times_.push_back(knot.time);
    }
  }
}

ReferencePoint PathTrajectory::sample(double time) const
{
  if (empty() || !std::isfinite(time)) {throw std::invalid_argument("局部参考轨迹采样时间无效");}
  ReferencePoint result;
  if (time >= duration() || knots_.size() == 1) {
    result.pos = knots_.back().position;
    result.heading_yaw = knots_.back().yaw;
    for (size_t i = knots_.size(); i > 1; --i) {
      const auto delta = knots_[i - 1].position - knots_[i - 2].position;
      if (delta.squaredNorm() > 1e-18) {
        result.path_tangent_yaw = std::atan2(delta.y(), delta.x());
        break;
      }
    }
    return result;  // Hold the endpoint with zero feedforward velocity.
  }
  time = std::max(0.0, time);
  const auto next = std::upper_bound(knots_.begin(), knots_.end(), time,
    [](double value, const Knot & knot) {return value < knot.time;});
  const auto & a = *(next - 1);
  const auto & b = *next;
  const double dt = b.time - a.time;
  const double elapsed = time - a.time;
  const double ds = b.distance - a.distance;
  const double acceleration = (b.speed - a.speed) / dt;
  const double velocity = a.speed + acceleration * elapsed;
  const double fraction = ds > 1e-9 ?
    std::clamp((a.speed * elapsed + 0.5 * acceleration * elapsed * elapsed) / ds, 0.0, 1.0) :
    elapsed / dt;
  result.pos = a.position + fraction * (b.position - a.position);
  result.heading_yaw = a.yaw + fraction * (b.yaw - a.yaw);
  if (ds > 1e-9) {
    result.path_tangent_yaw = std::atan2(b.position.y() - a.position.y(), b.position.x() - a.position.x());
    result.vel = (b.position - a.position) * (velocity / ds);
    result.yaw_rate = (b.yaw - a.yaw) * velocity / ds;
  } else {
    result.yaw_rate = (b.yaw - a.yaw) / dt;
  }
  return result;
}

void PathTrajectory::sampleKinematics(
  double time,
  Eigen::Vector2d & pos,
  Eigen::Vector2d & vel,
  Eigen::Vector2d & acc) const
{
  const auto pt = sample(time);
  pos = pt.pos;
  vel = pt.vel;
  acc.setZero();
  if (empty() || knots_.size() <= 1 || time >= duration()) {
    return;
  }
  const double clamped = std::max(0.0, time);
  const auto next = std::upper_bound(knots_.begin(), knots_.end(), clamped,
    [](double value, const Knot & knot) {return value < knot.time;});
  const auto & a = *(next - 1);
  const auto & b = *next;
  const double dt = b.time - a.time;
  const double ds = b.distance - a.distance;
  if (dt > 1e-9 && ds > 1e-9) {
    const double a_tangential = (b.speed - a.speed) / dt;
    acc = (b.position - a.position) * (a_tangential / ds);
  }
}


double PathTrajectory::nextStopTime(double minimum_time) const
{
  const auto it = std::lower_bound(stop_times_.begin(), stop_times_.end(), minimum_time);
  if (it != stop_times_.end()) {
    return *it;
  }
  // 前方没有停车点，就允许一直跟踪到整条轨迹末尾。
  return duration();
}


double PathTrajectory::nearestTime(
  const State & state,
  double minimum_time,
  double maximum_time) const
{
  if (empty()) {
    throw std::logic_error("局部控制器没有参考路径");
  }

  const double total_duration = duration();
  minimum_time = std::clamp(minimum_time, 0.0, total_duration);

  if (maximum_time < 0.0) {
    maximum_time = total_duration;
  } else {
    maximum_time = std::clamp(maximum_time, minimum_time, total_duration);
  }

  if (knots_.size() <= 1 || minimum_time >= total_duration) {
    return minimum_time;
  }

  // 二分定位 minimum_time 所在的首个候选路段。
  const auto first_after = std::upper_bound(
    knots_.begin(), knots_.end(), minimum_time,
    [](double value, const Knot & knot) {return value < knot.time;});
  size_t start_idx = static_cast<size_t>(first_after - knots_.begin());
  if (start_idx == 0) {start_idx = 1;}
  if (start_idx >= knots_.size()) {return minimum_time;}

  double best_distance = std::numeric_limits<double>::infinity();
  double best_time = minimum_time;
  const Eigen::Vector2d position(state.x, state.y);

  const auto evaluateSegment = [&](size_t i) {
    const auto & a = knots_[i - 1];
    const auto & b = knots_[i];
    const auto delta = b.position - a.position;
    const double ds = b.distance - a.distance;
    const double dt = b.time - a.time;

    const auto fractionAtTime = [&](double time) {
      const double elapsed = std::clamp(time - a.time, 0.0, dt);
      if (ds > 1e-9) {
        const double travelled = a.speed * elapsed + 0.5 * (b.speed - a.speed) / dt * elapsed * elapsed;
        return std::clamp(travelled / ds, 0.0, 1.0);
      }
      return elapsed / dt;
    };

    const double first_fraction = (minimum_time <= a.time) ? 0.0 : fractionAtTime(minimum_time);
    const double last_fraction = (maximum_time >= b.time) ? 1.0 : fractionAtTime(maximum_time);

    double fraction;
    if (ds > 1e-9) {
      fraction = (position - a.position).dot(delta) / delta.squaredNorm();
    } else {
      fraction = wrap(state.yaw - a.yaw) / (b.yaw - a.yaw);
    }

    // 投影点必须落在允许的进度范围内
    fraction = std::clamp(fraction, first_fraction, last_fraction);

    const double squared_distance =
      (position - a.position - fraction * delta).squaredNorm() +
      (ds > 1e-9 ? 0.0 :
        0.01 * std::pow(wrap(state.yaw - (a.yaw + fraction * (b.yaw - a.yaw))), 2));

    // 距离几乎相同时，保留先找到的、更靠前的路径段
    if (squared_distance + 1e-10 < best_distance) {
      const double v = std::sqrt(
        std::max(0.0, a.speed * a.speed + 2.0 * (b.speed - a.speed) / dt * fraction * ds));

      double elapsed;
      if (ds > 1e-9) {
        if (fraction * ds > 1e-12) {
          elapsed = 2.0 * fraction * ds / (a.speed + v);
        } else {
          elapsed = 0.0;
        }
      } else {
        elapsed = fraction * dt;
      }

      best_time = std::clamp(a.time + elapsed, minimum_time, maximum_time);
      best_distance = squared_distance;
    }
  };

  // 先在局部前向弧长窗口内搜索，既将 50 Hz 复杂度降至 O(log N + W)，又防止自交/发夹弯误跳点。
  const double window_arc_end = knots_[start_idx - 1].distance + kLocalNearestSearchArc;
  size_t i = start_idx;
  for (; i < knots_.size(); ++i) {
    if (knots_[i - 1].time > maximum_time || knots_[i - 1].distance > window_arc_end) {
      break;
    }
    evaluateSegment(i);
  }

  // 若机器人偏离局部窗口超过阈值（如大范围重定位），平滑续搜剩余路段以保留全局兜底。
  if (best_distance > kNearestFallbackDistSq) {
    for (; i < knots_.size(); ++i) {
      if (knots_[i - 1].time > maximum_time) {
        break;
      }
      evaluateSegment(i);
    }
  }

  return best_time;
}

}  // namespace minco_controller
