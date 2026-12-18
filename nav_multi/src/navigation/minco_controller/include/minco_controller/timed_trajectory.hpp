#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>

namespace minco_controller
{

struct TimedTrajectorySample
{
  Eigen::Vector2d pos{0.0, 0.0};
  Eigen::Vector2d vel{0.0, 0.0};
  Eigen::Vector2d acc{0.0, 0.0};
  Eigen::Vector2d jerk{0.0, 0.0};
  double tangent_yaw{0.0};
};

// L3 -> L4 统一连续时空五次多项式轨迹（物理时间升幂系数 [c0..c5]）
// 严格禁止对 TimedTrajectory 进行二次梯形重参数化。
class TimedTrajectory
{
public:
  using PolyCoeff = Eigen::Matrix<double, 6, 2>;

  TimedTrajectory() = default;

  TimedTrajectory(
    std::string frame_id,
    int64_t t_start_ros_ns,
    std::vector<double> segment_durations,
    std::vector<PolyCoeff> poly_coeffs)
  : frame_id_(std::move(frame_id)),
    t_start_ros_ns_(t_start_ros_ns),
    segment_durations_(std::move(segment_durations)),
    poly_coeffs_(std::move(poly_coeffs))
  {
    rebuildIndex();
  }

  void setStartRosNs(int64_t t_start_ros_ns) { t_start_ros_ns_ = t_start_ros_ns; }
  int64_t startRosNs() const { return t_start_ros_ns_; }
  const std::string & frameId() const { return frame_id_; }
  double duration() const { return total_duration_s_; }
  bool empty() const { return segment_durations_.empty() || poly_coeffs_.empty(); }
  bool valid() const { return !empty() && total_duration_s_ > 0.0; }
  size_t segmentCount() const { return segment_durations_.size(); }
  const std::vector<double> & segmentDurations() const { return segment_durations_; }
  const std::vector<PolyCoeff> & polyCoeffs() const { return poly_coeffs_; }

  TimedTrajectorySample sampleAtRosNs(int64_t ros_time_ns) const
  {
    const double t_local = static_cast<double>(ros_time_ns - t_start_ros_ns_) * 1e-9;
    return sampleLocal(t_local);
  }

  TimedTrajectorySample sampleLocal(double t_local) const
  {
    if (empty() || !std::isfinite(t_local)) {
      throw std::invalid_argument("TimedTrajectory 采样时间无效或轨迹为空");
    }

    TimedTrajectorySample out;
    if (t_local >= total_duration_s_) {
      const size_t last = segment_durations_.size() - 1;
      const double T = segment_durations_[last];
      evaluateSegment(last, T, out);
      // 超过末端时刻保持终点位置、零速度与零加速度，但保留末端切线方向。
      const double end_yaw = out.tangent_yaw;
      out.vel.setZero();
      out.acc.setZero();
      out.jerk.setZero();
      out.tangent_yaw = end_yaw;
      return out;
    }

    const double clamped = std::max(0.0, t_local);
    size_t seg = findSegment(clamped);
    const double tau = std::clamp(clamped - segment_starts_[seg], 0.0, segment_durations_[seg]);
    evaluateSegment(seg, tau, out);
    return out;
  }

  // 在 [min_time, max_time] 范围内定位距当前位置最近的轨迹局部时间，用于防漂移与进度观测。
  double nearestLocalTime(
    const Eigen::Vector2d & position,
    double min_time = 0.0,
    double max_time = -1.0) const
  {
    if (empty()) {
      return 0.0;
    }
    const double lo = std::clamp(min_time, 0.0, total_duration_s_);
    const double hi = (max_time < 0.0) ? total_duration_s_ : std::clamp(max_time, lo, total_duration_s_);
    if (hi <= lo + 1e-9) {
      return lo;
    }

    // 粗搜索（步长 0.04 s）+ 局部黄金分割/二次细化
    constexpr double kCoarseStep = 0.04;
    const int steps = std::max(1, static_cast<int>(std::ceil((hi - lo) / kCoarseStep)));
    double best_t = lo;
    double best_d2 = std::numeric_limits<double>::infinity();
    for (int i = 0; i <= steps; ++i) {
      const double t = lo + (hi - lo) * static_cast<double>(i) / static_cast<double>(steps);
      const auto s = sampleLocal(t);
      const double d2 = (s.pos - position).squaredNorm();
      if (d2 < best_d2) {
        best_d2 = d2;
        best_t = t;
      }
    }

    // 局部牛顿/二分细化至毫秒级精度
    double a = std::max(lo, best_t - kCoarseStep);
    double b = std::min(hi, best_t + kCoarseStep);
    constexpr double kPhi = 0.6180339887498949;
    double c = b - kPhi * (b - a);
    double d = a + kPhi * (b - a);
    double fc = (sampleLocal(c).pos - position).squaredNorm();
    double fd = (sampleLocal(d).pos - position).squaredNorm();
    for (int iter = 0; iter < 12; ++iter) {
      if (fc < fd) {
        b = d;
        d = c;
        fd = fc;
        c = b - kPhi * (b - a);
        fc = (sampleLocal(c).pos - position).squaredNorm();
      } else {
        a = c;
        c = d;
        fc = fd;
        d = a + kPhi * (b - a);
        fd = (sampleLocal(d).pos - position).squaredNorm();
      }
    }
    return 0.5 * (a + b);
  }

  Eigen::Vector2d endPosition() const
  {
    if (empty()) {
      return Eigen::Vector2d::Zero();
    }
    return sampleLocal(total_duration_s_).pos;
  }

  double endTangentYaw() const
  {
    return fallback_end_yaw_;
  }

private:
  void rebuildIndex()
  {
    if (frame_id_.empty() || segment_durations_.empty() ||
        segment_durations_.size() != poly_coeffs_.size())
    {
      throw std::invalid_argument("TimedTrajectory 参数无效或分段数量不匹配");
    }
    segment_starts_.clear();
    segment_starts_.reserve(segment_durations_.size());
    double acc_t = 0.0;
    for (size_t i = 0; i < segment_durations_.size(); ++i) {
      const double T = segment_durations_[i];
      if (!std::isfinite(T) || T <= 1e-9 || !poly_coeffs_[i].allFinite()) {
        throw std::invalid_argument("TimedTrajectory 含非法时长或非有限多项式系数");
      }
      segment_starts_.push_back(acc_t);
      acc_t += T;
    }
    total_duration_s_ = acc_t;

    // 预计算合理的默认切线角，避免零速起终点切线跳变。
    fallback_start_yaw_ = 0.0;
    fallback_end_yaw_ = 0.0;
    for (size_t i = 0; i < segment_durations_.size(); ++i) {
      const double T = segment_durations_[i];
      const Eigen::Vector2d p0 = evalPos(poly_coeffs_[i], 0.0);
      const Eigen::Vector2d p1 = evalPos(poly_coeffs_[i], T);
      const Eigen::Vector2d dp = p1 - p0;
      if (dp.squaredNorm() > 1e-12) {
        fallback_start_yaw_ = std::atan2(dp.y(), dp.x());
        break;
      }
    }
    for (size_t i = segment_durations_.size(); i > 0; --i) {
      const size_t idx = i - 1;
      const double T = segment_durations_[idx];
      const Eigen::Vector2d p0 = evalPos(poly_coeffs_[idx], 0.0);
      const Eigen::Vector2d p1 = evalPos(poly_coeffs_[idx], T);
      const Eigen::Vector2d dp = p1 - p0;
      if (dp.squaredNorm() > 1e-12) {
        fallback_end_yaw_ = std::atan2(dp.y(), dp.x());
        break;
      }
    }
  }

  size_t findSegment(double t_local) const
  {
    const auto it = std::upper_bound(segment_starts_.begin(), segment_starts_.end(), t_local);
    if (it == segment_starts_.begin()) {
      return 0;
    }
    return std::min(static_cast<size_t>(it - segment_starts_.begin()) - 1,
      segment_durations_.size() - 1);
  }

  static Eigen::Vector2d evalPos(const PolyCoeff & c, double t)
  {
    const double t2 = t * t;
    const double t3 = t2 * t;
    const double t4 = t3 * t;
    const double t5 = t4 * t;
    return Eigen::Vector2d(
      c(0, 0) + c(1, 0) * t + c(2, 0) * t2 + c(3, 0) * t3 + c(4, 0) * t4 + c(5, 0) * t5,
      c(0, 1) + c(1, 1) * t + c(2, 1) * t2 + c(3, 1) * t3 + c(4, 1) * t4 + c(5, 1) * t5);
  }

  void evaluateSegment(size_t seg, double t, TimedTrajectorySample & out) const
  {
    const auto & c = poly_coeffs_[seg];
    const double t2 = t * t;
    const double t3 = t2 * t;
    const double t4 = t3 * t;
    const double t5 = t4 * t;

    out.pos.x() = c(0, 0) + c(1, 0) * t + c(2, 0) * t2 + c(3, 0) * t3 + c(4, 0) * t4 + c(5, 0) * t5;
    out.pos.y() = c(0, 1) + c(1, 1) * t + c(2, 1) * t2 + c(3, 1) * t3 + c(4, 1) * t4 + c(5, 1) * t5;

    out.vel.x() = c(1, 0) + 2.0 * c(2, 0) * t + 3.0 * c(3, 0) * t2 + 4.0 * c(4, 0) * t3 + 5.0 * c(5, 0) * t4;
    out.vel.y() = c(1, 1) + 2.0 * c(2, 1) * t + 3.0 * c(3, 1) * t2 + 4.0 * c(4, 1) * t3 + 5.0 * c(5, 1) * t4;

    out.acc.x() = 2.0 * c(2, 0) + 6.0 * c(3, 0) * t + 12.0 * c(4, 0) * t2 + 20.0 * c(5, 0) * t3;
    out.acc.y() = 2.0 * c(2, 1) + 6.0 * c(3, 1) * t + 12.0 * c(4, 1) * t2 + 20.0 * c(5, 1) * t3;

    out.jerk.x() = 6.0 * c(3, 0) + 24.0 * c(4, 0) * t + 60.0 * c(5, 0) * t2;
    out.jerk.y() = 6.0 * c(3, 1) + 24.0 * c(4, 1) * t + 60.0 * c(5, 1) * t2;

    if (out.vel.squaredNorm() > 1e-8) {
      out.tangent_yaw = std::atan2(out.vel.y(), out.vel.x());
    } else if (out.acc.squaredNorm() > 1e-8) {
      out.tangent_yaw = std::atan2(out.acc.y(), out.acc.x());
    } else {
      const double T = segment_durations_[seg];
      const Eigen::Vector2d dp = evalPos(c, T) - evalPos(c, 0.0);
      if (dp.squaredNorm() > 1e-12) {
        out.tangent_yaw = std::atan2(dp.y(), dp.x());
      } else {
        out.tangent_yaw = (seg == 0 && t <= 0.5 * T) ? fallback_start_yaw_ : fallback_end_yaw_;
      }
    }
  }

  std::string frame_id_{"map"};
  int64_t t_start_ros_ns_{0};
  double total_duration_s_{0.0};
  std::vector<double> segment_durations_;
  std::vector<double> segment_starts_;
  std::vector<PolyCoeff> poly_coeffs_;
  double fallback_start_yaw_{0.0};
  double fallback_end_yaw_{0.0};
};

}  // namespace minco_controller
