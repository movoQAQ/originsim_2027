#pragma once

#include <vector>
#include <utility>

#include "minco_controller/mpc_types.hpp"

namespace minco_controller
{

class PathTrajectory
{
public:
  void setPath(
    const std::vector<ReferencePoint> & points,
    double speed,
    double acceleration,
    double yaw_rate,
    bool track_yaw,
    const std::vector<std::pair<double, double>> & connector_ranges = {},
    double connector_speed = 0.8,
    double max_lateral_acceleration = 2.5,
    const Eigen::Vector2d & initial_velocity = Eigen::Vector2d::Zero(),
    double end_speed_hint = 0.0);

  ReferencePoint sample(double time) const;
  void sampleKinematics(
    double time,
    Eigen::Vector2d & pos,
    Eigen::Vector2d & vel,
    Eigen::Vector2d & acc) const;

  double nearestTime(
    const State & state,
    double minimum_time = 0.0,
    double maximum_time = -1.0) const;

  double nextStopTime(double minimum_time) const;
  bool empty() const {return knots_.empty();}
  double duration() const {return knots_.empty() ? 0.0 : knots_.back().time;}
  void clear()
  {
    knots_.clear();
    stop_times_.clear();
  }

private:
  struct Knot
  {
    Eigen::Vector2d position;
    double yaw{0.0}, distance{0.0}, time{0.0}, speed{0.0};
    bool stop{false};     // 是否需要在折返点停下来
  };

  std::vector<Knot> knots_;
  std::vector<double> stop_times_;
};
}  // namespace minco_controller
