#pragma once

#include <functional>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>

#include "map_server/map_view.hpp"
#include "map_server/velocity_field.hpp"
#include "topology_global_planner/topology_plan.hpp"

namespace minimum_jerk_smoother
{
struct Config
{
  bool enabled{true};
  double timeout{0.3};
  double control_spacing{0.4};
  double corridor_range{1.0};
  double max_speed{2.5};
  double max_acceleration{3.0};
  double max_lateral_acceleration{2.5};
  double connector_speed{1.4};
  int collision_iterations{6};
  int topology_iterations{3};
  int time_scaling_iterations{2};
  double velocity_field_alpha{1.35};
  double velocity_field_epsilon{0.15};
  double dynamic_check_horizon_s{1.5};
  map_server::VelocityFieldOptions velocity_field{};
};

struct BoundaryState
{
  bool use_init_vel{false};
  Eigen::Vector2d init_vel{0.0, 0.0};
  bool use_init_acc{false};
  Eigen::Vector2d init_acc{0.0, 0.0};
  bool fix_end_vel{true};
  Eigen::Vector2d end_vel{0.0, 0.0};
  int locked_avoidance_side{0};  // -1: 左, +1: 右, 0: 无锁定
};

enum class Failure
{
  NONE = 0,
  DISABLED,
  INVALID_INPUT,
  CONTROL_POINT_BUDGET_EXCEEDED,
  CANCELLED,
  TIMED_OUT,
  SOLVER_INIT_FAILED,
  SOLVER_NOT_CONVERGED,
  SOLVER_INFEASIBLE,
  SOLVER_NUMERICAL_ERROR,
  COLLISION_REMAINS,
  ENDPOINT_COLLISION,
  TOPOLOGY_VIOLATED,
  KINEMATIC_LIMIT_EXCEEDED,
  VELOCITY_FIELD_REGRESSED,
  DYNAMIC_COLLISION,
  INTERNAL_ERROR
};

const char * failureName(Failure failure);

struct Result
{
  topology_global_planner::TopologyPlan plan;
  bool smoothed{false};
  bool has_timed_trajectory{false};
  double total_duration_s{0.0};
  std::vector<double> segment_durations;
  std::vector<Eigen::Matrix<double, 6, 2>> poly_coeffs;
  std::string reason;
  Failure failure{Failure::NONE};
};

// 无 Node、Service 和后台线程；调用者提供同一次规划的地图快照和拓扑校验。
class Smoother
{
public:
  using Plan = topology_global_planner::TopologyPlan;
  using Cancel = std::function<bool()>;
  using Validate = std::function<bool(const Plan &)>;
  explicit Smoother(Config config = {});
  Result smooth(
    const Plan & original, const map_server::MapView & map, double body_radius,
    Validate topology_valid, Cancel cancelled = []() { return false; },
    const BoundaryState & boundary = {}) const;

private:
  Config config_;
};
}  // namespace minimum_jerk_smoother
