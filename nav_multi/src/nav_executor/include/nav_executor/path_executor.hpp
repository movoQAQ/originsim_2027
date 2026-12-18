#pragma once

#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "nav_executor/task_manager.hpp"
#include "map_server/map_client.hpp"
#include "map_server/velocity_field.hpp"
#include "minco_controller/timed_trajectory.hpp"
#include "nav_msgs/msg/odometry.hpp"

namespace nav_executor
{
enum class ExecutionState
{
  IDLE,
  RUNNING,
  RECOVERING,
  STOPPED,
  SUCCEEDED,
  FAILED
};

// 里程计速度以子坐标系原点为参考
geometry_msgs::msg::Twist transformRobotVelocity(
  const geometry_msgs::msg::Twist & speed,
  const geometry_msgs::msg::TransformStamped & base_from_child
);

bool finiteTwist(const geometry_msgs::msg::Twist & speed);

// 接口与控制周期使用互斥回调组，里程计接收和代价地图激活独立运行，里程计快照由互斥锁保护
enum class ExecutionFailure
{
  SAFETY_OR_INPUT,
  CONTROLLER_INFEASIBLE,
  CONNECTOR_TRAVERSAL_INTERRUPTED,
  MAP_CHANGED,
  MPC_PREDICTION_COLLISION
};

struct StagedRollingCandidate
{
  PlanIdentity identity;
  PlanIdentity parent_identity;
  nav_msgs::msg::Path path;
  std::vector<std::pair<double, double>> connector_ranges;
  std::shared_ptr<const minco_controller::TimedTrajectory> timed_trajectory;
  ReplanAnchor anchor;
  double near_validation_horizon_m{4.0};
  double path_clearance_m{0.25};
  std::function<void(PlanIdentity, bool, const std::string &)> on_resolved;
};

class PathExecutor
{
public:
  using Failure = std::function<void(PlanIdentity, const std::string &, ExecutionFailure)>;
  using RecoveryDone = std::function<void(PlanIdentity, bool, const std::string &)>;
  using Success = std::function<void(PlanIdentity)>;
  using Confirmation = std::function<bool(PlanIdentity)>;
  using Progress = std::function<void(PlanIdentity, const geometry_msgs::msg::PoseStamped &)>;
  using Observation = std::function<void(
    PlanIdentity, const geometry_msgs::msg::PoseStamped &, const geometry_msgs::msg::Twist &)>;
  PathExecutor(const rclcpp::Node::SharedPtr & node,
    std::shared_ptr<map_server::MapClient> local_costmap,
    std::function<bool()> global_map_ready,
    Failure failure,
    Success success,
    Confirmation confirmation,
    Progress progress,
    Observation observation,
    RecoveryDone recovery_done);
  ~PathExecutor();
  PathExecutor(const PathExecutor &) = delete;
  PathExecutor & operator=(const PathExecutor &) = delete;

  bool acceptPath(
    const nav_msgs::msg::Path & path,
    PlanIdentity identity,
    const std::vector<std::pair<double, double>> & connector_ranges = {},
    bool seamless = false,
    const Eigen::Vector2d & initial_velocity = Eigen::Vector2d::Zero());

  bool acceptTimedTrajectory(
    const nav_msgs::msg::Path & path,
    std::shared_ptr<const minco_controller::TimedTrajectory> trajectory,
    PlanIdentity identity,
    bool seamless = false);

  std::optional<ReplanAnchor> computeReplanAnchor(
    PlanIdentity expected_identity,
    double plan_budget_s,
    double max_pos_error_m,
    double max_vel_error_mps) const;

  bool stageRollingCandidate(StagedRollingCandidate candidate);
  void clearStagedCandidate(const std::string & reason = "");

  std::shared_ptr<const minco_controller::TimedTrajectory> activeTimedTrajectory() const;
  double measuredSpeed() const;
  double normalBrakingDeceleration() const;
  double controlDelay() const;

  void setVelocityFieldOptions(const map_server::VelocityFieldOptions & options);

  bool startRecovery(const nav_msgs::msg::Path & route, PlanIdentity identity, bool new_episode = false);
  void stop(const std::string & reason);
  // 线程安全地锁定急停并发布零速度，无需等待控制器
  void emergencyStop();
  void clearEmergencyStop();
  ExecutionState state() const;

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace nav_executor
