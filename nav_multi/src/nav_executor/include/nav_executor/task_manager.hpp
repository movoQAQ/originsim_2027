#pragma once

#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <stdexcept>
#include <vector>

#include <Eigen/Core>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "minco_controller/timed_trajectory.hpp"
#include "topology_global_planner/topology_plan.hpp"

namespace nav_executor
{
// 正常通道跟随中断应交给脱困处理，不作为定位或传感器故障。
class ConnectorTraversalInterrupted : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

enum class TaskState
{
  IDLE,
  WAITING_FOR_MAP,
  PLANNING,
  PATH_READY,
  RECOVERING,
  RECOVERY_PENDING,
  TERMINAL_FAILED,
  SUCCEEDED,
  FAILED
};

enum class ReplanReason
{
  NONE,
  PATH_DEVIATION,
  EXECUTION_STALLED,
  PATH_BLOCKED,
  MPC_PREDICTED_COLLISION,
  DYNAMIC_AVOIDANCE
};

enum class PlanningFailure
{
  NONE = 0,
  CANCELLED,              // 规划任务被撤销
  TIMEOUT,                // 全局规划超时
  MAP_UNAVAILABLE,        // 地图或传感器失效、未就绪或地图服务重启
  MAP_CHANGED_TRANSIENT,  // 规划完成但复检时因动态地图更新失效（瞬态，可快速重试）
  TF_UNAVAILABLE,         // 机器人位姿或坐标变换不可用
  START_BLOCKED,          // 起点净空不足或碰撞
  GOAL_UNREACHABLE,       // 目标被占或不可达
  OUTSIDE_REGION,         // 起点/目标超出地图或拓扑区域
  NO_TOPOLOGY_ROUTE,      // 拓扑图按允许方向无连通路径
  INVALID_PLAN_OUTPUT,    // 规划输出路径/分段/通道结构校验失败
  INTERNAL_ERROR          // 其他未分类错误
};

// 供 nav_executor 内部规划流程携带结构化失败分类抛出。
class PlanningException : public std::runtime_error
{
public:
  PlanningException(PlanningFailure failure_in, const std::string & message)
  : std::runtime_error(message), failure(failure_in) {}

  PlanningFailure failure;
};

struct PlanIdentity
{
  uint64_t goal_id{0};
  uint64_t plan_generation{0};

  bool operator==(const PlanIdentity & other) const
  {
    return goal_id == other.goal_id && plan_generation == other.plan_generation;
  }

  bool operator!=(const PlanIdentity & other) const
  {
    return !(*this == other);
  }
};

// 分段标识用于进度显示，控制器使用整条规划的标识
struct SegmentIdentity : PlanIdentity
{
  size_t segment_index{0};

  bool operator==(const SegmentIdentity & other) const
  {
    return PlanIdentity::operator==(other) && segment_index == other.segment_index;
  }

  bool operator!=(const SegmentIdentity & other) const
  {
    return !(*this == other);
  }
};

struct ReplanEvent
{
  PlanIdentity identity;
  ReplanReason reason{ReplanReason::NONE};
  double path_distance{0.0};
  double progress{0.0};
  double duration{0.0};
  unsigned int blocked_checks{0};
};

enum class PlanningScope
{
  GLOBAL_L1,
  REGIONAL_L2
};

// 热切轨未来锚点：统一使用 ROS 时钟纳秒戳与 map 系二维运动状态
struct ReplanAnchor
{
  PlanIdentity source_identity;
  int64_t anchor_ros_ns{0};
  Eigen::Vector2d pos{0.0, 0.0};
  Eigen::Vector2d vel{0.0, 0.0};
  Eigen::Vector2d acc{0.0, 0.0};
  double max_pos_error_m{0.15};
  double max_vel_error_mps{0.40};
  std::chrono::steady_clock::time_point compute_deadline{};
};

struct PlanningRequest
{
  PlanIdentity identity;
  PlanIdentity parent_identity;
  PlanningScope scope{PlanningScope::GLOBAL_L1};
  geometry_msgs::msg::PoseStamped goal;
  std::optional<topology_global_planner::Segment> active_connector;
  std::optional<ReplanAnchor> anchor;
  std::optional<topology_global_planner::TopologyPlan> base_plan;
  size_t base_segment_index{0};
  int locked_avoidance_side{0};
  topology_global_planner::RegionalReplanOptions regional_options{};
};

struct PlanningResult
{
  PlanIdentity identity;
  PlanIdentity parent_identity;
  uint64_t map_producer{0};
  uint64_t map_version{0};
  uint64_t dynamic_version{0};
  double snapshot_stamp_s{0.0};
  double compute_ms{0.0};
  bool used_regional_l2{false};
  bool used_local_window{false};
  int avoidance_side{0};
  std::optional<ReplanAnchor> anchor;
  topology_global_planner::TopologyPlan plan;
  std::shared_ptr<const minco_controller::TimedTrajectory> timed_trajectory;
  PlanningFailure failure{PlanningFailure::NONE};
  std::string error;
  nav_msgs::msg::Path original_path;
  // 规划器报告的阻塞位置，避免把后续拓扑分段起点误当成机器人当前位置
  std::optional<geometry_msgs::msg::PoseStamped> blocked_start;
  // 主线程确认当前位置实际碰撞或被全局起点净空约束阻塞后填写
  std::optional<geometry_msgs::msg::PoseStamped> recovery_start;
};

// 仅由串行回调线程访问，所有截止时间使用单调时钟
class TaskManager
{
public:
  using Clock = std::chrono::steady_clock;
  explicit TaskManager(
    double goal_tolerance = 0.02, double retry_delay = 1.0, double replan_cooldown = 2.0,
    int max_planning_failures = 3, double mpc_collision_replan_delay = 0.25,
    double local_replan_cooldown = -1.0);
  bool setGoal(const geometry_msgs::msg::PoseStamped & goal);
  bool replan(bool reset_attempts = false);
  void cancel();

  std::optional<PlanningRequest> nextRequest(
    bool map_ready,
    Clock::time_point now,
    const geometry_msgs::msg::PoseStamped & pose,
    double entry_clearance);

  bool accept(PlanningResult result, Clock::time_point now);
  bool executionFailed(PlanIdentity identity, const std::string & error, Clock::time_point now);
  bool beginRecovery(PlanIdentity identity, Clock::time_point now, int max_attempts);
  bool finishRecovery(PlanIdentity identity, bool success, const std::string & error, Clock::time_point now);
  bool terminalFailure(PlanIdentity identity, const std::string & error);
  bool recoveryConfirmed(PlanIdentity identity) const;
  bool confirmRecoveryProgress(Clock::time_point now, double stable_time, double minimum_progress);
  const nav_msgs::msg::Path & recoveryRoute() const {return recovery_route_;}
  unsigned int recoveryAttempts() const {return recovery_attempts_;}
  bool executionSucceeded(PlanIdentity identity);
  bool observeProgress(
    PlanIdentity identity, const geometry_msgs::msg::PoseStamped & pose, double entry_clearance);
  bool routeInvalid(const ReplanEvent & event, Clock::time_point now);
  std::optional<PlanningRequest> beginRollingReplan(
    const ReplanEvent & event,
    Clock::time_point now,
    std::optional<ReplanAnchor> anchor = std::nullopt,
    const topology_global_planner::RegionalReplanOptions & regional_options = {});
  bool isRollingResult(PlanIdentity identity) const;
  bool isRollingReplanPending() const {return rolling_identity_.has_value() || staged_rolling_.has_value();}
  bool hasStagedRolling() const {return staged_rolling_.has_value();}
  bool stageRolling(PlanningResult result);
  bool commitStagedRolling(PlanIdentity identity, Clock::time_point now);
  bool rejectStagedRolling(PlanIdentity identity);
  bool acceptRolling(PlanningResult result, Clock::time_point now);
  void cancelRollingReplan()
  {
    rolling_identity_.reset();
    staged_rolling_.reset();
    coalesced_rolling_event_.reset();
  }
  void recordCoalescedRollingEvent(const ReplanEvent & event);
  std::optional<ReplanEvent> takeCoalescedRollingEvent();
  int lockedAvoidanceSide(Clock::time_point now) const;
  void updateAvoidanceSide(int side, const std::string & region_id, Clock::time_point now);
  void resetAvoidanceSide();
  bool isPlanConfirmed(PlanIdentity identity) const;

  PlanIdentity identity() const
  {
    return identity_;
  }

  uint64_t generation() const
  {
    return identity_.plan_generation;
  }

  uint64_t replanCount() const
  {
    return replan_count_;
  }

  ReplanReason lastReplanReason() const
  {
    return last_replan_reason_;
  }

  PlanningFailure lastPlanningFailure() const
  {
    return last_planning_failure_;
  }

  unsigned int transientPlanningFailures() const
  {
    return transient_planning_failures_;
  }

  TaskState state() const
  {
    return state_;
  }

  const topology_global_planner::TopologyPlan & plan() const
  {
    return plan_;
  }

  const topology_global_planner::Segment * currentSegment() const;

  SegmentIdentity segmentIdentity() const
  {
    return SegmentIdentity{identity_, segment_index_};
  }

  const std::string & error() const
  {
    return error_;
  }

  static const char * stateName(TaskState state);
  static const char * reasonName(ReplanReason reason);
  static const char * planningFailureName(PlanningFailure failure);

private:
  uint64_t nextGeneration() {return ++next_generation_;}
  void resetProgress();
  void saveRegionalPlan();
  bool resetForReplan(bool reset_attempts);
  std::optional<topology_global_planner::TopologyPlan> regional_plan_;
  size_t regional_index_{0};
  double goal_tolerance_;
  Clock::duration retry_delay_;
  Clock::time_point retry_at_{};
  Clock::duration replan_cooldown_;
  Clock::duration local_replan_cooldown_;
  Clock::duration mpc_collision_replan_delay_;
  Clock::time_point next_route_plan_at_{};
  Clock::time_point next_local_replan_at_{};
  bool route_replan_pending_{false}; // 记录路线重规划的调度原因
  PlanIdentity identity_;
  uint64_t next_generation_{0};
  std::optional<PlanIdentity> rolling_identity_;
  std::optional<PlanningResult> staged_rolling_;
  std::optional<ReplanEvent> coalesced_rolling_event_;
  int locked_avoidance_side_{0};
  std::string avoidance_side_region_;
  Clock::time_point avoidance_side_locked_at_{};
  uint64_t replan_count_{0};
  unsigned int recovery_attempts_{0};
  unsigned int planning_failures_{0};
  unsigned int max_planning_failures_{3};
  unsigned int transient_planning_failures_{0};
  unsigned int max_transient_failures_{10};
  nav_msgs::msg::Path recovery_route_;
  Clock::time_point recovery_resume_at_{}, recovery_progress_at_{};
  double recovery_resume_progress_{0.0}, recovery_last_progress_{0.0};
  ReplanReason last_replan_reason_{ReplanReason::NONE};
  PlanningFailure last_planning_failure_{PlanningFailure::NONE};
  std::optional<geometry_msgs::msg::PoseStamped> goal_;
  TaskState state_{TaskState::IDLE};
  topology_global_planner::TopologyPlan plan_;
  size_t segment_index_{0};
  std::vector<double> path_arcs_;
  std::vector<double> segment_ends_;
  double route_progress_{0.0};
  double connector_progress_{-std::numeric_limits<double>::infinity()};
  std::optional<geometry_msgs::msg::Point> previous_position_;

  // 更换目标、取消任务和规划重试时保留已承诺的通道
  std::optional<topology_global_planner::Segment> active_connector_;
  std::string error_;
};

} // namespace nav_executor
