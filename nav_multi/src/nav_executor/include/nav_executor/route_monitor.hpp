#pragma once

#include <optional>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_executor/task_manager.hpp"
#include "map_server/map_view.hpp"
#include "map_server/footprint.hpp"
#include "map_server/velocity_field.hpp"
#include "minco_controller/timed_trajectory.hpp"
#include "minco_controller/trajectory_safety.hpp"

namespace nav_executor
{
struct RouteMonitorConfig
{
  bool enabled{true};
  double deviation_distance{0.5};
  double deviation_duration{1.0};
  double stall_duration{3.0};
  double minimum_command_speed{0.1};
  double minimum_progress{0.1};
  double maximum_sample_gap{0.25};
  bool path_blocked_enabled{true};
  double blocked_lookahead_distance{5.0};
  double blocked_safety_margin{0.05};
  int blocked_confirmations{3};
  double blocked_maximum_sample_gap{1.0};
  bool dynamic_avoidance_enabled{true};
  double dynamic_lookahead_distance{5.5};
  double dynamic_trigger_phi{0.30};
  double ca_prediction_horizon_s{1.5};
  map_server::VelocityFieldOptions velocity_field{};
};

// 使用已确认路径坐标系下的有效反馈检测路线状态，任务管理器负责有效性与调度
class RouteMonitor
{
public:
  explicit RouteMonitor(RouteMonitorConfig config = {});
  std::optional<ReplanEvent> observe(const nav_msgs::msg::Path & path,
    PlanIdentity identity,
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & command,
    TaskManager::Clock::time_point now);
  void reset();
  std::optional<ReplanEvent> observeBlocked(const nav_msgs::msg::Path & path,
    PlanIdentity identity,
    const geometry_msgs::msg::PoseStamped & pose,
    const map_server::MapView & grid,
    int64_t map_stamp,
    const map_server::Footprint & footprint,
    TaskManager::Clock::time_point now,
    const std::shared_ptr<const minco_controller::TimedTrajectory> & timed_trajectory = nullptr,
    int64_t ros_now_ns = 0,
    double nominal_speed_mps = 2.5);
  void resetBlocked();

private:
  bool ensurePathArcs(const nav_msgs::msg::Path & path, PlanIdentity identity);
  bool projectToPath(
    const nav_msgs::msg::Path & path,
    PlanIdentity identity,
    const geometry_msgs::msg::Point & position,
    std::optional<size_t> & hint_segment,
    double & out_distance,
    double & out_progress);

  RouteMonitorConfig config_;
  std::optional<PlanIdentity> identity_;
  std::optional<TaskManager::Clock::time_point> previous_sample_;
  std::optional<TaskManager::Clock::time_point> deviation_since_;
  std::optional<TaskManager::Clock::time_point> stall_since_;
  double progress_anchor_{0.0};
  std::optional<PlanIdentity> blocked_identity_;
  std::optional<int64_t> blocked_map_stamp_;
  std::optional<TaskManager::Clock::time_point> blocked_sample_;
  std::optional<TaskManager::Clock::time_point> blocked_since_;
  unsigned int blocked_count_{0};

  // 按路径版本缓存累计弧长与局部搜索索引，避免 50 Hz / 10 Hz 热路径重复从头扫全路径。
  std::optional<PlanIdentity> cached_path_identity_;
  geometry_msgs::msg::Point cached_first_{};
  geometry_msgs::msg::Point cached_last_{};
  std::vector<double> path_arcs_;
  std::optional<size_t> observe_segment_hint_;
  std::optional<size_t> blocked_segment_hint_;
  map_server::VelocityFieldGenerator velocity_field_;
  minco_controller::TrajectorySafetyCache safety_cache_;
};
} // 命名空间 nav_executor
