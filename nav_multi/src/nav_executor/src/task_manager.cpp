#include "nav_executor/task_manager.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace nav_executor
{
TaskManager::TaskManager(double goal_tolerance, double retry_delay,
  double replan_cooldown, int max_planning_failures, double mpc_collision_replan_delay,
  double local_replan_cooldown)
    : goal_tolerance_(goal_tolerance), max_planning_failures_(max_planning_failures),
      max_transient_failures_(std::max(10u, static_cast<unsigned int>(std::max(1, max_planning_failures)) * 3u))
{
  const double effective_local_cooldown =
    (local_replan_cooldown >= 0.0) ? local_replan_cooldown : replan_cooldown;
  if (max_planning_failures < 1 || !std::isfinite(goal_tolerance) || goal_tolerance < 0.0 ||
      !std::isfinite(retry_delay) ||
      retry_delay <= 0.0 || !std::isfinite(replan_cooldown) || replan_cooldown < 0.0 ||
      !std::isfinite(effective_local_cooldown) || effective_local_cooldown < 0.0 ||
      !std::isfinite(mpc_collision_replan_delay) || mpc_collision_replan_delay < 0.0)
  {
    throw std::invalid_argument(
      "goal_tolerance >= 0, retry_delay > 0, replan_cooldown >= 0, mpc_collision_replan_delay >= 0 required");
  }
  retry_delay_ =
    std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(retry_delay));
  replan_cooldown_ =
    std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(replan_cooldown));
  local_replan_cooldown_ =
    std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(effective_local_cooldown));
  mpc_collision_replan_delay_ = std::chrono::duration_cast<Clock::duration>(
    std::chrono::duration<double>(mpc_collision_replan_delay));
}


bool TaskManager::setGoal(const geometry_msgs::msg::PoseStamped & goal)
{
  if (state_ != TaskState::TERMINAL_FAILED &&
      goal_ && goal_->header.frame_id == goal.header.frame_id &&
      std::hypot(goal_->pose.position.x - goal.pose.position.x,
        goal_->pose.position.y - goal.pose.position.y) <= goal_tolerance_ &&
      goal_->pose.orientation == goal.pose.orientation)
  {
    return false;
  }

  recovery_attempts_ = 0;
  planning_failures_ = 0;
  transient_planning_failures_ = 0;
  last_planning_failure_ = PlanningFailure::NONE;
  recovery_route_ = nav_msgs::msg::Path{};
  goal_ = goal;
  ++identity_.goal_id;
  next_route_plan_at_ = Clock::time_point{};
  replan_count_ = 0;
  last_replan_reason_ = ReplanReason::NONE;

  return replan();
}


void TaskManager::saveRegionalPlan()
{
  // 旧轨迹立即停用，只保留区域搜索的参考段及下游通道。重试期间沿用同一份参考。
  if (segment_index_ >= plan_.segments.size()) {return;}
  if (active_connector_ ||
      plan_.segments[segment_index_].type != topology_global_planner::SegmentType::NORMAL)
  {
    return;
  }
  regional_index_ = segment_index_;
  regional_plan_ = std::move(plan_);
}


bool TaskManager::replan(bool reset_attempts)
{
  regional_plan_.reset();
  return resetForReplan(reset_attempts);
}


bool TaskManager::resetForReplan(bool reset_attempts)
{
  if (!goal_) {
    return false;
  }
  if (reset_attempts) {
    recovery_attempts_ = 0;
    planning_failures_ = 0;
    transient_planning_failures_ = 0;
    recovery_route_ = nav_msgs::msg::Path{};
  }
  identity_.plan_generation = nextGeneration();
  cancelRollingReplan();
  resetAvoidanceSide();
  state_ = TaskState::WAITING_FOR_MAP;
  retry_at_ = Clock::time_point{};
  plan_ = {};
  resetProgress();
  error_.clear();
  last_planning_failure_ = PlanningFailure::NONE;
  route_replan_pending_ = false;
  return true;
}

void TaskManager::cancel()
{
  identity_.plan_generation = nextGeneration();
  cancelRollingReplan();
  resetAvoidanceSide();
  regional_plan_.reset();
  goal_.reset();
  recovery_attempts_ = 0;
  planning_failures_ = 0;
  transient_planning_failures_ = 0;
  last_planning_failure_ = PlanningFailure::NONE;
  recovery_route_ = nav_msgs::msg::Path{};
  plan_ = {};
  resetProgress();
  error_.clear();
  state_ = TaskState::IDLE;
  retry_at_ = next_route_plan_at_ = Clock::time_point{};
  replan_count_ = 0;
  last_replan_reason_ = ReplanReason::NONE;
  route_replan_pending_ = false;
}


std::optional<PlanningRequest> TaskManager::nextRequest(
  bool map_ready,
  Clock::time_point now,
  const geometry_msgs::msg::PoseStamped & pose,
  double entry_clearance)
{
  if (!goal_ ||
      state_ == TaskState::PLANNING ||
      state_ == TaskState::PATH_READY ||
      state_ == TaskState::SUCCEEDED ||
      state_ == TaskState::RECOVERING ||
      state_ == TaskState::RECOVERY_PENDING ||
      state_ == TaskState::TERMINAL_FAILED ||
      now < retry_at_)
  {
    return std::nullopt;
  }

  if (!map_ready) {
    state_ = TaskState::WAITING_FOR_MAP;
    return std::nullopt;
  }

  // 准备开始新规划时，检查旧通道锁是否仍适用于当前位置
  if (active_connector_) {
    const auto & active = *active_connector_;
    const auto & p = pose.pose.position;
    const auto & q = pose.pose.orientation;
    const auto & a = active.wait_pose.pose.position;
    const auto & b = active.exit_pose.pose.position;

    const double length = std::hypot(b.x - a.x, b.y - a.y);
    const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;

    // 只有位姿和通道数据有效，才根据位置决定是否解除旧锁。
    if (pose.header.frame_id == active.wait_pose.header.frame_id &&
        pose.header.frame_id == active.exit_pose.header.frame_id &&
        !pose.header.frame_id.empty() &&
        std::isfinite(p.x) &&
        std::isfinite(p.y) &&
        std::isfinite(p.z) &&
        std::isfinite(norm) &&
        std::abs(norm - 1.0) <= 0.01 &&
        std::isfinite(length) &&
        length > 1e-6 &&
        std::isfinite(entry_clearance) &&
        entry_clearance > 0.0 &&
        std::isfinite(active.corridor_half_width) &&
        active.corridor_half_width > 0.0)
    {
      const double ux = (b.x - a.x) / length;
      const double uy = (b.y - a.y) / length;

      const double along = (p.x - a.x) * ux + (p.y - a.y) * uy;

      const double lateral = std::abs((p.x - a.x) * uy - (p.y - a.y) * ux);

      // 退到入口范围外、走到出口，或者明显侧向离开通道
      if (along < -entry_clearance ||
          along >= length ||
          lateral > active.corridor_half_width + entry_clearance)
      {
        active_connector_.reset();
      }

    }

  }

  // 每次规划使用独立代次，同一目标的重试也不例外
  if (route_replan_pending_) {
    next_route_plan_at_ = now + replan_cooldown_;
    route_replan_pending_ = false;
  }

  identity_.plan_generation = nextGeneration();
  cancelRollingReplan();
  state_ = TaskState::PLANNING;

  PlanningRequest req;
  req.identity = identity_;
  req.parent_identity = identity_;
  req.scope = PlanningScope::GLOBAL_L1;
  req.goal = *goal_;
  req.active_connector = active_connector_;
  if (regional_plan_ && !active_connector_) {
    req.scope = PlanningScope::REGIONAL_L2;
    req.base_plan = regional_plan_;
    req.base_segment_index = regional_index_;
  }
  return req;
}


bool TaskManager::accept(PlanningResult result, Clock::time_point now)
{
  if (!goal_ || result.identity != identity_ || state_ != TaskState::PLANNING) {
    return false;
  }
  if (result.error.empty()) {
    const auto & segments = result.plan.segments;
    for (size_t i = 0; i < segments.size(); ++i) {
      const auto & segment = segments[i];
      if (segment.path.poses.empty() || segment.path.header.frame_id.empty() ||
          segment.path.header.frame_id != result.plan.full_path.header.frame_id)
      {
        result.error = "Invalid segment path or frame";
        break;
      }
      if (std::any_of(segment.path.poses.begin(), segment.path.poses.end(), [](const auto & pose) {
            const auto & p = pose.pose.position;
            return !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z);
          }))
      {
        result.error = "Invalid segment position";
        break;
      }
      if (i > 0 && segments[i - 1].path.poses.back().pose != segment.path.poses.front().pose) {
        result.error = "Discontinuous segment boundary";
        break;
      }
      if (segment.type == topology_global_planner::SegmentType::CONNECTOR &&
          (segment.connector_id.empty() || segment.from_region.empty() ||
            segment.to_region.empty() ||
            segment.wait_pose.header.frame_id != result.plan.full_path.header.frame_id ||
            segment.exit_pose.header.frame_id != result.plan.full_path.header.frame_id ||
            !std::isfinite(segment.corridor_half_width) || segment.corridor_half_width <= 0.0 ||
            !std::isfinite(segment.wait_pose.pose.position.x) ||
            !std::isfinite(segment.wait_pose.pose.position.y) ||
            !std::isfinite(segment.exit_pose.pose.position.x) ||
            !std::isfinite(segment.exit_pose.pose.position.y) ||
            std::hypot(segment.exit_pose.pose.position.x - segment.wait_pose.pose.position.x,
              segment.exit_pose.pose.position.y - segment.wait_pose.pose.position.y) <= 1e-6))
      {
        result.error = "Invalid connector metadata or exit";
        break;
      }
      if (segment.type == topology_global_planner::SegmentType::CONNECTOR) {
        // 出口截面允许横向偏移，入口和出口保留原始几何参考
        const auto & a = segment.wait_pose.pose.position;
        const auto & b = segment.exit_pose.pose.position;
        const double length = std::hypot(b.x - a.x, b.y - a.y);
        const auto & last = segment.path.poses.back().pose.position;
        const double exit_error =
          ((last.x - b.x) * (b.x - a.x) + (last.y - b.y) * (b.y - a.y)) / length;
        const double lateral =
          std::abs((last.x - a.x) * (b.y - a.y) - (last.y - a.y) * (b.x - a.x)) / length;
        if (std::abs(exit_error) > 1e-5 || lateral > segment.corridor_half_width) {
          result.error = "Connector does not end within exit section";
        }
        if (!result.error.empty()) {
          break;
        }
      }
    }
    if (active_connector_ &&
        (segments.empty() ||
          segments.front().type != topology_global_planner::SegmentType::CONNECTOR ||
          segments.front().connector_id != active_connector_->connector_id ||
          segments.front().from_region != active_connector_->from_region ||
          segments.front().to_region != active_connector_->to_region))
    {
      result.error = "Plan lost committed connector";
    }
  }
  if (result.error.empty()) {
    std::vector<geometry_msgs::msg::PoseStamped> assembled;
    for (const auto & segment : result.plan.segments) {
      assembled.insert(assembled.end(), segment.path.poses.begin(), segment.path.poses.end());
    }
    if (assembled != result.plan.full_path.poses) {
      result.error = "Full path differs from executable segments";
    }
  }
  if (!result.error.empty() && result.failure == PlanningFailure::NONE) {
    result.failure = PlanningFailure::INVALID_PLAN_OUTPUT;
  }
  if (!result.error.empty() || result.plan.full_path.poses.empty() || result.plan.segments.empty())
  {
    const PlanningFailure failure = result.failure != PlanningFailure::NONE
      ? result.failure
      : PlanningFailure::INVALID_PLAN_OUTPUT;
    last_planning_failure_ = failure;
    error_ = result.error.empty() ? "TopologyPlanner returned an empty path" : result.error;
    plan_ = {};
    resetProgress();
    // 首次规划也可能因起点碰撞失败，此时尚无可复用的历史导航路径。
    // 单点参考只让 RecoveryPlanner 缺省反向提示，实际运动仍由脱困搜索生成。
    const bool initial_collision = result.recovery_start &&
      !result.recovery_start->header.frame_id.empty();
    if (initial_collision && recovery_route_.poses.empty()) {
      recovery_route_.header = result.recovery_start->header;
      recovery_route_.poses.push_back(*result.recovery_start);
    }
    if (recovery_attempts_ > 0 || initial_collision) {
      // 已脱困但仍规划不通，交回同一轮 Recovery；不能绕过 max_attempts 无限规划。
      retry_at_ = now + retry_delay_;
      ++planning_failures_;
      state_ = TaskState::RECOVERY_PENDING;
    } else if (failure == PlanningFailure::CANCELLED) {
      retry_at_ = now;
      state_ = TaskState::WAITING_FOR_MAP;
    } else if (failure == PlanningFailure::MAP_CHANGED_TRANSIENT ||
               failure == PlanningFailure::MAP_UNAVAILABLE)
    {
      ++transient_planning_failures_;
      if (transient_planning_failures_ <= max_transient_failures_) {
        const auto short_backoff = std::chrono::duration_cast<Clock::duration>(
          std::chrono::milliseconds(failure == PlanningFailure::MAP_CHANGED_TRANSIENT ? 150 : 200));
        retry_at_ = now + std::min(retry_delay_, short_backoff);
        state_ = failure == PlanningFailure::MAP_UNAVAILABLE
          ? TaskState::WAITING_FOR_MAP
          : TaskState::FAILED;
      } else {
        retry_at_ = now + retry_delay_;
        ++planning_failures_;
        state_ = planning_failures_ >= max_planning_failures_
          ? TaskState::TERMINAL_FAILED
          : TaskState::FAILED;
      }
    } else {
      retry_at_ = now + retry_delay_;
      ++planning_failures_;
      state_ = planning_failures_ >= max_planning_failures_
        ? TaskState::TERMINAL_FAILED
        : TaskState::FAILED;
    }
  } else {
    regional_plan_.reset();
    plan_ = std::move(result.plan);
    resetProgress();
    double arc = 0.0;
    auto previous = plan_.full_path.poses.front().pose.position;
    for (const auto & waypoint : plan_.full_path.poses) {
      const auto & p = waypoint.pose.position;
      arc += std::hypot(p.x - previous.x, p.y - previous.y);
      path_arcs_.push_back(arc);
      previous = p;
    }
    size_t count = 0;
    for (const auto & segment : plan_.segments) {
      count += segment.path.poses.size();
      segment_ends_.push_back(path_arcs_[count - 1]);
    }
    error_.clear();
    last_planning_failure_ = PlanningFailure::NONE;
    planning_failures_ = 0;
    transient_planning_failures_ = 0;
    recovery_resume_at_ = recovery_progress_at_ = now;
    recovery_resume_progress_ = recovery_last_progress_ = 0;
    state_ = TaskState::PATH_READY;
  }
  return true;
}


const char * TaskManager::stateName(TaskState state)
{
  switch (state) {
  case TaskState::IDLE:
    return "IDLE";
  case TaskState::WAITING_FOR_MAP:
    return "WAITING_FOR_MAP";
  case TaskState::PLANNING:
    return "PLANNING";
  case TaskState::PATH_READY:
    return "PATH_READY";
  case TaskState::RECOVERING:
    return "RECOVERING";
  case TaskState::RECOVERY_PENDING:
    return "RECOVERY_PENDING";
  case TaskState::TERMINAL_FAILED:
    return "TERMINAL_FAILED";
  case TaskState::SUCCEEDED:
    return "SUCCEEDED";
  case TaskState::FAILED:
    return "FAILED";
  }
  return "UNKNOWN";
}


bool TaskManager::executionFailed(
  PlanIdentity identity, const std::string & error, Clock::time_point now)
{
  if (!isPlanConfirmed(identity)) {
    return false;
  }
  identity_.plan_generation = nextGeneration();
  cancelRollingReplan();
  saveRegionalPlan();
  plan_ = {};
  resetProgress();
  error_ = error;
  retry_at_ = now + retry_delay_;
  state_ = ++planning_failures_ >= max_planning_failures_ ?
    TaskState::TERMINAL_FAILED : TaskState::FAILED;
  return true;
}


// Recovery 保留目标和通道机构区域；旧导航路径在此状态不能输出控制。
bool TaskManager::beginRecovery(PlanIdentity identity, Clock::time_point now, int max_attempts)
{
  if (identity != identity_ || !goal_ ||
    (!isPlanConfirmed(identity) && state_ != TaskState::RECOVERY_PENDING)) {return false;}
  if (max_attempts < 1 || recovery_attempts_ >= static_cast<unsigned int>(max_attempts)) {
    terminalFailure(identity, "Recovery 连续尝试次数耗尽");
    return false;
  }
  if (isPlanConfirmed(identity)) {recovery_route_ = plan_.full_path;}
  if (recovery_route_.poses.empty()) {
    terminalFailure(identity, "Recovery 缺少原路径参考");
    return false;
  }
  ++recovery_attempts_;
  cancelRollingReplan();
  resetAvoidanceSide();
  recovery_progress_at_ = now;
  state_ = TaskState::RECOVERING;
  return true;
}


bool TaskManager::recoveryConfirmed(PlanIdentity identity) const
{
  return goal_ && state_ == TaskState::RECOVERING && identity == identity_;
}


bool TaskManager::terminalFailure(PlanIdentity identity, const std::string & error)
{
  if (!goal_ || identity != identity_) {return false;}
  identity_.plan_generation = nextGeneration();
  cancelRollingReplan();
  resetAvoidanceSide();
  state_ = TaskState::TERMINAL_FAILED;
  error_ = error;
  plan_ = {};
  resetProgress();
  return true;
}

bool TaskManager::finishRecovery(PlanIdentity identity, bool success, const std::string & error,
  Clock::time_point now)
{
  if (!recoveryConfirmed(identity)) {return false;}
  if (!success) {return terminalFailure(identity, error);}
  // 区域内脱困保留原路线，通道内脱困仍允许退出原通道。
  saveRegionalPlan();
  active_connector_.reset();
  resetForReplan(false);
  retry_at_ = now;
  return true;
}

// 规划成功本身不代表已脱困；普通导航持续产生实际前进后才清零连续尝试。
bool TaskManager::confirmRecoveryProgress(Clock::time_point now,
  double stable_time, double minimum_progress)
{
  if (!isPlanConfirmed(identity_) || recovery_attempts_ == 0) {return false;}
  if (std::chrono::duration<double>(now - recovery_progress_at_).count() > stable_time) {
    recovery_resume_at_ = now;
    recovery_resume_progress_ = route_progress_;
  }
  if (route_progress_ - recovery_last_progress_ >= minimum_progress) {
    recovery_last_progress_ = route_progress_;
    recovery_progress_at_ = now;
  }
  if (std::chrono::duration<double>(now - recovery_resume_at_).count() < stable_time ||
    route_progress_ - recovery_resume_progress_ < 3 * minimum_progress ||
    std::chrono::duration<double>(now - recovery_progress_at_).count() > stable_time * 0.5)
  {return false;}
  recovery_attempts_ = 0;
  planning_failures_ = 0;
  transient_planning_failures_ = 0;
  last_planning_failure_ = PlanningFailure::NONE;
  recovery_route_ = nav_msgs::msg::Path{};
  return true;
}

bool TaskManager::executionSucceeded(PlanIdentity identity)
{
  if (!isPlanConfirmed(identity)) {
    return false;
  }
  active_connector_.reset();
  cancelRollingReplan();
  resetAvoidanceSide();
  recovery_attempts_ = 0;
  planning_failures_ = 0;
  transient_planning_failures_ = 0;
  last_planning_failure_ = PlanningFailure::NONE;
  recovery_route_ = nav_msgs::msg::Path{};
  segment_index_ = plan_.segments.size();
  state_ = TaskState::SUCCEEDED;
  error_.clear();
  return true;
}

const topology_global_planner::Segment * TaskManager::currentSegment() const
{
  if (state_ != TaskState::PATH_READY || segment_index_ >= plan_.segments.size()) {
    return nullptr;
  }
  return &plan_.segments[segment_index_];
}


bool TaskManager::isPlanConfirmed(PlanIdentity identity) const
{
  return goal_.has_value() && state_ == TaskState::PATH_READY && identity == identity_ &&
         !plan_.full_path.poses.empty();
}


void TaskManager::resetProgress()
{
  segment_index_ = 0;
  path_arcs_.clear();
  segment_ends_.clear();
  route_progress_ = 0.0;
  connector_progress_ = -INFINITY;
  previous_position_.reset();
}


bool TaskManager::observeProgress(
  PlanIdentity identity, 
  const geometry_msgs::msg::PoseStamped & pose, 
  double entry_clearance)
{
  if (!isPlanConfirmed(identity)) {
    return false;
  }

  const auto & position = pose.pose.position;

  if (pose.header.frame_id != plan_.full_path.header.frame_id || !std::isfinite(position.x) ||
      !std::isfinite(position.y) || !std::isfinite(entry_clearance) || entry_clearance <= 0.0)
  {
    throw std::invalid_argument("Invalid route progress pose or entry clearance");
  }

  const size_t previous_index = segment_index_;
  const double travel = previous_position_ ? std::hypot(position.x - previous_position_->x,
                                               position.y - previous_position_->y)
                                           : 0.0;
  previous_position_ = position;

  // 仅在已走位置附近投影，避免交叉路线的相同坐标导致进度跳跃
  const double search_begin = std::max(0.0, route_progress_ - 0.1);
  const double search_end = std::min(path_arcs_.back(), route_progress_ + travel + 0.5);

  double best_dist2 = INFINITY;
  double projected = route_progress_;

  const auto & points = plan_.full_path.poses;

  if (points.size() > 1) {
    const auto start_it =
      std::lower_bound(path_arcs_.begin() + 1, path_arcs_.end(), search_begin);
    for (size_t i = static_cast<size_t>(start_it - path_arcs_.begin()); i < points.size(); ++i) {
      const double begin = path_arcs_[i - 1];
      if (begin > search_end) {
        break;
      }
      const double end = path_arcs_[i];
      const double length = end - begin;
      if (length <= 1e-9) {
        continue;
      }

      const auto & a = points[i - 1].pose.position;
      const auto & b = points[i].pose.position;
      const double dx = b.x - a.x;
      const double dy = b.y - a.y;

      const double fraction =
        std::clamp(((position.x - a.x) * dx + (position.y - a.y) * dy) / (length * length),
          std::max(0.0, (search_begin - begin) / length),
          std::min(1.0, (search_end - begin) / length));

      const double ex = position.x - a.x - fraction * dx;
      const double ey = position.y - a.y - fraction * dy;
      const double candidate2 = ex * ex + ey * ey;

      if (candidate2 < best_dist2) {
        best_dist2 = candidate2;
        projected = begin + fraction * length;
      }
    }
  }

  route_progress_ = std::max(route_progress_, projected);


  while (segment_index_ < plan_.segments.size()) {
    const auto & segment = plan_.segments[segment_index_];
    if (segment.type == topology_global_planner::SegmentType::CONNECTOR) {
      const auto & wait = segment.wait_pose.pose.position;
      const auto & exit = segment.exit_pose.pose.position;

      const double dx = exit.x - wait.x;
      const double dy = exit.y - wait.y;
      const double length = std::hypot(dx, dy);

      const double along = ((position.x - wait.x) * dx + (position.y - wait.y) * dy) / length;
      const double lateral = std::abs((position.x - wait.x) * dy - (position.y - wait.y) * dx) / length;

      // 入口附近允许掉头接管时的小幅前后调整
      const double turn_buffer = std::min(entry_clearance, length * 0.25);

      // 出口到达容差，最多 5 cm
      const double exit_tolerance = std::min(0.05, turn_buffer);

      // 已经退到入口允许范围之外
      const bool outside_entry = along < -entry_clearance;

      // 已经深入通道后，又相对最远位置后退超过 15 cm
      const bool reversed_inside =
        connector_progress_ > turn_buffer && along < connector_progress_ - 0.15;

      // 侧向偏出了通道
      const bool outside_side = lateral > segment.corridor_half_width;

      if (outside_entry || reversed_inside || outside_side) {
        std::string reason;

        if (outside_entry) {
          reason = "超出入口范围";
        } else if (reversed_inside) {
          reason = "通道中段倒退";
        } else {
          reason = "超出侧向范围";
        }

        throw ConnectorTraversalInterrupted(
          "通道执行中断：通道=" + segment.connector_id +
          "，方向=" + segment.from_region + "->" + segment.to_region +
          "，原因=" + reason +
          "，沿向=" + std::to_string(along) +
          "，历史最大沿向=" + std::to_string(connector_progress_) +
          "，通道长度=" + std::to_string(length) +
          "，横向偏差=" + std::to_string(lateral) +
          "，允许半宽=" + std::to_string(segment.corridor_half_width));
      }

      connector_progress_ = std::max(connector_progress_, along);
      active_connector_ = segment;

      // 还没到出口附近，继续执行当前通道。
      if (along < length - exit_tolerance) {
        break;
      }

      // 当前通道完成，后面的代码会继续推进到下一段。
      route_progress_ = std::max(route_progress_, segment_ends_[segment_index_]);
      active_connector_.reset();

    } else if (route_progress_ < segment_ends_[segment_index_] - 1e-6) {
      break;
    }

    if (segment_index_ + 1 == plan_.segments.size()) {
      break;
    }

    ++segment_index_;
    connector_progress_ = -INFINITY;

  }

  // 接近入口时保留通道承诺，更换目标或重规划后仍沿既定方向走到出口
  const auto * segment = currentSegment();
  if (segment && segment->type == topology_global_planner::SegmentType::NORMAL &&
      segment_index_ + 1 < plan_.segments.size())
  {
    const auto & next = plan_.segments[segment_index_ + 1];
    if (next.type == topology_global_planner::SegmentType::CONNECTOR) {
      const auto & wait = next.wait_pose.pose.position;
      const auto & exit = next.exit_pose.pose.position;
      const double dx = exit.x - wait.x;
      const double dy = exit.y - wait.y;
      const double length = std::hypot(dx, dy);
      const double along = ((position.x - wait.x) * dx + (position.y - wait.y) * dy) / length;
      const double lateral =
        std::abs((position.x - wait.x) * dy - (position.y - wait.y) * dx) / length;
      if (along >= -entry_clearance && along <= length && lateral <= next.corridor_half_width) {
        active_connector_ = next;
      }
    }
  }
  return previous_index != segment_index_;
}


bool TaskManager::routeInvalid(const ReplanEvent & event, Clock::time_point now)
{
  if (!isPlanConfirmed(event.identity) || (event.reason != ReplanReason::PATH_DEVIATION &&
                                            event.reason != ReplanReason::EXECUTION_STALLED &&
                                            event.reason != ReplanReason::PATH_BLOCKED &&
                                            event.reason != ReplanReason::MPC_PREDICTED_COLLISION &&
                                            event.reason != ReplanReason::DYNAMIC_AVOIDANCE))
  {
    return false;
  }

  // 立即撤销路径并停车，冷却时间仅延迟新规划的调度
  saveRegionalPlan();
  resetForReplan(false);
  retry_at_ = std::max(now, next_route_plan_at_);

  if (event.reason == ReplanReason::MPC_PREDICTED_COLLISION) {
    retry_at_ = std::max(retry_at_, now + mpc_collision_replan_delay_);
  }

  route_replan_pending_ = true;
  last_replan_reason_ = event.reason;
  ++replan_count_;
  return true;
}


std::optional<PlanningRequest> TaskManager::beginRollingReplan(
  const ReplanEvent & event,
  Clock::time_point now,
  std::optional<ReplanAnchor> anchor,
  const topology_global_planner::RegionalReplanOptions & regional_options)
{
  if (!goal_ || !isPlanConfirmed(event.identity)) {
    return std::nullopt;
  }
  if (event.reason != ReplanReason::PATH_BLOCKED &&
      event.reason != ReplanReason::DYNAMIC_AVOIDANCE)
  {
    return std::nullopt;
  }
  // 单飞调度：已有在途或待生效候选时，合并保存最新一次待请求，严禁请求队列积压。
  if (rolling_identity_.has_value() || staged_rolling_.has_value()) {
    recordCoalescedRollingEvent(event);
    return std::nullopt;
  }
  if (now < next_local_replan_at_) {
    return std::nullopt;
  }
  rolling_identity_ = PlanIdentity{identity_.goal_id, nextGeneration()};
  next_local_replan_at_ = now + local_replan_cooldown_;
  last_replan_reason_ = event.reason;
  ++replan_count_;

  PlanningRequest req;
  req.identity = *rolling_identity_;
  req.parent_identity = identity_;
  req.goal = *goal_;
  req.active_connector = active_connector_;
  req.anchor = std::move(anchor);
  req.regional_options = regional_options;
  req.locked_avoidance_side = lockedAvoidanceSide(now);

  // 未锁定 CONNECTOR 且当前分段为 NORMAL 时，优先走 L2 区域/局部窗口重规划并缓存下游分段。
  const auto * seg = currentSegment();
  if (!active_connector_ && seg && seg->type == topology_global_planner::SegmentType::NORMAL) {
    req.scope = PlanningScope::REGIONAL_L2;
    req.base_plan = plan_;
    req.base_segment_index = segment_index_;
  } else {
    req.scope = PlanningScope::GLOBAL_L1;
  }
  return req;
}


bool TaskManager::isRollingResult(PlanIdentity identity) const
{
  return goal_.has_value() && state_ == TaskState::PATH_READY &&
         rolling_identity_.has_value() && identity == *rolling_identity_;
}


bool TaskManager::stageRolling(PlanningResult result)
{
  if (!isRollingResult(result.identity) || result.parent_identity != identity_) {
    return false;
  }
  if (!result.error.empty() || result.plan.full_path.poses.empty() || result.plan.segments.empty()) {
    rolling_identity_.reset();
    return false;
  }
  rolling_identity_.reset();
  staged_rolling_ = std::move(result);
  return true;
}


bool TaskManager::commitStagedRolling(PlanIdentity identity, Clock::time_point now)
{
  if (!staged_rolling_ || staged_rolling_->identity != identity ||
      staged_rolling_->parent_identity != identity_ || state_ != TaskState::PATH_READY)
  {
    staged_rolling_.reset();
    return false;
  }
  auto result = std::move(*staged_rolling_);
  staged_rolling_.reset();
  // 临时恢复 rolling_identity_ 以复用 acceptRolling 的全部拓扑/分段不变量校验。
  rolling_identity_ = result.identity;
  const bool ok = acceptRolling(std::move(result), now);
  return ok;
}


bool TaskManager::rejectStagedRolling(PlanIdentity identity)
{
  if (!staged_rolling_ || staged_rolling_->identity != identity) {
    return false;
  }
  staged_rolling_.reset();
  return true;
}


void TaskManager::recordCoalescedRollingEvent(const ReplanEvent & event)
{
  if (isPlanConfirmed(event.identity)) {
    coalesced_rolling_event_ = event;
  }
}


std::optional<ReplanEvent> TaskManager::takeCoalescedRollingEvent()
{
  auto ev = coalesced_rolling_event_;
  coalesced_rolling_event_.reset();
  return ev;
}


int TaskManager::lockedAvoidanceSide(Clock::time_point now) const
{
  if (locked_avoidance_side_ == 0) {
    return 0;
  }
  if (std::chrono::duration<double>(now - avoidance_side_locked_at_).count() > 2.5) {
    return 0;
  }
  const auto * seg = currentSegment();
  if (seg && seg->type == topology_global_planner::SegmentType::NORMAL &&
      !avoidance_side_region_.empty() && !seg->region_id.empty() &&
      seg->region_id != avoidance_side_region_)
  {
    return 0;
  }
  return locked_avoidance_side_;
}


void TaskManager::updateAvoidanceSide(
  int side, const std::string & region_id, Clock::time_point now)
{
  if (side == 0) {
    return;
  }
  locked_avoidance_side_ = side;
  avoidance_side_region_ = region_id;
  avoidance_side_locked_at_ = now;
}


void TaskManager::resetAvoidanceSide()
{
  locked_avoidance_side_ = 0;
  avoidance_side_region_.clear();
  avoidance_side_locked_at_ = Clock::time_point{};
}


bool TaskManager::acceptRolling(PlanningResult result, Clock::time_point now)
{
  if (!isRollingResult(result.identity)) {
    return false;
  }
  rolling_identity_.reset();
  if (result.parent_identity.goal_id != 0 && result.parent_identity != identity_) {
    return false;
  }
  if (!result.error.empty() || result.plan.full_path.poses.empty() || result.plan.segments.empty()) {
    return false;
  }
  const auto & segments = result.plan.segments;
  for (size_t i = 0; i < segments.size(); ++i) {
    const auto & segment = segments[i];
    if (segment.path.poses.empty() || segment.path.header.frame_id.empty() ||
        segment.path.header.frame_id != result.plan.full_path.header.frame_id)
    {
      return false;
    }
    if (std::any_of(segment.path.poses.begin(), segment.path.poses.end(), [](const auto & pose) {
          const auto & p = pose.pose.position;
          return !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z);
        }))
    {
      return false;
    }
    if (i > 0 && segments[i - 1].path.poses.back().pose != segment.path.poses.front().pose) {
      return false;
    }
  }
  if (active_connector_ &&
      (segments.front().type != topology_global_planner::SegmentType::CONNECTOR ||
        segments.front().connector_id != active_connector_->connector_id ||
        segments.front().from_region != active_connector_->from_region ||
        segments.front().to_region != active_connector_->to_region))
  {
    return false;
  }
  std::vector<geometry_msgs::msg::PoseStamped> assembled;
  for (const auto & segment : segments) {
    assembled.insert(assembled.end(), segment.path.poses.begin(), segment.path.poses.end());
  }
  if (assembled != result.plan.full_path.poses) {
    return false;
  }

  identity_ = result.identity;
  plan_ = std::move(result.plan);
  resetProgress();
  double arc = 0.0;
  auto previous = plan_.full_path.poses.front().pose.position;
  for (const auto & waypoint : plan_.full_path.poses) {
    const auto & p = waypoint.pose.position;
    arc += std::hypot(p.x - previous.x, p.y - previous.y);
    path_arcs_.push_back(arc);
    previous = p;
  }
  size_t count = 0;
  for (const auto & segment : plan_.segments) {
    count += segment.path.poses.size();
    segment_ends_.push_back(path_arcs_[count - 1]);
  }
  error_.clear();
  last_planning_failure_ = PlanningFailure::NONE;
  planning_failures_ = 0;
  transient_planning_failures_ = 0;
  recovery_resume_at_ = recovery_progress_at_ = now;
  recovery_resume_progress_ = recovery_last_progress_ = 0.0;
  state_ = TaskState::PATH_READY;
  return true;
}


const char * TaskManager::reasonName(ReplanReason reason)
{
  switch (reason) {
  case ReplanReason::NONE:
    return "NONE";
  case ReplanReason::PATH_DEVIATION:
    return "PATH_DEVIATION";
  case ReplanReason::EXECUTION_STALLED:
    return "EXECUTION_STALLED";
  case ReplanReason::PATH_BLOCKED:
    return "PATH_BLOCKED";
  case ReplanReason::MPC_PREDICTED_COLLISION:
    return "MPC_PREDICTED_COLLISION";
  case ReplanReason::DYNAMIC_AVOIDANCE:
    return "DYNAMIC_AVOIDANCE";
  }
  return "UNKNOWN";
}

const char * TaskManager::planningFailureName(PlanningFailure failure)
{
  switch (failure) {
  case PlanningFailure::NONE:
    return "NONE";
  case PlanningFailure::CANCELLED:
    return "CANCELLED";
  case PlanningFailure::TIMEOUT:
    return "TIMEOUT";
  case PlanningFailure::MAP_UNAVAILABLE:
    return "MAP_UNAVAILABLE";
  case PlanningFailure::MAP_CHANGED_TRANSIENT:
    return "MAP_CHANGED_TRANSIENT";
  case PlanningFailure::TF_UNAVAILABLE:
    return "TF_UNAVAILABLE";
  case PlanningFailure::START_BLOCKED:
    return "START_BLOCKED";
  case PlanningFailure::GOAL_UNREACHABLE:
    return "GOAL_UNREACHABLE";
  case PlanningFailure::OUTSIDE_REGION:
    return "OUTSIDE_REGION";
  case PlanningFailure::NO_TOPOLOGY_ROUTE:
    return "NO_TOPOLOGY_ROUTE";
  case PlanningFailure::INVALID_PLAN_OUTPUT:
    return "INVALID_PLAN_OUTPUT";
  case PlanningFailure::INTERNAL_ERROR:
    return "INTERNAL_ERROR";
  }
  return "UNKNOWN";
}
} // namespace nav_executor
