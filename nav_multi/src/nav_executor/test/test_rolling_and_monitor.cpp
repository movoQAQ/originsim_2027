#include "map_server/costmap_generator.hpp"
#include "map_server/edt_2d.hpp"
#include "map_server/map_view.hpp"
#include "minco_controller/timed_trajectory.hpp"
#include "nav_executor/path_collision.hpp"
#include "nav_executor/route_monitor.hpp"
#include "nav_executor/task_manager.hpp"

#include <chrono>
#include <cmath>
#include <gtest/gtest.h>
#include <memory>

namespace nav_executor
{
namespace
{

geometry_msgs::msg::PoseStamped makePose(double x, double y)
{
  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id = "map";
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.w = 1.0;
  return p;
}

topology_global_planner::TopologyPlan makeNormalPlan(double x0, double x1, double y, const std::string & region = "R1")
{
  topology_global_planner::TopologyPlan plan;
  plan.full_path.header.frame_id = "map";
  topology_global_planner::Segment seg;
  seg.type = topology_global_planner::SegmentType::NORMAL;
  seg.region_id = region;
  seg.path.header.frame_id = "map";
  for (int i = 0; i <= 20; ++i) {
    seg.path.poses.push_back(makePose(x0 + (x1 - x0) * static_cast<double>(i) / 20.0, y));
  }
  plan.full_path.poses = seg.path.poses;
  plan.segments.push_back(std::move(seg));
  return plan;
}

TEST(RollingAndMonitorTest, TaskManagerStageCommitAndSingleFlightCoalescing)
{
  // P0-A & P1 回归测试：独立局部/全局冷却、单飞合并、阶段式提交保持旧代次直至 t_anchor 生效、绕行侧滞回。
  TaskManager tm(0.05, 1.0, 0.5, 3, 0.05, 0.10);
  const auto t0 = TaskManager::Clock::now();
  ASSERT_TRUE(tm.setGoal(makePose(8.0, 2.0)));

  auto req = tm.nextRequest(true, t0, makePose(1.0, 2.0), 0.5);
  ASSERT_TRUE(req.has_value());
  EXPECT_EQ(req->scope, PlanningScope::GLOBAL_L1);

  PlanningResult initial;
  initial.identity = req->identity;
  initial.parent_identity = req->identity;
  initial.plan = makeNormalPlan(1.0, 8.0, 2.0, "R1");
  ASSERT_TRUE(tm.accept(initial, t0));
  const auto parent_id = tm.identity();

  // 触发滚动重规划：当前在 NORMAL 段，应自动选择 REGIONAL_L2 并携带 parent_identity
  ReplanEvent ev{parent_id, ReplanReason::DYNAMIC_AVOIDANCE, 3.0, 0.5, 0.0, 1u};
  auto roll_req = tm.beginRollingReplan(ev, t0 + std::chrono::milliseconds(150));
  ASSERT_TRUE(roll_req.has_value());
  EXPECT_EQ(roll_req->scope, PlanningScope::REGIONAL_L2);
  EXPECT_EQ(roll_req->parent_identity, parent_id);
  EXPECT_TRUE(roll_req->base_plan.has_value());

  // 单飞期间再次触发必须合并（不发第二个并发请求）
  auto second = tm.beginRollingReplan(ev, t0 + std::chrono::milliseconds(170));
  EXPECT_FALSE(second.has_value());

  // Stage 候选：旧代次在未到 t_anchor 前仍然保持确认有效
  PlanningResult roll_res;
  roll_res.identity = roll_req->identity;
  roll_res.parent_identity = parent_id;
  roll_res.plan = makeNormalPlan(1.5, 8.0, 2.5, "R1");
  ASSERT_TRUE(tm.stageRolling(roll_res));
  EXPECT_TRUE(tm.isPlanConfirmed(parent_id));
  EXPECT_TRUE(tm.hasStagedRolling());

  // 到达 t_anchor 原子提交
  ASSERT_TRUE(tm.commitStagedRolling(roll_req->identity, t0 + std::chrono::milliseconds(220)));
  EXPECT_EQ(tm.identity(), roll_req->identity);
  EXPECT_FALSE(tm.hasStagedRolling());

  // 合并待请求可取出
  auto coalesced = tm.takeCoalescedRollingEvent();
  EXPECT_TRUE(coalesced.has_value());

  // 绕行侧滞回生效与超时自动重置
  tm.updateAvoidanceSide(-1, "R1", t0);
  EXPECT_EQ(tm.lockedAvoidanceSide(t0 + std::chrono::seconds(1)), -1);
  EXPECT_EQ(tm.lockedAvoidanceSide(t0 + std::chrono::seconds(3)), 0);
}

TEST(RollingAndMonitorTest, OnlyConnectorCollisionRequiresTopologySearch)
{
  auto plan = makeNormalPlan(1.0, 3.0, 2.0);
  auto connector = makeNormalPlan(3.0, 5.0, 2.0).segments.front();
  connector.type = topology_global_planner::SegmentType::CONNECTOR;
  connector.wait_pose = makePose(3.0, 2.0);
  connector.exit_pose = makePose(5.0, 2.0);
  plan.segments.push_back(connector);
  const map_server::GridGeometry g{140, 80, 0.05, 0.0, 0.0};
  auto statics = std::make_shared<map_server::StaticMap>();
  statics->geometry = g;
  statics->occupancy = {g, std::vector<uint8_t>(g.size(), 0)};
  const auto blocked = [&](int x) {
      auto derived = std::make_shared<map_server::DerivedMaps>();
      derived->geometry = g;
      derived->fused_obstacles = statics->occupancy;
      derived->fused_obstacles.data[40 * g.width + x] = 1;
      derived->distance_field = map_server::preciseEdt(derived->fused_obstacles);
      return nextConnectorBlocked(plan, 0, map_server::MapView(statics, derived), 0.2);
    };
  EXPECT_FALSE(blocked(40));  // 区域内路径
  EXPECT_TRUE(blocked(59));   // 入口前一格，仍在区域内
  EXPECT_TRUE(blocked(80));   // 通道内部
  EXPECT_TRUE(blocked(100));  // 出口
  for (auto & pose : plan.segments[1].path.poses) {
    pose.pose.position.y += 0.4;
  }
  EXPECT_TRUE(blocked(60));   // 平滑轨迹偏移后，配置入口仍受阻
  EXPECT_FALSE(blocked(80));  // 端点检查不应把两端连成额外的直线障碍检测段
}

TEST(RollingAndMonitorTest, StoppedReplanKeepsConnectorAcrossRetries)
{
  TaskManager tm;
  auto now = TaskManager::Clock::now();
  const auto start = makePose(1.0, 2.0);
  ASSERT_TRUE(tm.setGoal(makePose(6.0, 2.0)));
  auto req = tm.nextRequest(true, now, start, 0.5);
  ASSERT_TRUE(req);
  PlanningResult initial;
  initial.identity = req->identity;
  initial.plan = makeNormalPlan(1.0, 6.0, 2.0);
  ASSERT_TRUE(tm.accept(initial, now));

  ASSERT_TRUE(tm.routeInvalid({tm.identity(), ReplanReason::MPC_PREDICTED_COLLISION}, now));
  for (int attempt = 0; attempt < 2; ++attempt) {
    now += std::chrono::seconds(3);
    req = tm.nextRequest(true, now, start, 0.5);
    ASSERT_TRUE(req);
    ASSERT_EQ(req->scope, PlanningScope::REGIONAL_L2);
    ASSERT_TRUE(req->base_plan);
    EXPECT_EQ(req->base_plan->segments.at(req->base_segment_index).region_id, "R1");
    PlanningResult failed;
    failed.identity = req->identity;
    failed.error = "Temporary obstruction";
    failed.failure = PlanningFailure::GOAL_UNREACHABLE;
    tm.accept(failed, now);
  }
  ASSERT_TRUE(tm.setGoal(makePose(7.0, 2.0)));
  req = tm.nextRequest(true, now, start, 0.5);
  ASSERT_TRUE(req);
  EXPECT_EQ(req->scope, PlanningScope::GLOBAL_L1);
  EXPECT_FALSE(req->base_plan);
}

TEST(RollingAndMonitorTest, RouteMonitorUsesTimedTrajectoryForSpacetimeIntersection)
{
  // P3 回归测试：RouteMonitor 直接采样 TimedTrajectory 与 CA-KF 预测轨迹，
  // 能在超过旧 2.5 m 硬编码距离处（如 3.6 m 前方 3.0 m/s 迎面接近）提前触发 DYNAMIC_AVOIDANCE。
  map_server::GridGeometry g{240, 120, 0.05, 0.0, 0.0};
  auto statics = std::make_shared<map_server::StaticMap>();
  statics->geometry = g;
  statics->occupancy = {g, std::vector<uint8_t>(g.size(), 0)};
  statics->region_id = {g, std::vector<map_server::RegionId>(g.size(), map_server::INVALID_REGION)};

  // 敌车在 x = 6.2 m，速度 -1.5 m/s；自车在 x = 1.0 m，沿 TimedTrajectory 以 3.0 m/s 向 +X 行驶。
  // 两者在 t = 5.2 / 4.5 = 1.15 s 交会于 x = 4.46 m（距自车 3.46 m > 旧硬编码 2.5 m！）
  map_server::TrackedObstacle enemy;
  enemy.id = 5;
  enemy.state = map_server::TrackState::MOVING;
  enemy.position = Eigen::Vector2d(6.2, 3.0);
  enemy.velocity = Eigen::Vector2d(-1.5, 0.0);
  enemy.radius_m = 0.30;

  auto dyn = std::make_shared<map_server::DynamicObstacleView>();
  dyn->version = 1;
  dyn->stamp_s = 1.0;
  dyn->tracks.push_back(enemy);

  auto derived = std::make_shared<map_server::DerivedMaps>();
  derived->version = 1;
  derived->dynamic_version = 1;
  derived->geometry = g;
  derived->dynamic_obstacles = dyn;
  derived->fused_obstacles = statics->occupancy;
  derived->distance_field = map_server::preciseEdt(derived->fused_obstacles);
  map_server::CostmapOptions cost_opts;
  cost_opts.robot_radius = 0.20;
  cost_opts.inflation_radius = 0.55;
  cost_opts.cost_scaling_factor = 5.0;
  map_server::generateCosts(*derived, cost_opts);
  const map_server::MapView map(statics, derived);

  // 构造匀速 3.0 m/s 的 TimedTrajectory：x(t) = 1.0 + 3.0 * t, y(t) = 3.0
  minco_controller::TimedTrajectory::PolyCoeff c = minco_controller::TimedTrajectory::PolyCoeff::Zero();
  c(0, 0) = 1.0; c(1, 0) = 3.0;
  c(0, 1) = 3.0;
  const int64_t t_now_ns = 1000000000LL;
  auto timed = std::make_shared<minco_controller::TimedTrajectory>(
    "map", t_now_ns, std::vector<double>{3.0}, std::vector<minco_controller::TimedTrajectory::PolyCoeff>{c});

  const auto plan = makeNormalPlan(1.0, 10.0, 3.0, "R1");
  map_server::Footprint fp;
  for (int i = 0; i < 16; ++i) {
    const double a = 2.0 * M_PI * i / 16.0;
    geometry_msgs::msg::Point pt;
    pt.x = 0.20 * std::cos(a);
    pt.y = 0.20 * std::sin(a);
    fp.push_back(pt);
  }

  RouteMonitorConfig cfg;
  cfg.dynamic_avoidance_enabled = true;
  cfg.dynamic_lookahead_distance = 5.5;
  cfg.ca_prediction_horizon_s = 1.5;
  cfg.velocity_field.enabled = false;  // 关闭速度场，纯测 TimedTrajectory 时空交会判据
  RouteMonitor monitor(cfg);

  const auto event = monitor.observeBlocked(
    plan.full_path, PlanIdentity{1, 1}, makePose(1.0, 3.0), map,
    1000000000LL, fp, TaskManager::Clock::now(), timed, t_now_ns, 3.0);

  ASSERT_TRUE(event.has_value());
  EXPECT_EQ(event->reason, ReplanReason::DYNAMIC_AVOIDANCE);
  EXPECT_GT(event->path_distance, 2.5);  // 突破原 2.5 m 硬编码限制
  EXPECT_LT(event->path_distance, 4.0);
}

}  // namespace
}  // namespace nav_executor
