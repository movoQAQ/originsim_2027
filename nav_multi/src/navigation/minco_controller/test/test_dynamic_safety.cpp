#include "map_server/costmap_generator.hpp"
#include "map_server/edt_2d.hpp"
#include "map_server/footprint.hpp"
#include "map_server/map_view.hpp"
#include "minco_controller/mpc_solver.hpp"
#include "minco_controller/path_trajectory.hpp"
#include "minco_controller/timed_trajectory.hpp"
#include "minco_controller/trajectory_safety.hpp"

#include <cmath>
#include <gtest/gtest.h>
#include <memory>

namespace minco_controller
{
namespace
{

map_server::Footprint makeCircleFootprint(double radius, int count = 32)
{
  map_server::Footprint fp;
  fp.reserve(static_cast<size_t>(count));
  const double two_pi = 2.0 * std::acos(-1.0);
  for (int i = 0; i < count; ++i) {
    const double angle = two_pi * static_cast<double>(i) / static_cast<double>(count);
    geometry_msgs::msg::Point p;
    p.x = radius * std::cos(angle);
    p.y = radius * std::sin(angle);
    p.z = 0.0;
    fp.push_back(p);
  }
  return fp;
}

map_server::MapView makeEmptyMapWithTrack(const map_server::TrackedObstacle & track)
{
  map_server::GridGeometry g{120, 120, 0.05, 0.0, 0.0};
  auto statics = std::make_shared<map_server::StaticMap>();
  statics->geometry = g;
  statics->occupancy = {g, std::vector<uint8_t>(g.size(), 0)};
  statics->region_id = {g, std::vector<map_server::RegionId>(g.size(), map_server::INVALID_REGION)};

  auto dyn = std::make_shared<map_server::DynamicObstacleView>();
  dyn->version = 1;
  dyn->stamp_s = 1.0;
  dyn->tracks.push_back(track);

  auto derived = std::make_shared<map_server::DerivedMaps>();
  derived->version = 1;
  derived->dynamic_version = 1;
  derived->geometry = g;
  derived->dynamic_obstacles = dyn;
  derived->fused_obstacles = statics->occupancy;
  derived->distance_field = map_server::preciseEdt(derived->fused_obstacles);
  map_server::CostmapOptions cost_opts;
  cost_opts.robot_radius = 0.20;
  cost_opts.inflation_radius = 0.80;
  cost_opts.cost_scaling_factor = 5.0;
  map_server::generateCosts(*derived, cost_opts);

  return map_server::MapView(statics, derived);
}

TEST(DynamicSafetyTest, DeepPenetrationAlwaysGeneratesDynamicSafetyPlane)
{
  // P0-3 回归测试 1：即使预测点深入未来动态障碍占区超过 trust_region，
  // TrajectorySafety::sample 也必须生成硬分离平面，不得静默跳过。
  map_server::TrackedObstacle track;
  track.id = 7;
  track.state = map_server::TrackState::MOVING;
  track.position = Eigen::Vector2d(4.0, 3.0);
  track.velocity = Eigen::Vector2d(-2.0, 0.0);
  track.radius_m = 0.35;

  const auto map = makeEmptyMapWithTrack(track);
  const auto footprint = makeCircleFootprint(0.20, 32);
  const TrajectorySafety safety(map, footprint, 0.02, 0.15);

  // t = 0.5 s 时目标预测在 (3.0, 3.0)，此处测试点 (2.95, 3.0) 深度穿透（中心距 0.05 m << required ~0.61 m）
  CostLinearization cost;
  ASSERT_TRUE(safety.sample(Eigen::Vector2d(2.95, 3.0), 0.5, cost, 1.0, 0.6, 0.08));
  ASSERT_FALSE(cost.safety_planes.empty());
  const auto & plane = cost.safety_planes.front();
  const Eigen::Vector2d pred_p = track.predictPosition(0.5);
  EXPECT_GT(plane.offset - plane.normal.dot(pred_p), 0.20 + track.predictRadius(0.5));
}

TEST(DynamicSafetyTest, ContinuousDynamicMotionCatchesHeadOnCrossingAndAllowsSidestep)
{
  // P0-3 回归测试 2：独立连续时空校验能捕获迎面交错冲突，放行安全侧移轨迹。
  map_server::TrackedObstacle track;
  track.id = 12;
  track.state = map_server::TrackState::MOVING;
  track.position = Eigen::Vector2d(4.0, 3.0);
  track.velocity = Eigen::Vector2d(-2.0, 0.0);
  track.radius_m = 0.30;

  const auto map = makeEmptyMapWithTrack(track);
  const auto footprint = makeCircleFootprint(0.20, 32);
  const TrajectorySafety safety(map, footprint, 0.02, 0.15);

  // 迎面相撞：自车从 (2.0, 3.0) -> (3.0, 3.0)，对手在 [0, 0.5] 从 (4.0, 3.0) -> (3.0, 3.0)
  State a{2.0, 3.0, 0.0, 2.0, 0.0, 0.0};
  State b{3.0, 3.0, 0.0, 2.0, 0.0, 0.0};
  EXPECT_THROW(
    safety.checkDynamicMotion(a, b, 0.0, 0.5, "迎面碰撞测试"),
    FootprintObstacleViolation);

  // 侧向绕行：自车在 y = 4.2 处错身通过，安全距 > 1.0 m
  State sa{2.0, 4.2, 0.0, 2.0, 0.0, 0.0};
  State sb{3.0, 4.2, 0.0, 2.0, 0.0, 0.0};
  EXPECT_NO_THROW(safety.checkDynamicMotion(sa, sb, 0.0, 0.5, "安全侧移测试"));
}

TEST(DynamicSafetyTest, RecoveryContactsToleratesJitterOnSameObstacleAndBlocksNewCollision)
{
  // 构造位于 x in [3.00, 3.50], y in [2.00, 4.00] 的静态柱体
  map_server::GridGeometry g{120, 120, 0.05, 0.0, 0.0};
  auto statics = std::make_shared<map_server::StaticMap>();
  statics->geometry = g;
  statics->occupancy = {g, std::vector<uint8_t>(g.size(), 0)};
  statics->region_id = {g, std::vector<map_server::RegionId>(g.size(), map_server::INVALID_REGION)};
  for (int y = 40; y <= 80; ++y) {
    for (int x = 60; x <= 70; ++x) {
      statics->occupancy.data[static_cast<size_t>(y) * static_cast<size_t>(g.width) +
        static_cast<size_t>(x)] = 1;
    }
  }
  // 额外放置一块远处独立障碍（x in [2.00, 2.20]），验证抖动容差不会放行新障碍
  for (int y = 55; y <= 65; ++y) {
    for (int x = 40; x <= 44; ++x) {
      statics->occupancy.data[static_cast<size_t>(y) * static_cast<size_t>(g.width) +
        static_cast<size_t>(x)] = 1;
    }
  }

  auto derived = std::make_shared<map_server::DerivedMaps>();
  derived->version = 1;
  derived->dynamic_version = 1;
  derived->geometry = g;
  derived->fused_obstacles = statics->occupancy;
  derived->distance_field = map_server::preciseEdt(derived->fused_obstacles);
  map_server::CostmapOptions cost_opts;
  cost_opts.robot_radius = 0.15;
  cost_opts.inflation_radius = 0.55;
  cost_opts.cost_scaling_factor = 5.0;
  map_server::generateCosts(*derived, cost_opts);
  const map_server::MapView map(statics, derived);

  const auto footprint = makeCircleFootprint(0.15, 32);
  const TrajectorySafety safety(map, footprint, 0.02, 0.15);

  // 起点紧贴柱体左侧，存在初始重叠
  State start{2.915, 3.00, 0.0, 0.0, 0.0, 0.0};
  RecoveryContacts contacts;
  ASSERT_NO_THROW(contacts.initialize(map, safety, start));
  ASSERT_GT(contacts.count, 0);

  // 1.5 cm 定位抖动导致接触栅格数微幅增减时，不得误触发脱困中止
  State jitter_in{2.930, 3.008, 0.0, 0.0, 0.0, 0.0};
  EXPECT_NO_THROW(contacts.update(map, safety, jitter_in));

  // 向左脱离柱体至完全无接触
  State escaped{2.70, 3.00, 0.0, -0.2, 0.0, 0.0};
  EXPECT_NO_THROW(contacts.update(map, safety, escaped));
  EXPECT_EQ(contacts.count, 0);
  EXPECT_TRUE(contacts.cells.empty());

  // 一旦完全脱离，再次碰触原柱体或新障碍必须严格拒绝
  EXPECT_THROW(contacts.update(map, safety, start), std::runtime_error);
}

TEST(DynamicSafetyTest, PathTrajectoryPreservesInitialVelocityAndLateralAccelerationParam)
{
  // P0-A 回归测试：热切轨传入二维初速度不再强行归零，且向心加速度参数生效。
  std::vector<ReferencePoint> straight;
  for (int i = 0; i <= 40; ++i) {
    ReferencePoint pt;
    pt.pos = Eigen::Vector2d(0.2 * static_cast<double>(i), 0.0);
    straight.push_back(pt);
  }
  PathTrajectory traj;
  traj.setPath(straight, 3.0, 4.5, 1.0, false, {}, 1.4, 3.0, Eigen::Vector2d(2.4, 0.0));
  const auto s0 = traj.sample(0.0);
  EXPECT_NEAR(s0.vel.x(), 2.4, 0.05);
  EXPECT_NEAR(s0.vel.y(), 0.0, 1e-4);

  // 半径 R=2.0 m 的 90 度圆弧，验证 a_lat=3.0 m/s^2 时弯道速度显著高于旧硬编码 1.0 m/s^2
  std::vector<ReferencePoint> arc;
  constexpr int kN = 40;
  for (int i = 0; i <= kN; ++i) {
    const double th = (0.5 * M_PI) * static_cast<double>(i) / kN;
    ReferencePoint pt;
    pt.pos = Eigen::Vector2d(2.0 * std::cos(th), 2.0 * std::sin(th));
    arc.push_back(pt);
  }
  PathTrajectory slow_curve, fast_curve;
  slow_curve.setPath(arc, 3.0, 4.5, 1.0, false, {}, 1.4, 1.0);
  fast_curve.setPath(arc, 3.0, 4.5, 1.0, false, {}, 1.4, 3.0);
  EXPECT_LT(fast_curve.duration(), slow_curve.duration() * 0.85);
}

TEST(DynamicSafetyTest, TimedTrajectoryEvaluatesContinuousKinematics)
{
  // P0-B 回归测试：TimedTrajectory 解析计算 p, v, a, jerk 与 ROS 时间戳采样。
  // 单段 x(t) = 1.0 + 2.0*t + 0.5*t^2, y(t) = 0.5*t^2，持续 2.0 s
  TimedTrajectory::PolyCoeff c = TimedTrajectory::PolyCoeff::Zero();
  c(0, 0) = 1.0; c(1, 0) = 2.0; c(2, 0) = 0.5;
  c(2, 1) = 0.5;
  const int64_t t0_ns = 1000000000LL;
  TimedTrajectory traj("map", t0_ns, {2.0}, {c});

  const auto s = traj.sampleAtRosNs(t0_ns + 1000000000LL);  // t = 1.0 s
  EXPECT_NEAR(s.pos.x(), 3.5, 1e-9);
  EXPECT_NEAR(s.pos.y(), 0.5, 1e-9);
  EXPECT_NEAR(s.vel.x(), 3.0, 1e-9);
  EXPECT_NEAR(s.vel.y(), 1.0, 1e-9);
  EXPECT_NEAR(s.acc.x(), 1.0, 1e-9);
  EXPECT_NEAR(s.acc.y(), 1.0, 1e-9);

  // 超过末端时刻保持终点位置且零速度
  const auto end_s = traj.sampleLocal(5.0);
  EXPECT_NEAR(end_s.pos.x(), 7.0, 1e-9);
  EXPECT_NEAR(end_s.pos.y(), 2.0, 1e-9);
  EXPECT_NEAR(end_s.vel.norm(), 0.0, 1e-9);
}

TEST(DynamicSafetyTest, NormalBrakingEnvelopeCatchesHeadOnWallAndAllowsParallelMotion)
{
  // P3 回归测试：正常行驶制动包络能捕获高速直冲静态墙体，同时放行沿墙平行高速运动。
  map_server::GridGeometry g{120, 120, 0.05, 0.0, 0.0};
  auto statics = std::make_shared<map_server::StaticMap>();
  statics->geometry = g;
  statics->occupancy = {g, std::vector<uint8_t>(g.size(), 0)};
  statics->region_id = {g, std::vector<map_server::RegionId>(g.size(), map_server::INVALID_REGION)};
  // 在 x in [4.0, 4.2] 放置竖墙
  for (int y = 0; y < 120; ++y) {
    for (int x = 80; x <= 84; ++x) {
      statics->occupancy.data[static_cast<size_t>(y) * 120 + static_cast<size_t>(x)] = 1;
    }
  }
  auto derived = std::make_shared<map_server::DerivedMaps>();
  derived->version = 1;
  derived->dynamic_version = 1;
  derived->geometry = g;
  derived->fused_obstacles = statics->occupancy;
  derived->distance_field = map_server::preciseEdt(derived->fused_obstacles);
  map_server::CostmapOptions cost_opts;
  cost_opts.robot_radius = 0.20;
  cost_opts.inflation_radius = 0.55;
  cost_opts.cost_scaling_factor = 5.0;
  map_server::generateCosts(*derived, cost_opts);
  const map_server::MapView map(statics, derived);
  const TrajectorySafety safety(map, makeCircleFootprint(0.20, 32), 0.02, 0.15);

  // 距墙 0.8 m 时以 3.0 m/s 冲向墙体：纯制动距离 3^2/(2*4.5)=1.0 m > 0.8 m，必须抛出碰撞
  State head_on{3.2, 3.0, 0.0, 3.0, 0.0, 0.0};
  EXPECT_THROW(
    safety.checkNormalBrakingMotion(head_on, 0.05, 4.5, 4.0, 0.0, "直冲墙体制动检查"),
    FootprintObstacleViolation);

  // 距墙 0.6 m 平行墙体沿 +Y 方向 3.0 m/s 行驶：制动轨迹全程远离墙体，必须放行
  State parallel{3.4, 2.0, 0.0, 0.0, 3.0, 0.0};
  EXPECT_NO_THROW(
    safety.checkNormalBrakingMotion(parallel, 0.05, 4.5, 4.0, 0.0, "沿墙平行制动检查"));
}

}  // namespace
}  // namespace minco_controller
