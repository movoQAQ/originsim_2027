#include "map_server/costmap_generator.hpp"
#include "map_server/edt_2d.hpp"
#include "map_server/map_view.hpp"
#include "topology_global_planner/grid/grid_planner.hpp"

#include <cmath>
#include <gtest/gtest.h>
#include <memory>

namespace topology_global_planner::grid
{
namespace
{

map_server::MapView makeTestMapWithObstacle(unsigned int w = 240, unsigned int h = 160)
{
  map_server::GridGeometry g{w, h, 0.05, 0.0, 0.0};
  auto statics = std::make_shared<map_server::StaticMap>();
  statics->geometry = g;
  statics->occupancy = {g, std::vector<uint8_t>(g.size(), 0)};
  statics->region_id = {g, std::vector<map_server::RegionId>(g.size(), map_server::INVALID_REGION)};

  // 中央放置一个静态障碍块 x in [4.5, 5.2], y in [3.5, 4.5]
  for (unsigned int y = 70; y <= 90; ++y) {
    for (unsigned int x = 90; x <= 104; ++x) {
      statics->occupancy.data[static_cast<size_t>(y) * w + x] = 1;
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
  return map_server::MapView(statics, derived);
}

geometry_msgs::msg::PoseStamped makePose(double x, double y)
{
  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id = "map";
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.w = 1.0;
  return p;
}

TEST(RegionalFmmTest, RegionMaskAndLocalWindowRestrictsSearchAndReusesBuffers)
{
  // P2 回归测试：Region Mask ∩ 局部窗口 FMM 严格留在区域掩码内，且扩展格数显著低于全图搜索；
  // 连续多次调用复用缓冲区结果稳定一致。
  auto map = makeTestMapWithObstacle(240, 160);
  auto clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);

  GridPlanner::Options opts;
  opts.tolerance = 0.2;
  opts.use_astar = true;
  opts.allow_unknown = false;
  GridPlanner planner(&map, "map", clock, opts);

  const auto start = makePose(2.0, 4.0);
  const auto goal = makePose(8.0, 4.0);

  // 1. 全图基准搜索
  const auto full_path = planner.plan(start, goal, GoalPolicy::EXACT, []() {return false;});
  ASSERT_GT(full_path.poses.size(), 5u);
  const size_t full_expansions = planner.lastDiagnostics().field_expansions;

  // 2. Region Mask（限制 y in [2.5, 5.5]）∩ 局部窗口（x in [1.0, 9.0]）
  const auto & g = map.geometry();
  std::vector<uint8_t> region_mask(g.size(), 0);
  for (unsigned int y = 50; y <= 110; ++y) {
    for (unsigned int x = 20; x <= 180; ++x) {
      region_mask[static_cast<size_t>(y) * g.width + x] = 1;
    }
  }
  SearchROI roi;
  roi.min_x = 20;
  roi.max_x = 180;
  roi.min_y = 50;
  roi.max_y = 110;
  roi.region_mask = &region_mask;

  const auto roi_path1 = planner.plan(start, goal, GoalPolicy::EXACT, []() {return false;}, {}, &roi);
  ASSERT_GT(roi_path1.poses.size(), 5u);
  const size_t roi_expansions = planner.lastDiagnostics().field_expansions;
  EXPECT_LT(roi_expansions, full_expansions);

  // 路径所有点严格位于 Region Mask 允许范围内
  for (const auto & pose : roi_path1.poses) {
    EXPECT_GE(pose.pose.position.y, 2.45);
    EXPECT_LE(pose.pose.position.y, 5.55);
  }

  // 连续第二次调用（复用 buffers_）产生一致路径
  const auto roi_path2 = planner.plan(start, goal, GoalPolicy::EXACT, []() {return false;}, {}, &roi);
  EXPECT_EQ(roi_path1.poses.size(), roi_path2.poses.size());
}

}  // namespace
}  // namespace topology_global_planner::grid
