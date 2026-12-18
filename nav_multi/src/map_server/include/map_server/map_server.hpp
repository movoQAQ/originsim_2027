#pragma once

#include "map_server/costmap_generator.hpp"
#include "map_server/dynamic_cloud_filter.hpp"
#include "map_server/dynamic_clusterer.hpp"
#include "map_server/dynamic_tracker.hpp"
#include "map_server/static_map.hpp"
#include "map_server/velocity_field.hpp"

#include <atomic>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>
#include <memory>

namespace map_server
{

struct RegisteredCloudFrame
{
  std::string frame_id{"map"};
  double observation_stamp_s{0}, received_stamp_s{0};
  DynamicCloud::ConstPtr cloud;
  Eigen::Vector3d robot_map{0, 0, 0};
  Eigen::Isometry3d map_from_odom{Eigen::Isometry3d::Identity()};
};

struct MapServerConfig
{
  CostmapOptions cost;
  RadarOptions radar;
  DynamicFilterOptions cloud_filter;
  DynamicMemoryOptions cloud_memory;
  DbscanOptions dbscan;
  TrackerOptions tracker;
  VelocityFieldOptions velocity_field;

  double processing_timeout{0.25};
  double cloud_timeout{0.5}, accumulate_duration{0.35}, update_frequency{20};
  double localization_jump_m{0.5}, localization_jump_rad{0.35};

  size_t accumulate_frames{4},
         max_cloud_points{200000},
         max_accumulated_points{500000};
};

// 新增：点云调试快照
// 必须在 MapPublication 之前定义
struct CloudDebugSnapshot
{
  double stamp_s{0.0};

  // 原始先验地图差分点云
  DynamicCloud::ConstPtr difference;

  // SOR 滤波后的点云
  DynamicCloud::ConstPtr filtered;
  DistanceCloud::ConstPtr distances;
  DynamicCloud::ConstPtr matches;
};

struct MapPublication
{
  std::shared_ptr<const DerivedMaps> maps;
  std::shared_ptr<const DynamicObstacleView> dynamic;

  DynamicHealth health;

  uint64_t input_version{0};
  std::string worker_error;

  // 新增：用于 ROS 2 点云可视化的快照
  std::shared_ptr<const CloudDebugSnapshot> cloud_debug;

  // 新增：动态速度扩散场（velocity_delta）稀疏可视化快照（订阅者门控）
  std::shared_ptr<const VelocityDeltaSnapshot> velocity_delta;
};

class MapServer
{
public:
  explicit MapServer(MapServerConfig config = {});

  ~MapServer();

  void setNearestDebug(bool enabled)
  {
    nearest_debug_.store(enabled, std::memory_order_relaxed);
  }

  void setVelocityDeltaDebug(bool enabled)
  {
    velocity_delta_debug_.store(enabled, std::memory_order_relaxed);
  }

  bool loadStaticMap(const StaticMapFiles &files);

  const std::string &lastError() const
  {
    return last_error_;
  } // setup only, before start

  void updateRegisteredCloud(
      const RegisteredCloudFrame &frame_map);

  void updateRadarAllies(
      const RadarTargetFrame &frame_map);

  void updateRadarEnemies(
      const RadarTargetFrame &frame_map);

  RegionId regionAt(
      const Eigen::Vector2d &map_xy) const;

  std::optional<float> heightAt(
      const Eigen::Vector2d &map_xy) const;

  std::optional<float> depthAt(
      const Eigen::Vector2d &map_xy) const;

  std::shared_ptr<const StaticMap> getStaticMap() const;
  DynamicCloud::ConstPtr getStaticCloud() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return filter_ ? filter_->staticCloud() : nullptr;
  }

  std::shared_ptr<const DerivedMaps> getDerivedMaps() const;

  std::shared_ptr<const DynamicObstacleView>
  getLatestDynamicObstacles() const;

  DynamicHealth getDynamicHealth() const;

  MapPublication publication() const;

  std::string getWorkerError() const;

  // ROS adapter supplies observation-clock now and
  // monotonic reception-clock now.
  // A ROS-clock rollback resets every source atomically;
  // it is not an observation.
  void advanceTime(double ros_now, double steady_now);

  void reportCloudError();

  void start();

  void stop();

private:
  DynamicHealth healthLocked() const;

  void refreshDynamicLocked();

  void resetLocked();

  void run();

  MapServerConfig config_;

  std::shared_ptr<const StaticMap> static_;

  std::shared_ptr<const DistanceGrid> static_edt_;

  std::unique_ptr<DynamicCloudFilter> filter_;

  DynamicClusterer clusterer_;

  DynamicTracker tracker_;

  VelocityFieldGenerator velocity_field_;

  DynamicMemory memory_;

  RadarTargetCache allies_, enemies_;

  mutable std::mutex mutex_;

  std::condition_variable wake_;

  std::thread worker_;

  bool stopping_{false},
       clock_seen_{false},
       cloud_seen_{false},
       cloud_error_{false};

  double ros_now_{0},
         steady_now_{0},
         cloud_stamp_{0},
         cloud_received_{0},
         accepted_cloud_{-1};

  double worker_steady_{0};

  uint64_t input_version_{0},
           epoch_{0},
           derived_version_{0},
           dynamic_version_{0};

  std::optional<RegisteredCloudFrame> pending_cloud_;

  std::shared_ptr<const BinaryGrid> cloud_mask_;

  std::vector<TrackedObstacle> tracks_;

  std::vector<ObstacleCircle> moving_bodies_;

  std::shared_ptr<const DynamicObstacleView> dynamic_;

  std::shared_ptr<const DerivedMaps> derived_;

  std::string last_error_, worker_error_;

  // 新增：保存最新的点云差分与 SOR 滤波结果
  std::shared_ptr<const CloudDebugSnapshot> cloud_debug_;
  std::shared_ptr<const VelocityDeltaSnapshot> velocity_delta_;
  std::atomic<bool> nearest_debug_{false};
  std::atomic<bool> velocity_delta_debug_{false};
};

} // namespace map_server