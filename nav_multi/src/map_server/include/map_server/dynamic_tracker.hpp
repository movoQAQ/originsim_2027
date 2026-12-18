#pragma once

#include "map_server/derived_maps.hpp"
#include "map_server/dynamic_clusterer.hpp"
#include <Eigen/Core>
#include <cstdint>
#include <vector>

namespace map_server
{

struct TrackerOptions
{
  bool enabled{true};
  double association_gate_m{0.65};
  double association_speed_gain_s{0.35};
  int min_hits{2};
  double max_coast_s{0.35};
  double moving_speed_on_mps{0.25};
  double moving_speed_off_mps{0.15};
  double moving_displacement_m{0.25};
  double quasi_static_hold_s{0.5};
  double process_noise_accel{4.0};
  double measurement_noise_pos{0.06};
  double accel_decay_rate{1.0};
  double predict_accel_damping{1.8};
  double max_speed_mps{6.0};
  double max_accel_mps2{4.5};
  double uncertainty_rate_mps{0.08};
  double max_uncertainty_m{0.45};
  double max_dt_s{0.5};

  void validate() const;
};

struct TrackerUpdateOutput
{
  // 所有已确认目标（MOVING + QUASI_STATIC），供可视化与下游查询。
  std::vector<TrackedObstacle> tracks;
  // 仅包含处于 QUASI_STATIC 或尚未确认运动的目标栅格（供直接调用方使用）。
  std::vector<DynamicCell> quasi_static_cells;
  // 仅包含本帧通过匈牙利真实关联到已确认 MOVING 轨迹的聚类栅格；
  // MapServer 从完整的 detection.cells 中仅扣除此集合，确保 DBSCAN 过滤失败或
  // 邻近静态障碍物绝不会从地图中漏检。
  std::vector<DynamicCell> moving_excluded_cells;
  // 处于 MOVING 状态的当前瞬时物理本体，用于当帧硬占据（无衰减拖尾）。
  std::vector<ObstacleCircle> moving_bodies;
};

// 门控匈牙利关联 + 6 维阻尼恒加速（CA）卡尔曼滤波多目标追踪器。
// 内部滤波状态严格按传感器观测时间轴（obs_stamp_s）递推；无观测周期的 advance(now_s)
// 仅执行超时清理并记录查询时刻，绝不修改滤波状态或观测水位，避免传感器延迟引起误清空。
class DynamicTracker
{
public:
  explicit DynamicTracker(TrackerOptions options = {});

  void clear();

  // 无新观测时按当前 ROS 时钟推进超时清理，不修改滤波器的观测时间基线。
  void advance(double now_s);

  // 用当前帧 DBSCAN 聚类结果在观测时刻 obs_stamp_s 更新追踪器，并完成动静态双层分流。
  // 可选 eval_stamp_s >= obs_stamp_s 用于将导出快照无损前推到当前查询时刻。
  TrackerUpdateOutput update(const std::vector<DynamicCluster> &clusters, double obs_stamp_s,
                             double eval_stamp_s = -1.0);

  // 按指定查询时刻（默认使用当前最新查询/观测时刻）导出无损阻尼外推快照。
  std::vector<TrackedObstacle> confirmedTracks(double eval_stamp_s = -1.0) const;
  std::vector<ObstacleCircle> movingBodies(double eval_stamp_s = -1.0) const;

  const TrackerOptions &options() const
  {
    return options_;
  }

private:
  struct InternalTrack
  {
    using StateVec = Eigen::Matrix<double, 6, 1>;
    using CovMat = Eigen::Matrix<double, 6, 6>;

    uint32_t id{0};
    TrackState state{TrackState::TENTATIVE};
    StateVec x{StateVec::Zero()};
    CovMat P{CovMat::Identity()};
    Eigen::Vector2d birth_pos{0.0, 0.0};
    double z_center{0.3};
    double radius_m{0.3};
    Eigen::Vector3d bbox_size{0.5, 0.5, 0.5};
    double last_seen_s{0.0};
    double last_predict_s{0.0};
    double low_speed_since_s{-1.0};
    int hits{0};
    int misses{0};
    bool has_moved{false};
  };

  void predictTrack(InternalTrack &track, double dt) const;
  void correctTrack(InternalTrack &track, const DynamicCluster &cluster, double stamp_s) const;
  void updateTrackState(InternalTrack &track, double stamp_s) const;
  double resolveEvalStamp(double eval_stamp_s) const;
  TrackedObstacle toPublic(const InternalTrack &track, double eval_stamp_s) const;

  TrackerOptions options_;
  std::vector<InternalTrack> tracks_;
  uint32_t next_id_{1};
  // 传感器观测时间轴（仅由 update 推进）与系统查询时间轴（由 advance 推进）严格分离。
  double last_obs_stamp_s_{0.0};
  bool obs_initialized_{false};
  double last_advance_s_{0.0};
  bool advance_initialized_{false};
};

} // namespace map_server
