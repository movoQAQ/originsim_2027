#include "map_server/dynamic_tracker.hpp"

#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_set>

namespace map_server
{
namespace
{
// 经典 Jonker-Volgenant / Kuhn-Munkres O(N^3) 最小代价指派（N <= 64 时耗时数微秒）。
std::vector<int> solveHungarian(const std::vector<std::vector<double>> &cost)
{
  const size_t n = cost.size();
  if (n == 0)
  {
    return {};
  }
  const size_t m = cost[0].size();
  if (m == 0)
  {
    return std::vector<int>(n, -1);
  }
  const size_t dim = std::max(n, m);
  constexpr double kInf = 1e12;
  std::vector<std::vector<double>> a(dim + 1, std::vector<double>(dim + 1, 0.0));
  for (size_t i = 0; i < n; ++i)
  {
    for (size_t j = 0; j < m; ++j)
    {
      a[i + 1][j + 1] = cost[i][j];
    }
  }

  std::vector<double> u(dim + 1, 0.0), v(dim + 1, 0.0);
  std::vector<int> p(dim + 1, 0), way(dim + 1, 0);

  for (size_t i = 1; i <= dim; ++i)
  {
    p[0] = static_cast<int>(i);
    size_t j0 = 0;
    std::vector<double> minv(dim + 1, kInf);
    std::vector<bool> used(dim + 1, false);
    do
    {
      used[j0] = true;
      const int i0 = p[j0];
      double delta = kInf;
      size_t j1 = 0;
      for (size_t j = 1; j <= dim; ++j)
      {
        if (used[j])
        {
          continue;
        }
        const double cur = a[static_cast<size_t>(i0)][j] - u[static_cast<size_t>(i0)] - v[j];
        if (cur < minv[j])
        {
          minv[j] = cur;
          way[j] = static_cast<int>(j0);
        }
        if (minv[j] < delta)
        {
          delta = minv[j];
          j1 = j;
        }
      }
      for (size_t j = 0; j <= dim; ++j)
      {
        if (used[j])
        {
          u[static_cast<size_t>(p[j])] += delta;
          v[j] -= delta;
        }
        else
        {
          minv[j] -= delta;
        }
      }
      j0 = j1;
    } while (p[j0] != 0);

    do
    {
      const size_t j1 = static_cast<size_t>(way[j0]);
      p[j0] = p[j1];
      j0 = j1;
    } while (j0 != 0);
  }

  std::vector<int> assignment(n, -1);
  for (size_t j = 1; j <= m; ++j)
  {
    if (p[j] > 0 && static_cast<size_t>(p[j]) <= n)
    {
      assignment[static_cast<size_t>(p[j] - 1)] = static_cast<int>(j - 1);
    }
  }
  return assignment;
}
} // namespace

void TrackerOptions::validate() const
{
  for (double v : {association_gate_m, association_speed_gain_s, max_coast_s, moving_speed_on_mps,
                   moving_speed_off_mps, moving_displacement_m, quasi_static_hold_s,
                   process_noise_accel, measurement_noise_pos, accel_decay_rate,
                   predict_accel_damping, max_speed_mps, max_accel_mps2, uncertainty_rate_mps,
                   max_uncertainty_m, max_dt_s})
  {
    if (!std::isfinite(v) || v < 0.0)
    {
      throw std::invalid_argument("Invalid DynamicTracker parameter");
    }
  }
  if (association_gate_m <= 0.0 || min_hits < 1 || max_coast_s <= 0.0 ||
      moving_speed_on_mps <= 0.0 || moving_speed_off_mps > moving_speed_on_mps ||
      process_noise_accel <= 0.0 || measurement_noise_pos <= 0.0 || max_speed_mps <= 0.0 ||
      max_accel_mps2 <= 0.0 || max_dt_s <= 0.0)
  {
    throw std::invalid_argument("Invalid DynamicTracker threshold or noise covariance");
  }
}

DynamicTracker::DynamicTracker(TrackerOptions options) : options_(options)
{
  options_.validate();
}

void DynamicTracker::clear()
{
  tracks_.clear();
  obs_initialized_ = false;
  last_obs_stamp_s_ = 0.0;
  advance_initialized_ = false;
  last_advance_s_ = 0.0;
}

void DynamicTracker::predictTrack(InternalTrack &track, double dt) const
{
  if (!std::isfinite(dt) || dt <= 0.0)
  {
    return;
  }
  const double clamped_dt = std::min(dt, options_.max_dt_s);
  const double dt2 = 0.5 * clamped_dt * clamped_dt;
  const double decay = std::exp(-options_.accel_decay_rate * clamped_dt);

  Eigen::Matrix<double, 6, 6> F = Eigen::Matrix<double, 6, 6>::Identity();
  F(0, 2) = clamped_dt;
  F(1, 3) = clamped_dt;
  F(0, 4) = dt2;
  F(1, 5) = dt2;
  F(2, 4) = clamped_dt;
  F(3, 5) = clamped_dt;
  F(4, 4) = decay;
  F(5, 5) = decay;

  track.x = F * track.x;

  // 防止外推漂移，对速度与加速度施加物理限幅。
  Eigen::Vector2d vel(track.x(2), track.x(3));
  const double v_norm = vel.norm();
  if (v_norm > options_.max_speed_mps)
  {
    vel *= options_.max_speed_mps / v_norm;
    track.x(2) = vel.x();
    track.x(3) = vel.y();
  }
  Eigen::Vector2d acc(track.x(4), track.x(5));
  const double a_norm = acc.norm();
  if (a_norm > options_.max_accel_mps2)
  {
    acc *= options_.max_accel_mps2 / a_norm;
    track.x(4) = acc.x();
    track.x(5) = acc.y();
  }

  // 离散白噪声加速度过程噪声矩阵 Q (按轴独立 3x3 块)
  const double q = options_.process_noise_accel * options_.process_noise_accel;
  const double dt3 = clamped_dt * clamped_dt * clamped_dt;
  const double dt4 = dt3 * clamped_dt;
  const double dt5 = dt4 * clamped_dt;
  const double q_pp = q * dt5 / 20.0;
  const double q_pv = q * dt4 / 8.0;
  const double q_pa = q * dt3 / 6.0;
  const double q_vv = q * dt3 / 3.0;
  const double q_va = q * clamped_dt * clamped_dt / 2.0;
  const double q_aa = q * clamped_dt;

  Eigen::Matrix<double, 6, 6> Q = Eigen::Matrix<double, 6, 6>::Zero();
  for (int axis = 0; axis < 2; ++axis)
  {
    const int p = axis;
    const int v = axis + 2;
    const int a = axis + 4;
    Q(p, p) = q_pp;
    Q(p, v) = Q(v, p) = q_pv;
    Q(p, a) = Q(a, p) = q_pa;
    Q(v, v) = q_vv;
    Q(v, a) = Q(a, v) = q_va;
    Q(a, a) = q_aa;
  }

  track.P = F * track.P * F.transpose() + Q;
  track.P = 0.5 * (track.P + track.P.transpose());
}

void DynamicTracker::correctTrack(InternalTrack &track, const DynamicCluster &cluster,
                                  double stamp_s) const
{
  Eigen::Matrix<double, 2, 6> H = Eigen::Matrix<double, 2, 6>::Zero();
  H(0, 0) = 1.0;
  H(1, 1) = 1.0;

  const double r_var = options_.measurement_noise_pos * options_.measurement_noise_pos;
  Eigen::Matrix2d R = Eigen::Matrix2d::Identity() * r_var;

  const Eigen::Vector2d z = cluster.center;
  const Eigen::Vector2d y = z - H * track.x;
  const Eigen::Matrix2d S = H * track.P * H.transpose() + R;
  const Eigen::Matrix<double, 6, 2> K = track.P * H.transpose() * S.inverse();

  track.x += K * y;
  const Eigen::Matrix<double, 6, 6> I = Eigen::Matrix<double, 6, 6>::Identity();
  const Eigen::Matrix<double, 6, 6> I_KH = I - K * H;
  // Joseph 形式更新协方差，确保数值对称正定。
  track.P = I_KH * track.P * I_KH.transpose() + K * R * K.transpose();
  track.P = 0.5 * (track.P + track.P.transpose());

  // 限幅速度与加速度
  Eigen::Vector2d vel(track.x(2), track.x(3));
  const double v_norm = vel.norm();
  if (v_norm > options_.max_speed_mps)
  {
    vel *= options_.max_speed_mps / v_norm;
    track.x(2) = vel.x();
    track.x(3) = vel.y();
  }
  Eigen::Vector2d acc(track.x(4), track.x(5));
  const double a_norm = acc.norm();
  if (a_norm > options_.max_accel_mps2)
  {
    acc *= options_.max_accel_mps2 / a_norm;
    track.x(4) = acc.x();
    track.x(5) = acc.y();
  }

  // 指数平滑外形尺寸，避免单帧遮挡导致半径剧烈抖动。
  constexpr double kGeomAlpha = 0.35;
  track.radius_m = (1.0 - kGeomAlpha) * track.radius_m + kGeomAlpha * cluster.radius_m;
  track.bbox_size = (1.0 - kGeomAlpha) * track.bbox_size + kGeomAlpha * cluster.bbox_size;
  track.z_center =
      (1.0 - kGeomAlpha) * track.z_center + kGeomAlpha * 0.5 * (cluster.z_min + cluster.z_max);
  track.last_seen_s = stamp_s;
  track.last_predict_s = stamp_s;
  ++track.hits;
  track.misses = 0;

  updateTrackState(track, stamp_s);
}

void DynamicTracker::updateTrackState(InternalTrack &track, double stamp_s) const
{
  const Eigen::Vector2d pos(track.x(0), track.x(1));
  const double speed = std::hypot(track.x(2), track.x(3));
  const double disp = (pos - track.birth_pos).norm();

  if (track.hits < options_.min_hits)
  {
    track.state = TrackState::TENTATIVE;
    return;
  }

  if (speed >= options_.moving_speed_on_mps || disp >= options_.moving_displacement_m)
  {
    if (speed >= options_.moving_speed_off_mps)
    {
      track.has_moved = true;
      track.low_speed_since_s = -1.0;
      track.state = TrackState::MOVING;
      return;
    }
  }

  if (track.state == TrackState::MOVING)
  {
    if (speed < options_.moving_speed_off_mps)
    {
      if (track.low_speed_since_s < 0.0)
      {
        track.low_speed_since_s = stamp_s;
      }
      if (stamp_s - track.low_speed_since_s >= options_.quasi_static_hold_s)
      {
        track.state = TrackState::QUASI_STATIC;
        track.x(2) = 0.0;
        track.x(3) = 0.0;
        track.x(4) = 0.0;
        track.x(5) = 0.0;
      }
    }
    else
    {
      track.low_speed_since_s = -1.0;
    }
  }
  else
  {
    track.state = TrackState::QUASI_STATIC;
  }
}

double DynamicTracker::resolveEvalStamp(double eval_stamp_s) const
{
  if (std::isfinite(eval_stamp_s) && eval_stamp_s >= 0.0)
  {
    return eval_stamp_s;
  }
  if (obs_initialized_ && advance_initialized_)
  {
    return std::max(last_obs_stamp_s_, last_advance_s_);
  }
  if (obs_initialized_)
  {
    return last_obs_stamp_s_;
  }
  return advance_initialized_ ? last_advance_s_ : 0.0;
}

TrackedObstacle DynamicTracker::toPublic(const InternalTrack &track, double eval_stamp_s) const
{
  TrackedObstacle out;
  out.id = track.id;
  out.state = track.state;
  out.position = Eigen::Vector2d(track.x(0), track.x(1));
  out.z_center = track.z_center;
  out.velocity = Eigen::Vector2d(track.x(2), track.x(3));
  out.acceleration = Eigen::Vector2d(track.x(4), track.x(5));
  out.radius_m = track.radius_m;
  out.bbox_size = track.bbox_size;
  const double hit_score = std::clamp(static_cast<double>(track.hits) / 5.0, 0.2, 1.0);
  const double miss_decay = std::pow(0.75, static_cast<double>(track.misses));
  out.confidence = hit_score * miss_decay;
  out.accel_damping = options_.predict_accel_damping;
  out.uncertainty_rate_mps = options_.uncertainty_rate_mps;
  out.max_uncertainty_m = options_.max_uncertainty_m;

  // 若查询时刻超前于最近一次观测滤波时刻，执行只读阻尼前推，不修改内部 KF 状态。
  const double dt = std::clamp(eval_stamp_s - track.last_predict_s, 0.0, options_.max_coast_s);
  if (dt > 1e-4 && track.state == TrackState::MOVING)
  {
    out.position = out.predictPosition(dt);
    const double lambda = options_.predict_accel_damping;
    if (std::isfinite(lambda) && lambda > 1e-4)
    {
      const double exp_l = std::exp(-lambda * dt);
      out.velocity += out.acceleration * ((1.0 - exp_l) / lambda);
      out.acceleration *= exp_l;
    }
    else
    {
      out.velocity += out.acceleration * dt;
    }
    const double v_norm = out.velocity.norm();
    if (v_norm > options_.max_speed_mps)
    {
      out.velocity *= options_.max_speed_mps / v_norm;
    }
  }
  return out;
}

void DynamicTracker::advance(double now_s)
{
  if (!std::isfinite(now_s))
  {
    return;
  }
  // 仅检测查询时钟自身的真正回退；不与传感器观测时间混用。
  if (advance_initialized_ && now_s < last_advance_s_ - 1e-6)
  {
    clear();
    return;
  }
  tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
                               [&](const InternalTrack &t)
                               { return now_s - t.last_seen_s > options_.max_coast_s; }),
                tracks_.end());
  last_advance_s_ = now_s;
  advance_initialized_ = true;
}

TrackerUpdateOutput DynamicTracker::update(const std::vector<DynamicCluster> &clusters,
                                           double obs_stamp_s, double eval_stamp_s)
{
  TrackerUpdateOutput output;
  if (!std::isfinite(obs_stamp_s))
  {
    return output;
  }
  if (obs_initialized_ && obs_stamp_s < last_obs_stamp_s_ - 1e-6)
  {
    // 真正的传感器观测时钟回退才重置追踪器。
    clear();
  }
  else if (obs_initialized_ && obs_stamp_s <= last_obs_stamp_s_)
  {
    // 重复或乱序旧帧直接忽略，不清空已有轨迹。
    const double query_t = resolveEvalStamp(eval_stamp_s);
    output.tracks = confirmedTracks(query_t);
    output.moving_bodies = movingBodies(query_t);
    return output;
  }

  // 1. 严格沿观测时间轴预测现有轨迹到 obs_stamp_s
  for (auto &track : tracks_)
  {
    const double dt = obs_stamp_s - track.last_predict_s;
    if (dt > 1e-4)
    {
      predictTrack(track, dt);
      track.last_predict_s = obs_stamp_s;
    }
  }

  // 2. 构造门控代价矩阵并求解最优指派
  const size_t n_tracks = tracks_.size();
  const size_t n_det = clusters.size();
  std::vector<bool> track_matched(n_tracks, false);
  std::vector<bool> det_matched(n_det, false);
  std::vector<int> det_to_track(n_det, -1);

  if (n_tracks > 0 && n_det > 0)
  {
    constexpr double kInvalidCost = 1e6;
    std::vector<std::vector<double>> cost(n_tracks, std::vector<double>(n_det, kInvalidCost));
    for (size_t i = 0; i < n_tracks; ++i)
    {
      const Eigen::Vector2d pred(tracks_[i].x(0), tracks_[i].x(1));
      const double speed = std::hypot(tracks_[i].x(2), tracks_[i].x(3));
      const double dt_since_seen = std::max(0.05, obs_stamp_s - tracks_[i].last_seen_s);
      const double gate = options_.association_gate_m +
                          options_.association_speed_gain_s * speed * dt_since_seen;
      for (size_t j = 0; j < n_det; ++j)
      {
        const double dist = (pred - clusters[j].center).norm();
        if (dist <= gate)
        {
          cost[i][j] = dist;
        }
      }
    }

    const auto assignment = solveHungarian(cost);
    for (size_t i = 0; i < n_tracks; ++i)
    {
      const int j = assignment[i];
      if (j >= 0 && static_cast<size_t>(j) < n_det &&
          cost[i][static_cast<size_t>(j)] < kInvalidCost * 0.5)
      {
        track_matched[i] = true;
        det_matched[static_cast<size_t>(j)] = true;
        det_to_track[static_cast<size_t>(j)] = static_cast<int>(i);
      }
    }
  }

  // 3. 更新已匹配轨迹，并严格按真实匈牙利关联结果做动静态双层分流（在删除超时轨迹前完成）：
  //    仅将「本帧真实关联到已确认 MOVING 轨迹」的聚类栅格加入 moving_excluded_cells；
  //    其余所有聚类（QUASI_STATIC、TENTATIVE、未匹配簇）均保留给 DynamicMemory，
  //    绝不按空间距离误剔除邻近静止障碍物。
  std::unordered_set<DynamicCell, DynamicCellHash> moving_cells;
  std::unordered_set<DynamicCell, DynamicCellHash> quasi_cells;
  for (size_t j = 0; j < n_det; ++j)
  {
    const int ti = det_to_track[j];
    bool associated_moving = false;
    if (ti >= 0)
    {
      auto &matched_track = tracks_[static_cast<size_t>(ti)];
      correctTrack(matched_track, clusters[j], obs_stamp_s);
      associated_moving = (matched_track.state == TrackState::MOVING);
    }
    if (associated_moving)
    {
      for (const auto &cell : clusters[j].cells)
      {
        moving_cells.insert(cell);
      }
    }
    else
    {
      for (const auto &cell : clusters[j].cells)
      {
        quasi_cells.insert(cell);
      }
    }
  }
  output.moving_excluded_cells.assign(moving_cells.begin(), moving_cells.end());
  output.quasi_static_cells.assign(quasi_cells.begin(), quasi_cells.end());

  // 4. 处理未匹配轨迹（短时 coasting，超时直接删除不留拖尾）
  for (size_t i = 0; i < n_tracks; ++i)
  {
    if (!track_matched[i])
    {
      ++tracks_[i].misses;
    }
  }
  tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
                               [&](const InternalTrack &t)
                               { return obs_stamp_s - t.last_seen_s > options_.max_coast_s; }),
                tracks_.end());

  // 5. 为未匹配检测簇创建新轨迹
  for (size_t j = 0; j < n_det; ++j)
  {
    if (det_matched[j])
    {
      continue;
    }
    InternalTrack fresh;
    fresh.id = next_id_++;
    fresh.state = (options_.min_hits <= 1) ? TrackState::QUASI_STATIC : TrackState::TENTATIVE;
    fresh.x.setZero();
    fresh.x(0) = clusters[j].center.x();
    fresh.x(1) = clusters[j].center.y();
    fresh.birth_pos = clusters[j].center;
    fresh.P.setZero();
    fresh.P(0, 0) = fresh.P(1, 1) = options_.measurement_noise_pos * options_.measurement_noise_pos;
    fresh.P(2, 2) = fresh.P(3, 3) = 4.0;
    fresh.P(4, 4) = fresh.P(5, 5) = 9.0;
    fresh.z_center = 0.5 * (clusters[j].z_min + clusters[j].z_max);
    fresh.radius_m = clusters[j].radius_m;
    fresh.bbox_size = clusters[j].bbox_size;
    fresh.last_seen_s = obs_stamp_s;
    fresh.last_predict_s = obs_stamp_s;
    fresh.hits = 1;
    fresh.misses = 0;
    tracks_.push_back(std::move(fresh));
  }

  last_obs_stamp_s_ = obs_stamp_s;
  obs_initialized_ = true;

  const double query_t =
      (std::isfinite(eval_stamp_s) && eval_stamp_s >= obs_stamp_s) ? eval_stamp_s : obs_stamp_s;
  output.tracks = confirmedTracks(query_t);
  output.moving_bodies = movingBodies(query_t);
  return output;
}

std::vector<TrackedObstacle> DynamicTracker::confirmedTracks(double eval_stamp_s) const
{
  const double query_t = resolveEvalStamp(eval_stamp_s);
  std::vector<TrackedObstacle> result;
  result.reserve(tracks_.size());
  for (const auto &track : tracks_)
  {
    if (track.state != TrackState::TENTATIVE)
    {
      result.push_back(toPublic(track, query_t));
    }
  }
  return result;
}

std::vector<ObstacleCircle> DynamicTracker::movingBodies(double eval_stamp_s) const
{
  const double query_t = resolveEvalStamp(eval_stamp_s);
  std::vector<ObstacleCircle> bodies;
  for (const auto &track : tracks_)
  {
    if (track.state == TrackState::MOVING)
    {
      const auto pub = toPublic(track, query_t);
      bodies.push_back(ObstacleCircle{pub.position, pub.radius_m});
    }
  }
  return bodies;
}

} // namespace map_server
