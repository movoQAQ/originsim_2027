#pragma once

#include "map_server/derived_maps.hpp"
#include <Eigen/Core>
#include <memory>
#include <vector>

namespace map_server
{

struct VelocityFieldOptions
{
  bool enabled{true};
  double min_speed_mps{0.20};
  double forward_horizon_s{1.4};
  double max_forward_length_m{2.6};
  double core_margin_m{0.25};
  double back_margin_m{0.30};
  double lateral_margin_m{0.45};
  double lateral_speed_gain_s{0.20};
  // 叠加到 float costmap 的最大软代价权重（始终有限，不污染 collision_mask）。
  double cost_weight{8.0};
  // 供可视化与解析距离折减使用的等效米制增量（velocity_delta）。
  double delta_base_m{0.35};
  double delta_speed_gain_s{0.25};
  double max_delta_m{1.0};
  double viz_threshold{0.02};

  void validate() const;
};

struct VelocityDeltaCell
{
  float x{0.0f};
  float y{0.0f};
  float phi{0.0f};     // 归一化扩散强度 [0, 1]，对应彩虹热力色标
  float delta_m{0.0f}; // 等效速度扩散距离增量（米）
};

struct VelocityDeltaSnapshot
{
  double stamp_s{0.0};
  double resolution{0.05};
  std::vector<VelocityDeltaCell> cells;
};

struct VelocityFieldSample
{
  double phi{0.0};
  double delta_m{0.0};
  Eigen::Vector2d grad_phi{0.0, 0.0}; // d(phi)/d(x, y)，指向扩散场上升方向
};

// 非对称水滴/胶囊动态速度扩散场（velocity_delta）：
// - 后方紧贴车尾（无拖影），前方沿目标速度方向光滑拉长；
// - 局部 AABB 更新 costmap 软代价（不改变硬碰撞掩码），并输出稀疏可视化层。
class VelocityFieldGenerator
{
public:
  explicit VelocityFieldGenerator(VelocityFieldOptions options = {});

  // 解析查询任意世界坐标点 (x, y) 的扩散强度与 C1 连续梯度（供 MPC 提前侧移使用）。
  VelocityFieldSample evaluatePoint(const Eigen::Vector2d &point,
                                    const std::vector<TrackedObstacle> &tracks) const;

  // 将所有 MOVING 目标的 velocity_delta 软代价叠加到 costmap，
  // 仅遍历每个目标周围紧凑包围盒；capture_viz=true 时同步收集稀疏可视化点。
  std::shared_ptr<const VelocityDeltaSnapshot>
  applyToCostmap(const std::vector<TrackedObstacle> &tracks, double stamp_s, CostGrid &costmap,
                 const BinaryGrid &collision_mask, bool capture_viz) const;

  const VelocityFieldOptions &options() const
  {
    return options_;
  }

private:
  struct KernelParams
  {
    Eigen::Vector2d origin;
    Eigen::Vector2d u; // 单位速度方向
    Eigen::Vector2d n; // 单位法向 (-u.y, u.x)
    double a_fwd{0.6};
    double a_back{0.5};
    double b_lat{0.7};
    double delta_amp{0.5};
  };

  bool buildKernel(const TrackedObstacle &track, KernelParams &out) const;
  static void evalKernel(const Eigen::Vector2d &point, const KernelParams &k, double &phi,
                         Eigen::Vector2d *grad_phi);

  VelocityFieldOptions options_;
};

} // namespace map_server
