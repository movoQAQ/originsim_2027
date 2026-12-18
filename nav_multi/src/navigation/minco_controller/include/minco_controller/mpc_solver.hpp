#pragma once

#include <functional>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "minco_controller/mpc_types.hpp"

namespace minco_controller {

// 纯 C++ MPC 求解器：不依赖 ROS，仅依赖 Eigen 与 qpOASES。
class MpcSolver
{
public:
  // Evaluated only between QP solves. False means unavailable/invalid map data.
  // preview_t < 0 表示仅查询静态/基础距离场（用于参考轨迹走廊基线）；
  // preview_t >= 0 表示在未来 preview_t 秒做动态目标时空联合查询。
  using CostSampler = std::function<bool(const Eigen::Vector2d &, double, CostLinearization &)>;

  using EnvelopeSampler = std::function<bool(
    const State &, const Control &, std::vector<SafetyPlane> &)>;
  using MotionSampler = std::function<bool(
    const State &, const State &, std::vector<SafetyPlane> &)>;

  explicit MpcSolver(const MPCConfig & config);

  void setConfig(const MPCConfig & config);
  void setPreviousControl(const Control & command);

  // @brief 求解一次 MPC。
  // @param curr 当前状态 (map)
  // @param ref_traj 参考轨迹 (horizon 个点，若不足由插件层补齐)
  // @param out_u 输出控制 (map)
  // @param out_pred (可选) 输出预测轨迹
  // @param sample_cost EDT 障碍软代价，在 QP 外查询
  // @param observed 未补偿的观测状态，锚定 [0, delay] 延迟安全包络
  // @param sample_envelope 对不确定延迟下的整个轮廓移动区域生成安全平面
  // @param command_model 相位前馈、死区与固定角速度，均在 QP 内处理
  // @param sample_motion 每段真实 Footprint 移动区域的安全平面
  // @return 是否求解成功
  bool solve(const State & curr,
    const std::vector<ReferencePoint> & ref_traj,
    Control & out_u,
    std::vector<State> * out_pred = nullptr,
    const CostSampler & sample_cost = {},
    const State * observed = nullptr,
    const EnvelopeSampler & sample_envelope = {},
    const CommandModel & command_model = {},
    const MotionSampler & sample_motion = {});

  void reset();
  int lastStatus() const {return last_status_;}
  std::string lastStatusMessage() const;

  Eigen::Vector3d getLastControl() const { return last_u_global_; }

private:
  using RowMajorMatrixXd = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

  bool solveImpl(const State & curr, const std::vector<ReferencePoint> & ref_traj,
    Control & out_u, std::vector<State> * out_pred, const CostSampler & sample_cost,
    const State * observed, const EnvelopeSampler & sample_envelope,
    const MotionSampler & sample_motion,
    const std::vector<double> * cached_ref_cost = nullptr,
    const std::vector<CostLinearization> * seed_costs = nullptr,
    std::vector<CostLinearization> * out_costs = nullptr);
  CommandModel command_model_;
  bool zero_first_translation_{false};
  Eigen::Vector2d first_motion_direction_{0.0, 0.0};
  double first_motion_minimum_{0.0};

  bool solveOnce(const State & curr, const std::vector<ReferencePoint> & ref_traj,
    const std::vector<CostLinearization> & costs, Control & out_u,
    std::vector<State> * out_pred);

  // 利用积分器后缀和结构组装 condensed QP：0.5*U^T H U + g^T U
  // 固定角速度模式下自动降维至 2D 平移控制 U_xy (nV = 2N)，结果直接写入行主序成员缓冲。
  bool buildCondensedQP(const State & curr,
    const std::vector<ReferencePoint> & ref_traj,
    const std::vector<CostLinearization> & costs);

private:
  MPCConfig config_;

  // Previous accepted global command; frozen across sequential QP iterations.
  Eigen::Vector3d last_u_global_{0.0, 0.0, 0.0};
  bool has_last_u_{false};
  int last_status_{0};

  // Reusable row-major QP buffers (zero-copy into qpOASES) and suffix-sum scratch.
  RowMajorMatrixXd H_buf_;
  Eigen::VectorXd g_buf_;
  Eigen::VectorXd lb_buf_;
  Eigen::VectorXd ub_buf_;
  RowMajorMatrixXd A_con_buf_;
  Eigen::VectorXd lbA_buf_;
  Eigen::VectorXd ubA_buf_;
  std::vector<double> x_opt_buf_;
  std::vector<Eigen::Matrix2d> suffix_S_xy_;
  std::vector<Eigen::Vector2d> suffix_p_xy_;
  std::vector<double> suffix_p_z_;
};

}  // namespace minco_controller
