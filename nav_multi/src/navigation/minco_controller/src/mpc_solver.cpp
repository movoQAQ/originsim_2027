// Adapted from Walker152/navi_minco_bit, commit 8288b7520ecb635bb27f16b0d49e3cf304f37a72.
#include "minco_controller/mpc_solver.hpp"
#include "minco_controller/recovery_profile.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

#include "color_text.hpp"
#include <qpOASES.hpp>

namespace minco_controller {

static_assert(
  std::is_same_v<qpOASES::real_t, double>,
  "MpcSolver zero-copy buffers require qpOASES::real_t to be double");

MpcSolver::MpcSolver(const MPCConfig & config)
{
  setConfig(config);
}

void MpcSolver::setConfig(const MPCConfig & config)
{
  if (!std::isfinite(config.dt) || config.dt <= 0.0 ||
    config.horizon < 1 || config.horizon > 100 ||
    !config.Q.allFinite() || (config.Q.array() < 0.0).any() ||
    !config.control_delta_weight.allFinite() || (config.control_delta_weight.array() < 0.0).any() ||
    !config.R.allFinite() || (config.R.array() <= 0.0).any() ||
    !std::isfinite(config.q_along) || config.q_along < 0.0 ||
    !std::isfinite(config.q_cross) || config.q_cross < 0.0 ||
    !std::isfinite(config.eps_regularization) || config.eps_regularization <= 0.0 ||
    config.max_working_set_recalculations <= 0 ||
    !std::isfinite(config.obstacle_weight) || config.obstacle_weight < 0.0 ||
    !std::isfinite(config.obstacle_trust_region) || config.obstacle_trust_region <= 0.0 ||
    !std::isfinite(config.dynamic_obstacle_weight) || config.dynamic_obstacle_weight < 0.0 ||
    !std::isfinite(config.dynamic_velocity_field_weight) || config.dynamic_velocity_field_weight < 0.0 ||
    !std::isfinite(config.dynamic_safety_margin) || config.dynamic_safety_margin < 0.0 ||
    !std::isfinite(config.control_period) || config.control_period <= 0.0 ||
    !std::isfinite(config.safety_preview_time) || config.safety_preview_time < 0.0 ||
    config.obstacle_iterations < 1 || config.obstacle_iterations > 10)
  {throw std::invalid_argument("局部控制的预测步长、权重或求解参数无效");}
  for (const auto & bounds : {std::pair{config.vx_min, config.vx_max},
    std::pair{config.vy_min, config.vy_max}, std::pair{config.omega_min, config.omega_max},
    std::pair{config.ax_min, config.ax_max}, std::pair{config.ay_min, config.ay_max},
    std::pair{config.alpha_min, config.alpha_max}})
  {
    if (!std::isfinite(bounds.first) || !std::isfinite(bounds.second) ||
      bounds.first > 0.0 || bounds.second < 0.0 || bounds.first >= bounds.second)
    {throw std::invalid_argument("局部控制的速度和加速度上下限必须有效，并包含零");}
  }
  config_ = config;
  reset();
}

void MpcSolver::reset()
{
  last_u_global_.setZero();
  has_last_u_ = false;
  last_status_ = 0;
}

// 执行器发布停车指令后同步控制历史，避免把未发送的候选解当作上一条命令。
void MpcSolver::setPreviousControl(const Control & command)
{
  const Eigen::Vector3d value(command.vx, command.vy, command.omega);
  if (!value.allFinite()) {throw std::invalid_argument("上一条控制指令含无效数值");}
  last_u_global_ = value;
  has_last_u_ = true;
}

// 日志专用说明，不参与求解分支或安全判断。
std::string MpcSolver::lastStatusMessage() const
{
  switch (last_status_) {
    case 0: return "求解成功";
    case -1: return "当前状态、参考轨迹或延迟预测数据无效";
    case -2: return "预测位置无法取得有效地图或障碍距离数据";
    case -3: return "未找到满足硬避障约束和安全包络的速度";
    case -4: return "输出指令模型或安全包络配置无效";
    case qpOASES::RET_MAX_NWSR_REACHED: return "达到求解迭代上限，尚未找到有效速度";
    case qpOASES::RET_INIT_FAILED_INFEASIBILITY:
      return "当前约束无法同时满足，找不到兼顾速度限制、避障和安全包络的速度";
    default: return "求解器返回异常，未生成可执行速度";
  }
}

bool MpcSolver::buildCondensedQP(const State & curr,
  const std::vector<ReferencePoint> & ref_traj,
  const std::vector<CostLinearization> & costs)
{
  const int N = config_.horizon;
  if (N <= 0 || static_cast<int>(ref_traj.size()) < N) {
    return false;
  }

  // 系统为三轴解耦的常系数积分器：x_{i+1} = x_0 + dt * sum_{j=0..i} u_j。
  // 固定角速度模式（小陀螺）下角速度与 XY 完全解耦，剔除固定变量使 nV 从 3N 降至 2N。
  const bool fixed_w = command_model_.fixed_angular_velocity;
  const int nu = fixed_w ? 2 : 3;
  const int nV = nu * N;
  const double dt = config_.dt;
  const double dt2 = dt * dt;

  const Eigen::Vector3d x0(curr.x, curr.y, curr.yaw);
  // Smooth accepted commands in the QP. The anchor is frozen for every
  // sequential obstacle solve; an intermediate QP must not become u_previous.
  // 硬限制作用于实际发送的速度序列。存在控制延迟时，反馈速度会滞后多个周期，
  // 不能每周期拿同一条旧反馈重新限制指令，否则起步会卡在最低速度。
  const Eigen::Vector3d previous = has_last_u_ ? last_u_global_ :
    Eigen::Vector3d(curr.vx, curr.vy, curr.omega);

  if (fixed_w && config_.use_acc_constraints) {
    const double w_lo = config_.alpha_min * config_.control_period + previous.z();
    const double w_hi = config_.alpha_max * config_.control_period + previous.z();
    if (command_model_.fixed_wz < w_lo - 1e-9 || command_model_.fixed_wz > w_hi + 1e-9) {
      last_status_ = static_cast<int>(qpOASES::RET_INIT_FAILED_INFEASIBILITY);
      return false;
    }
  }

  // 反向递推 O(N) 后缀和：
  // M_i = Q_i + w * g_i * g_i^T,  v_i = Q_i * (x0 - x_ref_i) + w * b_i * g_i
  // H_{j,k} += 2 * dt^2 * S_{max(j,k)},  g_k += 2 * dt * p_k
  suffix_S_xy_.resize(static_cast<size_t>(N));
  suffix_p_xy_.resize(static_cast<size_t>(N));
  if (!fixed_w) {
    suffix_p_z_.resize(static_cast<size_t>(N));
  }

  Eigen::Matrix2d running_S_xy = Eigen::Matrix2d::Zero();
  Eigen::Vector2d running_p_xy = Eigen::Vector2d::Zero();
  double running_p_z = 0.0;

  const double qa = config_.q_along;
  const double qc = config_.q_cross;
  const double qz = config_.Q.z();
  const double w_obs = config_.obstacle_weight;
  const int n_costs = static_cast<int>(costs.size());

  for (int i = N - 1; i >= 0; --i) {
    const double yaw_ref = ref_traj[static_cast<size_t>(i)].path_tangent_yaw;
    const double c = std::cos(yaw_ref);
    const double s = std::sin(yaw_ref);
    // 路径切线 t=(c,s)，法向 n=(-s,c)：Q_xy=qa*t*t^T+qc*n*n^T。
    // 朝向跟踪仅使用独立的 heading_yaw，不参与此处平移权重旋转。
    Eigen::Matrix2d Q_xy;
    Q_xy(0, 0) = qa * c * c + qc * s * s;
    Q_xy(0, 1) = (qa - qc) * c * s;
    Q_xy(1, 0) = Q_xy(0, 1);
    Q_xy(1, 1) = qa * s * s + qc * c * c;

    const Eigen::Vector2d d_xy = x0.head<2>() - ref_traj[static_cast<size_t>(i)].pos;
    Eigen::Matrix2d M_xy = Q_xy;
    Eigen::Vector2d v_xy = Q_xy * d_xy;

    if (i < n_costs && w_obs > 0.0) {
      const auto & cost = costs[static_cast<size_t>(i)];
      const Eigen::Vector2d & grad = cost.gradient;
      if (grad.squaredNorm() > 0.0) {
        const double b = cost.cost + grad.dot(x0.head<2>() - cost.position);
        M_xy.noalias() += w_obs * (grad * grad.transpose());
        v_xy.noalias() += (w_obs * b) * grad;
      }
    }

    running_S_xy += M_xy;
    running_p_xy += v_xy;
    suffix_S_xy_[static_cast<size_t>(i)] = running_S_xy;
    suffix_p_xy_[static_cast<size_t>(i)] = running_p_xy;

    if (!fixed_w) {
      running_p_z += qz * (x0.z() - ref_traj[static_cast<size_t>(i)].heading_yaw);
      suffix_p_z_[static_cast<size_t>(i)] = running_p_z;
    }
  }

  H_buf_.resize(nV, nV);
  H_buf_.setZero();
  g_buf_.resize(nV);

  const double two_dt2 = 2.0 * dt2;
  const double two_dt = 2.0 * dt;
  for (int j = 0; j < N; ++j) {
    const int row_base = j * nu;
    for (int k = j; k < N; ++k) {
      const int col_base = k * nu;
      const Eigen::Matrix2d block = two_dt2 * suffix_S_xy_[static_cast<size_t>(k)];
      H_buf_.block<2, 2>(row_base, col_base) = block;
      if (!fixed_w) {
        H_buf_(row_base + 2, col_base + 2) = two_dt2 * static_cast<double>(N - k) * qz;
      }
      if (k > j) {
        H_buf_.block<2, 2>(col_base, row_base) = block;
        if (!fixed_w) {
          H_buf_(col_base + 2, row_base + 2) = H_buf_(row_base + 2, col_base + 2);
        }
      }
    }
    g_buf_.segment<2>(row_base) = two_dt * suffix_p_xy_[static_cast<size_t>(j)];
    if (!fixed_w) {
      g_buf_(row_base + 2) = two_dt * suffix_p_z_[static_cast<size_t>(j)];
    }
  }

  // 保留原相位补偿的速度前馈倾向，但将最终速度直接作为 QP 变量。
  // 等价于以原始速度 R(+phase)*u 计算输入残差；位置预测始终使用实际 u。
  {
    const double cp = std::cos(command_model_.phase);
    const double sp = std::sin(command_model_.phase);
    Eigen::Matrix2d P;
    P(0, 0) = cp;
    P(0, 1) = sp;
    P(1, 0) = -sp;
    P(1, 1) = cp;
    const Eigen::DiagonalMatrix<double, 2> R_xy(config_.R.x(), config_.R.y());
    const Eigen::Matrix2d R0_xy = P * R_xy * P.transpose();
    const Eigen::Vector2d u_ref0_xy = P * ref_traj[0].vel;
    H_buf_.block<2, 2>(0, 0) += 2.0 * R0_xy;
    g_buf_.segment<2>(0) -= 2.0 * (R0_xy * u_ref0_xy);
    if (!fixed_w) {
      H_buf_(2, 2) += 2.0 * config_.R.z();
      g_buf_(2) -= 2.0 * config_.R.z() * ref_traj[0].yaw_rate;
    }
  }
  for (int k = 1; k < N; ++k) {
    const int col = k * nu;
    H_buf_(col + 0, col + 0) += 2.0 * config_.R.x();
    H_buf_(col + 1, col + 1) += 2.0 * config_.R.y();
    g_buf_(col + 0) -= 2.0 * config_.R.x() * ref_traj[static_cast<size_t>(k)].vel.x();
    g_buf_(col + 1) -= 2.0 * config_.R.y() * ref_traj[static_cast<size_t>(k)].vel.y();
    if (!fixed_w) {
      H_buf_(col + 2, col + 2) += 2.0 * config_.R.z();
      g_buf_(col + 2) -= 2.0 * config_.R.z() * ref_traj[static_cast<size_t>(k)].yaw_rate;
    }
  }

  // 数值正则（避免 Hessian 奇异）
  for (int i = 0; i < nV; ++i) {
    H_buf_(i, i) += config_.eps_regularization;
  }

  // 相邻控制量变化惩罚
  for (int k = 0; k < N; ++k) {
    for (int axis = 0; axis < nu; ++axis) {
      const int col = k * nu + axis;
      const double weight = config_.control_delta_weight[axis];
      H_buf_(col, col) += 2.0 * weight;
      if (k == 0) {
        g_buf_(col) -= 2.0 * weight * previous[axis];
      } else {
        H_buf_(col - nu, col - nu) += 2.0 * weight;
        H_buf_(col, col - nu) -= 2.0 * weight;
        H_buf_(col - nu, col) -= 2.0 * weight;
      }
    }
  }

  // 变量边界（速度约束，map/global 系），并将 k=0 加速度限制直接并入盒约束。
  lb_buf_.resize(nV);
  ub_buf_.resize(nV);
  for (int i = 0; i < N; ++i) {
    const int col = i * nu;
    lb_buf_(col + 0) = config_.vx_min;
    ub_buf_(col + 0) = config_.vx_max;
    lb_buf_(col + 1) = config_.vy_min;
    ub_buf_(col + 1) = config_.vy_max;
    if (!fixed_w) {
      lb_buf_(col + 2) = config_.omega_min;
      ub_buf_(col + 2) = config_.omega_max;
    }
  }
  if (zero_first_translation_) {
    lb_buf_(0) = ub_buf_(0) = 0.0;
    lb_buf_(1) = ub_buf_(1) = 0.0;
  }

  const double a_min[3] = {config_.ax_min, config_.ay_min, config_.alpha_min};
  const double a_max[3] = {config_.ax_max, config_.ay_max, config_.alpha_max};
  if (config_.use_acc_constraints) {
    for (int axis = 0; axis < nu; ++axis) {
      const double lo = a_min[axis] * config_.control_period + previous[axis];
      const double hi = a_max[axis] * config_.control_period + previous[axis];
      lb_buf_(axis) = std::max(lb_buf_(axis), lo);
      ub_buf_(axis) = std::min(ub_buf_(axis), hi);
      if (lb_buf_(axis) > ub_buf_(axis) + 1e-12) {
        last_status_ = static_cast<int>(qpOASES::RET_INIT_FAILED_INFEASIBILITY);
        return false;
      }
      if (lb_buf_(axis) > ub_buf_(axis)) {
        const double mid = 0.5 * (lb_buf_(axis) + ub_buf_(axis));
        lb_buf_(axis) = ub_buf_(axis) = mid;
      }
    }
  }

  // 统计一般线性约束行数：k>=1 加速度 + 按需 Trust-Region + 安全平面 + 死区最小速度
  const int nAcc = config_.use_acc_constraints ? nu * (N - 1) : 0;
  int nTrust = 0;
  int nSafety = 0;
  for (int i = 0; i < n_costs; ++i) {
    const auto & cost = costs[static_cast<size_t>(i)];
    if (cost.gradient.squaredNorm() > 0.0 || !cost.safety_planes.empty()) {
      nTrust += 2;
    }
    nSafety += static_cast<int>(cost.safety_planes.size());
  }
  const int nMinMotion = first_motion_minimum_ > 0.0 ? 1 : 0;
  const int nC = nAcc + nTrust + nSafety + nMinMotion;

  if (nC == 0) {
    A_con_buf_.resize(0, 0);
    lbA_buf_.resize(0);
    ubA_buf_.resize(0);
    return true;
  }

  A_con_buf_.resize(nC, nV);
  A_con_buf_.setZero();
  lbA_buf_.resize(nC);
  ubA_buf_.resize(nC);

  int row = 0;
  if (config_.use_acc_constraints) {
    for (int k = 1; k < N; ++k) {
      for (int axis = 0; axis < nu; ++axis) {
        A_con_buf_(row, k * nu + axis) = 1.0;
        A_con_buf_(row, (k - 1) * nu + axis) = -1.0;
        lbA_buf_(row) = a_min[axis] * dt;
        ubA_buf_(row) = a_max[axis] * dt;
        ++row;
      }
    }
  }

  // 仅对存在局部障碍梯度或活动安全平面的步施加 Trust-Region。
  // 当预测种子已深入未来动态障碍禁区超过默认 Trust Region 时，按该步平面穿透量自适应放宽，
  // 确保硬时空分离平面在 QP 内可行且不被静默放弃。
  for (int i = 0; i < n_costs; ++i) {
    const auto & cost = costs[static_cast<size_t>(i)];
    if (cost.gradient.squaredNorm() == 0.0 && cost.safety_planes.empty()) {
      continue;
    }
    double tr = config_.obstacle_trust_region;
    for (const auto & plane : cost.safety_planes) {
      if (plane.preview_time == 0.0 && plane.origin_offset.squaredNorm() == 0.0) {
        const double violation = plane.offset - plane.normal.dot(cost.position);
        if (violation > 0.0) {
          tr = std::max(tr, std::min(1.0, violation + 0.05));
        }
      }
    }
    for (int j = 0; j <= i; ++j) {
      A_con_buf_(row + 0, j * nu + 0) = dt;
      A_con_buf_(row + 1, j * nu + 1) = dt;
    }
    const double dx = cost.position.x() - x0.x();
    const double dy = cost.position.y() - x0.y();
    lbA_buf_(row + 0) = dx - tr;
    ubA_buf_(row + 0) = dx + tr;
    lbA_buf_(row + 1) = dy - tr;
    ubA_buf_(row + 1) = dy + tr;
    row += 2;
  }

  for (int i = 0; i < n_costs; ++i) {
    for (const auto & plane : costs[static_cast<size_t>(i)].safety_planes) {
      const double nx_p = plane.normal.x();
      const double ny_p = plane.normal.y();
      for (int j = 0; j <= i; ++j) {
        const double scale = (j == i) ? (dt + plane.preview_time) : dt;
        A_con_buf_(row, j * nu + 0) = scale * nx_p;
        A_con_buf_(row, j * nu + 1) = scale * ny_p;
      }
      lbA_buf_(row) = plane.offset - plane.normal.dot(x0.head<2>() + plane.origin_offset);
      ubA_buf_(row) = 1e12;
      ++row;
    }
  }

  if (first_motion_minimum_ > 0.0) {
    A_con_buf_(row, 0) = first_motion_direction_.x();
    A_con_buf_(row, 1) = first_motion_direction_.y();
    lbA_buf_(row) = first_motion_minimum_;
    ubA_buf_(row) = 1e12;
    ++row;
  }

  return true;
}

bool MpcSolver::solve(const State & curr,
  const std::vector<ReferencePoint> & ref_traj, Control & out_u,
  std::vector<State> * out_pred, const CostSampler & sample_cost, const State * observed,
  const EnvelopeSampler & sample_envelope, const CommandModel & command_model,
  const MotionSampler & sample_motion)
{
  RecoveryTimer timer(RecoveryMetric::SOLVE);
  out_u = {};
  if (out_pred) {out_pred->clear();}
  if (!std::isfinite(command_model.phase) || !std::isfinite(command_model.deadzone) ||
    command_model.deadzone < 0 || !std::isfinite(command_model.fixed_wz) ||
    (command_model.fixed_angular_velocity &&
    (command_model.fixed_wz < config_.omega_min || command_model.fixed_wz > config_.omega_max)) ||
    (sample_cost && (!sample_motion || (observed && !sample_envelope))))
  {last_status_ = -4; return false;}
  command_model_ = command_model;
  zero_first_translation_ = false;
  first_motion_minimum_ = 0.0;
  first_motion_direction_.setZero();

  // 参考轨迹的基线障碍代价在死区重试分支中复用，避免重复采样（仅静态基线，preview_t = -1）。
  std::vector<double> reference_cost;
  if (sample_cost && static_cast<int>(ref_traj.size()) >= config_.horizon) {
    reference_cost.assign(static_cast<size_t>(config_.horizon), 0.0);
    for (int i = 0; i < config_.horizon; ++i) {
      CostLinearization sample;
      if (sample_cost(ref_traj[static_cast<size_t>(i)].pos, -1.0, sample) &&
        std::isfinite(sample.cost) && sample.cost >= 0.0)
      {
        reference_cost[static_cast<size_t>(i)] = sample.cost;
      }
    }
  }

  Control accepted;
  std::vector<State> prediction;
  std::vector<CostLinearization> converged_costs;
  const std::vector<double> * ref_cost_ptr = reference_cost.empty() ? nullptr : &reference_cost;
  if (!solveImpl(curr, ref_traj, accepted, &prediction, sample_cost, observed,
      sample_envelope, sample_motion, ref_cost_ptr, nullptr, &converged_costs))
  {
    return false;
  }
  const double speed = std::hypot(accepted.vx, accepted.vy);
  if (speed > 1e-10 && speed < command_model_.deadzone) {
    // 停车和最小可执行速度都在 QP 中求解，并保留全部加速度及轮廓安全约束。
    const Eigen::Vector2d direction(accepted.vx / speed, accepted.vy / speed);
    const Eigen::Vector2d anchor = has_last_u_ ? last_u_global_.head<2>().eval() :
      Eigen::Vector2d(curr.vx, curr.vy);
    const bool zero_reachable = !config_.use_acc_constraints ||
      (anchor.x() + config_.ax_min * config_.control_period <= 0 &&
       anchor.x() + config_.ax_max * config_.control_period >= 0 &&
       anchor.y() + config_.ay_min * config_.control_period <= 0 &&
       anchor.y() + config_.ay_max * config_.control_period >= 0);
    const std::vector<CostLinearization> * seed_ptr =
      converged_costs.empty() ? nullptr : &converged_costs;
    bool stopped = false;
    if (zero_reachable) {
      zero_first_translation_ = true;
      stopped = solveImpl(curr, ref_traj, accepted, &prediction, sample_cost, observed,
        sample_envelope, sample_motion, ref_cost_ptr, seed_ptr);
    }
    if (!stopped) {
      zero_first_translation_ = false;
      first_motion_direction_ = direction;
      first_motion_minimum_ = command_model_.deadzone;
      if (!solveImpl(curr, ref_traj, accepted, &prediction, sample_cost, observed,
        sample_envelope, sample_motion, ref_cost_ptr, seed_ptr)) {return false;}
    }
  }

  out_u = accepted;
  last_u_global_ = Eigen::Vector3d(out_u.vx, out_u.vy, out_u.omega);
  has_last_u_ = true;
  if (out_pred) {*out_pred = std::move(prediction);}
  return true;
}

bool MpcSolver::solveImpl(const State & curr,
  const std::vector<ReferencePoint> & ref_traj,
  Control & out_u, std::vector<State> * out_pred, const CostSampler & sample_cost,
  const State * observed, const EnvelopeSampler & sample_envelope,
  const MotionSampler & sample_motion,
  const std::vector<double> * cached_ref_cost,
  const std::vector<CostLinearization> * seed_costs,
  std::vector<CostLinearization> * out_costs)
{
  out_u = Control{};
  if (out_pred) {out_pred->clear();}
  if (out_costs) {out_costs->clear();}
  if (observed && (!Eigen::Matrix<double, 6, 1>(observed->x, observed->y, observed->yaw,
    observed->vx, observed->vy, observed->omega).allFinite() ||
    (Eigen::Vector2d(curr.x, curr.y) - Eigen::Vector2d(observed->x, observed->y) -
    config_.safety_preview_time * Eigen::Vector2d(observed->vx, observed->vy)).norm() > 1e-8)) {
    last_status_ = -1;
    return false;
  }
  const Eigen::Vector3d previous_command = has_last_u_ ? last_u_global_ :
    Eigen::Vector3d(curr.vx, curr.vy, curr.omega);
  Control best_control;
  std::vector<State> best;
  bool seeded_with_obstacles = false;
  if (seed_costs && !seed_costs->empty() &&
    solveOnce(curr, ref_traj, *seed_costs, best_control, &best))
  {
    seeded_with_obstacles = true;
  } else if (!solveOnce(curr, ref_traj, {}, best_control, &best)) {
    return false;
  }

  if (sample_cost) {
    // The planned corridor can have unavoidable inflation cost on both sides.
    // Penalize excess over its reference cost, otherwise entering a traversable
    // narrow door creates a forward potential barrier and the robot stalls.
    std::vector<double> local_reference_cost;
    const std::vector<double> * reference_cost_ptr = cached_ref_cost;
    if (!reference_cost_ptr || static_cast<int>(reference_cost_ptr->size()) < config_.horizon) {
      local_reference_cost.assign(static_cast<size_t>(config_.horizon), 0.0);
      for (int i = 0; i < config_.horizon; ++i) {
        CostLinearization sample;
        if (sample_cost(ref_traj[static_cast<size_t>(i)].pos, -1.0, sample) &&
          std::isfinite(sample.cost) && sample.cost >= 0.0)
        {
          local_reference_cost[static_cast<size_t>(i)] = sample.cost;
        }
      }
      reference_cost_ptr = &local_reference_cost;
    }
    const auto & reference_cost = *reference_cost_ptr;

    // Accept only decreases of the actual sampled objective, preventing an
    // inaccurate local approximation from increasing obstacle/tracking cost.
    const auto evaluate = [&](const std::vector<State> & prediction,
      std::vector<CostLinearization> & costs, double & objective) {
        objective = 0.0;
        costs.clear();
        costs.reserve(static_cast<size_t>(config_.horizon));
        std::vector<SafetyPlane> motion_planes;
        for (int i = 0; i < config_.horizon; ++i) {
          const auto & state = prediction[static_cast<size_t>(i + 1)];
          const auto & ref = ref_traj[static_cast<size_t>(i)];
          const double preview_t = config_.safety_preview_time + (i + 1) * config_.dt;
          CostLinearization cost;
          cost.position = Eigen::Vector2d(state.x, state.y);
          if (!sample_cost(cost.position, preview_t, cost) || !std::isfinite(cost.cost) ||
            cost.cost < 0.0 || !cost.gradient.allFinite() ||
            !std::isfinite(cost.dynamic_cost) || cost.dynamic_cost < 0.0 ||
            !cost.dynamic_gradient.allFinite()) {return false;}
          cost.position = Eigen::Vector2d(state.x, state.y);
          // 保留动态时空分离平面，并与真实轮廓扫掠平面合并。
          auto dynamic_planes = std::move(cost.safety_planes);
          motion_planes.clear();
          if (!sample_motion(prediction[static_cast<size_t>(i)], state, motion_planes)) {
            return false;
          }
          cost.safety_planes = std::move(motion_planes);
          cost.safety_planes.insert(
            cost.safety_planes.end(), dynamic_planes.begin(), dynamic_planes.end());
          // 仅对静态走廊基线做 excess 扣减，动态目标代价与梯度始终完整保留。
          const double static_excess = cost.cost - reference_cost[static_cast<size_t>(i)];
          const double static_cost = std::max(0.0, static_excess);
          const Eigen::Vector2d static_grad =
            (static_excess > 0.0) ? cost.gradient : Eigen::Vector2d::Zero();
          cost.cost = static_cost + cost.dynamic_cost;
          cost.gradient = static_grad + cost.dynamic_gradient;
          for (const auto & plane : cost.safety_planes) {
            if (!plane.normal.allFinite() || plane.normal.squaredNorm() < 1e-12 ||
              !std::isfinite(plane.offset) || !std::isfinite(plane.preview_time) ||
              !plane.origin_offset.allFinite()) {return false;}
          }
          const Eigen::Vector2d error = cost.position - ref.pos;
          const double ct = std::cos(ref.path_tangent_yaw);
          const double st = std::sin(ref.path_tangent_yaw);
          const double along = ct * error.x() + st * error.y();
          const double cross = -st * error.x() + ct * error.y();
          Eigen::Vector3d actual(state.vx, state.vy, state.omega);
          if (i == 0) {
            const double c = std::cos(command_model_.phase), s = std::sin(command_model_.phase);
            actual.head<2>() = Eigen::Vector2d(c * state.vx - s * state.vy,
              s * state.vx + c * state.vy);
          }
          const Eigen::Vector3d du = actual - Eigen::Vector3d(ref.vel.x(), ref.vel.y(), ref.yaw_rate);
          const auto & prior = prediction[static_cast<size_t>(i)];
          const Eigen::Vector3d delta_u = Eigen::Vector3d(state.vx, state.vy, state.omega) -
            (i == 0 ? previous_command : Eigen::Vector3d(prior.vx, prior.vy, prior.omega));
          const double yaw_err = state.yaw - ref.heading_yaw;
          objective += delta_u.dot(config_.control_delta_weight.asDiagonal() * delta_u);
          objective += config_.q_along * along * along + config_.q_cross * cross * cross +
            config_.Q.z() * yaw_err * yaw_err +
            du.dot(config_.R.asDiagonal() * du) + config_.obstacle_weight * cost.cost * cost.cost;
          costs.push_back(std::move(cost));
        }
        if (observed) {
          std::vector<SafetyPlane> planes;
          const auto & first = prediction[1];
          const Control command{first.vx, first.vy, first.omega};
          if (!sample_envelope(*observed, command, planes)) {return false;}
          for (const auto & plane : planes) {
            if (!plane.normal.allFinite() || !std::isfinite(plane.offset) ||
              !std::isfinite(plane.preview_time) || !plane.origin_offset.allFinite() ||
              plane.normal.squaredNorm() < 1e-12) {return false;}
            costs.front().safety_planes.push_back(plane);
          }
        }
        return std::isfinite(objective);
      };
    const auto safe = [&](const std::vector<State> & prediction,
      const std::vector<CostLinearization> & costs) {
        for (int i = 0; i < config_.horizon; ++i) {
          const auto & state = prediction[static_cast<size_t>(i + 1)];
          const Eigen::Vector2d position(state.x, state.y);
          for (const auto & plane : costs[static_cast<size_t>(i)].safety_planes) {
            const Eigen::Vector2d point = position +
              plane.preview_time * Eigen::Vector2d(state.vx, state.vy) + plane.origin_offset;
            if (plane.normal.dot(point) < plane.offset - 1e-7) {return false;}
          }
        }
        return true;
      };
    std::vector<CostLinearization> costs;
    double best_value;
    if (!evaluate(best, costs, best_value)) {last_status_ = -2; return false;}
    for (int iteration = 0; iteration < config_.obstacle_iterations; ++iteration) {
      Control candidate_control;
      std::vector<State> candidate;
      const bool best_is_safe = safe(best, costs);
      // 基础 QP 已是跟踪/速度目标的最优解；若完整轮廓检查安全且障碍残差为零，
      // 非负障碍代价不可能再改善目标。直接保留已认证解，避免重复求解和轮廓生成。
      if (iteration == 0 && !seeded_with_obstacles && best_is_safe &&
        std::all_of(costs.begin(), costs.end(),
          [](const auto & cost) {return cost.cost == 0.0;})) {break;}
      if (!solveOnce(curr, ref_traj, costs, candidate_control, &candidate)) {
        if (best_is_safe) {last_status_ = 0; break;}
        return false;
      }
      std::vector<CostLinearization> candidate_costs;
      double value;
      if (!evaluate(candidate, candidate_costs, value)) {
        if (best_is_safe) {last_status_ = 0; break;}
        last_status_ = -2;
        return false;
      }
      // Hard clearance takes priority over the soft objective. Never retain
      // an unsafe tracking-only seed merely because making it safe costs more.
      if (best_is_safe && (!safe(candidate, candidate_costs) || value >= best_value)) {break;}
      const bool converged = best_is_safe && (best_value - value <= 1e-4 * (1.0 + best_value));
      best_value = value;
      best = std::move(candidate);
      costs = std::move(candidate_costs);
      best_control = candidate_control;
      if (converged) {break;}
    }
    if (!safe(best, costs)) {last_status_ = -3; return false;}
    if (out_costs) {*out_costs = std::move(costs);}
  }
  out_u = best_control;
  if (out_pred) {*out_pred = std::move(best);}
  return true;
}

bool MpcSolver::solveOnce(const State & curr,
  const std::vector<ReferencePoint> & ref_traj,
  const std::vector<CostLinearization> & costs,
  Control & out_u, std::vector<State> * out_pred)
{
  RecoveryTimer timer(RecoveryMetric::QP);
  out_u = Control{};
  if (out_pred) {out_pred->clear();}
  last_status_ = -1;
  if (!Eigen::Matrix<double, 6, 1>(curr.x, curr.y, curr.yaw,
      curr.vx, curr.vy, curr.omega).allFinite()) {return false;}
  for (const auto & point : ref_traj) {
    if (!point.pos.allFinite() || !point.vel.allFinite() ||
      !std::isfinite(point.heading_yaw) || !std::isfinite(point.path_tangent_yaw) ||
      !std::isfinite(point.yaw_rate)) {return false;}
  }
  const int N = config_.horizon;
  if (N <= 0 || static_cast<int>(ref_traj.size()) < N) {
    return false;
  }

  if (!buildCondensedQP(curr, ref_traj, costs)) {
    return false;
  }

  const int nV = static_cast<int>(g_buf_.size());
  const int nC = static_cast<int>(lbA_buf_.size());

  qpOASES::Options options;
  options.setToMPC();
  options.printLevel = qpOASES::PL_NONE;
  qpOASES::int_t nWSR = static_cast<qpOASES::int_t>(config_.max_working_set_recalculations);

  qpOASES::returnValue ret = qpOASES::RET_QP_NOT_SOLVED;
  x_opt_buf_.resize(static_cast<size_t>(nV));
  qpOASES::returnValue sol_ret = qpOASES::RET_QP_NOT_SOLVED;

  if (nC == 0) {
    qpOASES::QProblemB qp(nV);
    qp.setOptions(options);
    ret = qp.init(H_buf_.data(), g_buf_.data(), lb_buf_.data(), ub_buf_.data(), nWSR);
    if (ret == qpOASES::SUCCESSFUL_RETURN) {
      sol_ret = qp.getPrimalSolution(x_opt_buf_.data());
    }
  } else {
    qpOASES::QProblem qp(nV, nC);
    qp.setOptions(options);
    ret = qp.init(
      H_buf_.data(), g_buf_.data(), A_con_buf_.data(),
      lb_buf_.data(), ub_buf_.data(), lbA_buf_.data(), ubA_buf_.data(), nWSR);
    if (ret == qpOASES::SUCCESSFUL_RETURN) {
      sol_ret = qp.getPrimalSolution(x_opt_buf_.data());
    }
  }

  last_status_ = static_cast<int>(ret);
  if (ret != qpOASES::SUCCESSFUL_RETURN) {
    if (ret == qpOASES::RET_MAX_NWSR_REACHED) {
      std::cout << color_text::RED << "[局部控制求解器] 达到允许的求解迭代次数，尚未找到有效解" << color_text::RESET
                << std::endl;
    } else if (ret == qpOASES::RET_INIT_FAILED_INFEASIBILITY) {
      std::cout << color_text::RED << "[局部控制求解器] 当前约束无法同时满足，未找到可执行速度" << color_text::RESET << std::endl;
    } else {
      std::cout << color_text::RED << "[局部控制求解器] 求解器返回异常，状态码=" << static_cast<int>(ret)
                << color_text::RESET << std::endl;
    }
    return false;
  }

  if (sol_ret != qpOASES::SUCCESSFUL_RETURN ||
    !std::all_of(x_opt_buf_.begin(), x_opt_buf_.end(), [](double value) {return std::isfinite(value);}))
  {return false;}

  const bool fixed_w = command_model_.fixed_angular_velocity;
  const int nu = fixed_w ? 2 : 3;
  const double fixed_wz = command_model_.fixed_wz;

  // 如果需要输出预测轨迹
  if (out_pred) {
    out_pred->clear();
    out_pred->reserve(static_cast<size_t>(N + 1));
    out_pred->push_back(curr);

    State s = curr;
    const double dt = config_.dt;
    for (int i = 0; i < N; ++i) {
      const double ux = x_opt_buf_[static_cast<size_t>(nu * i + 0)];
      const double uy = x_opt_buf_[static_cast<size_t>(nu * i + 1)];
      const double uw = fixed_w ? fixed_wz : x_opt_buf_[static_cast<size_t>(nu * i + 2)];

      s.x += dt * ux;
      s.y += dt * uy;
      s.yaw += dt * uw;
      s.vx = ux;
      s.vy = uy;
      s.omega = uw;
      out_pred->push_back(s);
    }
  }

  // 直接输出全局速度 u0
  out_u.vx = x_opt_buf_[0];
  out_u.vy = x_opt_buf_[1];
  out_u.omega = fixed_w ? fixed_wz : x_opt_buf_[2];

  return true;
}

}  // namespace minco_controller
