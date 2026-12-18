#include "backend/pose_graph.hpp"
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace backend {
void GraphOptions::validate() const
{
  for (const auto value : {lag, distance, angle, interval, odom_position_std,
    odom_rotation_std, huber, innovation_limit})
  {
    if (!std::isfinite(value) || value <= 0) {
      throw std::invalid_argument("Graph settings must be positive and finite");
    }
  }
  if (lag <= interval) {throw std::invalid_argument("Graph lag must exceed keyframe interval");}
}

// Both Small GICP and Pose3 use right perturbations [rotation, translation].
// Work in normalized coordinates. Use curvature only for relative confidence:
// repeated points must not make a whole scan arbitrarily precise.
Matrix6 scanCovariance(const Matrix6 & hessian, double rmse, double inliers, bool four_dof)
{
  if (!hessian.allFinite() || !std::isfinite(rmse) || rmse < 0 ||
    !std::isfinite(inliers) || inliers <= 0 || inliers > 1)
  {
    throw std::invalid_argument("Invalid scan statistics");
  }
  const double pos = std::clamp(rmse / std::sqrt(inliers), 0.04, 0.60);
  const double rot = std::clamp(pos / 4.0, 0.015, 0.15);
  Matrix6 scale = Matrix6::Identity();
  scale.topLeftCorner<3, 3>() *= rot;
  scale.bottomRightCorner<3, 3>() *= pos;
  const Matrix6 h = scale * (0.5 * (hessian + hessian.transpose())) * scale;
  Eigen::SelfAdjointEigenSolver<Matrix6> eig(h);
  if (eig.info() != Eigen::Success || eig.eigenvalues().maxCoeff() <= 0) {
    throw std::invalid_argument("No usable registration curvature");
  }
  const double reference = eig.eigenvalues().maxCoeff() * 0.05;
  const auto inflation = eig.eigenvalues().unaryExpr([reference](double v) {
      return reference / std::clamp(v, 0.01 * reference, reference);
    });
  Matrix6 cov = scale * eig.eigenvectors() * inflation.asDiagonal() *
    eig.eigenvectors().transpose() * scale;
  if (four_dof) {
    // Roll and pitch were projected away by the matcher, not observed.
    cov.topRows<2>().setZero();
    cov.leftCols<2>().setZero();
    cov.topLeftCorner<2, 2>() = 1e6 * Eigen::Matrix2d::Identity();
  }
  return cov;
}
}  // namespace backend
