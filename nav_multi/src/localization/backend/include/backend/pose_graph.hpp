#pragma once
#include <Eigen/Geometry>
#include <cstdint>
#include <memory>
#include <optional>

namespace backend {
using Pose = Eigen::Isometry3d;
using Matrix6 = Eigen::Matrix<double, 6, 6>;

struct GraphOptions {
  double lag = 15.0;
  double distance = 0.2;
  double angle = 0.08726646259971647;
  double interval = 0.5;
  double odom_position_std = 0.05;
  double odom_rotation_std = 0.025;
  double huber = 2.5;
  double innovation_limit = 30.0;
  bool four_dof = true;
  void validate() const;
};

// All poses describe the body at the same sensor timestamp. The graph never
// modifies the local odometer; only map_T_odom leaves the backend.
class PoseGraph {
public:
  explicit PoseGraph(GraphOptions options);
  ~PoseGraph();
  PoseGraph(const PoseGraph &) = delete;
  PoseGraph & operator=(const PoseGraph &) = delete;
  void clear();
  void anchor(int64_t stamp, const Pose & odom, const Pose & map);
  bool due(int64_t stamp, const Pose & odom) const;
  bool scan(int64_t stamp, const Pose & odom, const Pose & map,
            const Matrix6 & hessian, double rmse, double inliers);
  bool antenna(int64_t stamp, const Eigen::Vector3d & in_odom, const Eigen::Vector3d & in_map,
               double sigma_xy, double sigma_z, bool use_z);
  Pose transform() const;
  std::size_t size() const;
  std::optional<Pose> estimate(int64_t stamp) const;
private:
  struct Impl;
  GraphOptions options_;
  std::unique_ptr<Impl> impl_;
};

Matrix6 scanCovariance(const Matrix6 & hessian, double rmse, double inliers, bool four_dof);
}  // namespace backend
