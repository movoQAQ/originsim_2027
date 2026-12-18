#pragma once
#include <Eigen/Geometry>
#include <small_gicp/ann/kdtree_omp.hpp>
#include <small_gicp/pcl/pcl_point.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <atomic>
#include <string>

namespace small_gicp_localization
{
class Registration
{
public:
  using InputCloud = pcl::PointCloud<pcl::PointXYZI>;
  using CovCloud = pcl::PointCloud<pcl::PointCovariance>;
  using CovTree = small_gicp::KdTree<CovCloud>;

  struct RegistrationOptions
  {
    int num_threads{4};
    int num_neighbors{20};
    int accumulation_frames{1};
    int min_source_points{100};
    int min_target_points{500};
    int coarse_max_iterations{20};
    int fine_max_iterations{15};
    int final_refine_iterations{3};
    int coarse_every_n{10};
    int yaw_search_top_k{3};
    int yaw_search_max_iterations{8};
    int max_raw_source_points{0};

    double map_coarse_leaf_size{0.50};
    double map_fine_leaf_size{0.20};
    double source_coarse_leaf_size{0.50};
    double source_fine_leaf_size{0.20};
    double coarse_max_correspondence_distance{2.0};
    double fine_max_correspondence_distance{0.50};
    double rotation_epsilon_deg{0.05};
    double translation_epsilon{5e-4};
    double robust_kernel_width{1.0};
    double min_scan_range{0.50};
    double max_scan_range{50.0};
    double scan_min_z{-2.0};
    double scan_max_z{3.0};
    double map_min_z{-2.0};
    double map_max_z{3.0};
    double local_map_radius{25.0};
    double local_map_z_half_extent{5.0};
    double local_map_recenter_distance{5.0};
    double min_inlier_ratio{0.25};
    double max_fitness_rmse{0.30};
    double max_tracking_translation_correction{2.0};
    double max_tracking_rotation_correction_deg{30.0};
    double max_initial_translation_correction{10.0};
    double max_initial_rotation_correction_deg{180.0};
    double max_hessian_condition{0.0};
    double yaw_search_range_deg{30.0};
    double yaw_search_step_deg{10.0};
    bool use_4dof{true};
    bool require_convergence{false};
  };

  struct MapLevel
  {
    double leaf_size{0.0};
    std::shared_ptr<CovCloud> full_cloud;
    std::shared_ptr<CovTree> full_tree;
    std::shared_ptr<CovCloud> active_cloud;
    std::shared_ptr<CovTree> active_tree;
  };

  struct MatchQuality
  {
    bool valid{false};
    double rmse{std::numeric_limits<double>::infinity()};
    double inlier_ratio{0.0};
    std::size_t num_inliers{0};
  };

  struct StageResult
  {
    Eigen::Isometry3d transform{Eigen::Isometry3d::Identity()};
    Eigen::Matrix<double, 6, 6> hessian{Eigen::Matrix<double, 6, 6>::Zero()};
    bool finite{false};
    bool converged{false};
    std::size_t iterations{0};
  };

  RegistrationOptions options_;
  MapLevel coarse_map_;
  MapLevel fine_map_;
  Eigen::Vector3d local_map_center_{Eigen::Vector3d::Zero()};
  bool local_map_valid_{false};
  std::atomic<bool> map_ready_{false};

  bool loadPcdFile(const std::string & pcd_file);
  bool buildMapLevel(const InputCloud & input, double leaf_size, MapLevel & output);
  bool updateLocalMaps(const Eigen::Vector3d & center);
  bool cropMapLevel(MapLevel & level, const Eigen::Vector3d & center);

  std::shared_ptr<CovCloud> preprocessSource(const InputCloud & cloud, double leaf_size) const;

  StageResult runRegistration(
    const MapLevel & target, const std::shared_ptr<CovCloud> & source,
    const Eigen::Isometry3d & initial_guess, double max_correspondence_distance,
    int max_iterations) const;
  StageResult runCoarseRegistration(
    const std::shared_ptr<CovCloud> & source, const Eigen::Isometry3d & initial_guess,
    bool enable_yaw_search, bool full_circle, const Eigen::Vector3d & pivot,
    const Eigen::Vector3d & antenna_delta) const;
  MatchQuality evaluateAlignment(
    const MapLevel & target, const std::shared_ptr<CovCloud> & source,
    const Eigen::Isometry3d & transform, double max_correspondence_distance) const;
  Eigen::Isometry3d projectTo4DoF(const Eigen::Isometry3d & pose) const;
  double hessianCondition(const Eigen::Matrix<double, 6, 6> & hessian) const;
  bool passesQualityGates(
    const MatchQuality & quality, const StageResult & result,
    const Eigen::Isometry3d & initial_guess, bool was_tracking,
    std::string & rejection_reason) const;

};
}  // namespace small_gicp_localization
