#include "backend/localization_node.hpp"
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <chrono>
#include <omp.h>

namespace backend {
namespace
{

constexpr double kPi = 3.14159265358979323846;

[[maybe_unused]] double deg2rad(const double degrees) {return degrees * kPi / 180.0;}
[[maybe_unused]] double rad2deg(const double radians) {return radians * 180.0 / kPi;}

[[maybe_unused]] bool finiteTransform(const Eigen::Isometry3d & transform)
{
  return transform.matrix().allFinite() &&
         transform.matrix().row(3).isApprox(Eigen::RowVector4d(0.0, 0.0, 0.0, 1.0), 1e-9);
}

}  // namespace

void LocalizationNode::declareAndLoadParameters()
{
  const auto type = declare_parameter<std::string>("backend.type", "gtsam");
  if (type != "gtsam" && type != "simple") {
    throw std::invalid_argument("backend.type must be gtsam or simple");
  }
  params_.use_graph = type == "gtsam";
  auto & graph = params_.graph;
  graph.lag = declare_parameter("backend.fixed_lag_seconds", 15.0);
  graph.distance = declare_parameter("backend.keyframe.distance", 0.2);
  graph.angle = deg2rad(declare_parameter("backend.keyframe.rotation_deg", 5.0));
  graph.interval = declare_parameter("backend.keyframe.max_interval", 0.5);
  graph.odom_position_std = declare_parameter("backend.odom_position_std", 0.05);
  graph.odom_rotation_std = declare_parameter("backend.odom_rotation_std", 0.025);
  graph.huber = declare_parameter("backend.huber", 2.5);
  graph.innovation_limit = declare_parameter("backend.innovation_limit", 30.0);
  declare_parameter("num_threads", 0);
  declare_parameter("num_neighbors", 20);
  declare_parameter("accumulation_frames", 1);
  declare_parameter("min_source_points", 100);
  declare_parameter("min_target_points", 500);
  declare_parameter("coarse_max_iterations", 20);
  declare_parameter("fine_max_iterations", 15);
  declare_parameter("final_refine_iterations", 3);
  declare_parameter("coarse_every_n", 10);
  declare_parameter("yaw_search_top_k", 3);
  declare_parameter("yaw_search_max_iterations", 8);
  declare_parameter("max_raw_source_points", 0);

  declare_parameter("map_coarse_leaf_size", 0.50);
  declare_parameter("map_fine_leaf_size", 0.20);
  declare_parameter("source_coarse_leaf_size", 0.50);
  declare_parameter("source_fine_leaf_size", 0.20);
  declare_parameter("coarse_max_correspondence_distance", 2.0);
  declare_parameter("fine_max_correspondence_distance", 0.50);
  declare_parameter("rotation_epsilon_deg", 0.05);
  declare_parameter("translation_epsilon", 5e-4);
  declare_parameter("robust_kernel_width", 1.0);
  declare_parameter("min_scan_range", 0.50);
  declare_parameter("max_scan_range", 50.0);
  declare_parameter("scan_min_z", -2.0);
  declare_parameter("scan_max_z", 3.0);
  declare_parameter("map_min_z", -2.0);
  declare_parameter("map_max_z", 3.0);
  declare_parameter("local_map_radius", 25.0);
  declare_parameter("local_map_z_half_extent", 5.0);
  declare_parameter("local_map_recenter_distance", 5.0);
  declare_parameter("min_inlier_ratio", 0.25);
  declare_parameter("max_fitness_rmse", 0.30);
  declare_parameter("max_tracking_translation_correction", 2.0);
  declare_parameter("max_tracking_rotation_correction_deg", 30.0);
  declare_parameter("max_initial_translation_correction", 10.0);
  declare_parameter("max_initial_rotation_correction_deg", 180.0);
  declare_parameter("max_hessian_condition", 0.0);
  declare_parameter("yaw_search_range_deg", 30.0);
  declare_parameter("yaw_search_step_deg", 10.0);
  declare_parameter("localization_frequency", 5.0);
  declare_parameter("publish_frequency", 30.0);
  declare_parameter("tf_timeout", 0.10);

  declare_parameter("use_4dof", true);
  declare_parameter("require_convergence", false);
  params_.prior_std = declare_parameter("tracking_prior_std", 0.10);
  params_.uwb_enabled = declare_parameter("uwb.enabled", false);
  params_.auto_seed = declare_parameter("uwb.initialize", true);
  params_.min_baseline = declare_parameter("uwb.min_baseline", 3.0);
  params_.seed_height = declare_parameter("uwb.initial_body_z", 0.0);
  params_.seed_timeout = declare_parameter("uwb.seed_timeout", 2.5);
  params_.uwb_topic = declare_parameter<std::string>("uwb.topic", "/uwb_pose");
  params_.uwb_frame = declare_parameter<std::string>("uwb.frame", "uwb");
  params_.use_z = declare_parameter("uwb.use_z", false);
  params_.offset = declare_parameter("uwb.time_offset_seconds", 0.0);
  params_.max_age = declare_parameter("uwb.max_age", 0.25);
  params_.sigma_xy = declare_parameter("uwb.position_std_xy", 0.15);
  params_.sigma_z = declare_parameter("uwb.position_std_z", 0.30);
  params_.gate = declare_parameter("uwb.max_residual_m", 0.75);
  params_.rate = declare_parameter("uwb.effective_rate_hz", 1.0);
  for (int i = 0; i < 3; ++i) {
    const std::string axis(1, "xyz"[i]);
    params_.antenna[i] = declare_parameter("uwb.antenna_position_body." + axis, 0.0);
    params_.map_T_uwb.translation()[i] = declare_parameter("uwb.zero_pose." + axis, 0.0);
  }
  const double yaw = declare_parameter("uwb.zero_pose.yaw_deg", 0.0);
  params_.map_T_uwb.linear() =
    Eigen::AngleAxisd(deg2rad(yaw), Eigen::Vector3d::UnitZ()).toRotationMatrix();
  for (const double value : {params_.prior_std, params_.max_age, params_.sigma_xy,
    params_.sigma_z, params_.gate, params_.min_baseline, params_.seed_timeout})
  {
    if (!std::isfinite(value) || value <= 0) {
      throw std::invalid_argument("Factor limits and standard deviations must be positive");
    }
  }
  if (!std::isfinite(params_.seed_height) || !finiteTransform(params_.map_T_uwb) || !params_.antenna.allFinite() ||
    !std::isfinite(params_.rate) || params_.rate < 0 || !std::isfinite(params_.offset) ||
    std::abs(params_.offset) > 60 || params_.uwb_frame.empty())
  {
    throw std::invalid_argument("Invalid UWB timing or extrinsics");
  }
  declare_parameter("publish_aligned_cloud", false);
  declare_parameter("enable_tf_modify", true);
  declare_parameter("auto_initial_pose", false);
  declare_parameter("map_frame", "map");
  declare_parameter("odom_frame", "odom");
  declare_parameter("base_link_frame", "base_link");
  declare_parameter("pcd_file", "");
  declare_parameter("cloud_registered_topic", "cloud_registered");
  declare_parameter("localization_pose_topic", "localization_pose");
  declare_parameter("aligned_cloud_topic", "gicp_aligned_cloud");
  declare_parameter("modify_shared_memory_key", "direction");
  declare_parameter("X", 0.0);
  declare_parameter("Y", 0.0);
  declare_parameter("Rotation", 0.0);

  // Backward-compatible aliases from the original package.
  declare_parameter("global_leaf_size", -1.0);
  declare_parameter("registered_leaf_size", -1.0);
  declare_parameter("max_dist_sq", -1.0);

  get_parameter("num_threads", params_.num_threads);
  get_parameter("num_neighbors", params_.num_neighbors);
  get_parameter("accumulation_frames", params_.accumulation_frames);
  get_parameter("min_source_points", params_.min_source_points);
  get_parameter("min_target_points", params_.min_target_points);
  get_parameter("coarse_max_iterations", params_.coarse_max_iterations);
  get_parameter("fine_max_iterations", params_.fine_max_iterations);
  get_parameter("final_refine_iterations", params_.final_refine_iterations);
  get_parameter("coarse_every_n", params_.coarse_every_n);
  get_parameter("yaw_search_top_k", params_.yaw_search_top_k);
  get_parameter("yaw_search_max_iterations", params_.yaw_search_max_iterations);
  get_parameter("max_raw_source_points", params_.max_raw_source_points);
  get_parameter("map_coarse_leaf_size", params_.map_coarse_leaf_size);
  get_parameter("map_fine_leaf_size", params_.map_fine_leaf_size);
  get_parameter("source_coarse_leaf_size", params_.source_coarse_leaf_size);
  get_parameter("source_fine_leaf_size", params_.source_fine_leaf_size);
  get_parameter("coarse_max_correspondence_distance", params_.coarse_max_correspondence_distance);
  get_parameter("fine_max_correspondence_distance", params_.fine_max_correspondence_distance);
  get_parameter("rotation_epsilon_deg", params_.rotation_epsilon_deg);
  get_parameter("translation_epsilon", params_.translation_epsilon);
  get_parameter("robust_kernel_width", params_.robust_kernel_width);
  get_parameter("min_scan_range", params_.min_scan_range);
  get_parameter("max_scan_range", params_.max_scan_range);
  get_parameter("scan_min_z", params_.scan_min_z);
  get_parameter("scan_max_z", params_.scan_max_z);
  get_parameter("map_min_z", params_.map_min_z);
  get_parameter("map_max_z", params_.map_max_z);
  get_parameter("local_map_radius", params_.local_map_radius);
  get_parameter("local_map_z_half_extent", params_.local_map_z_half_extent);
  get_parameter("local_map_recenter_distance", params_.local_map_recenter_distance);
  get_parameter("min_inlier_ratio", params_.min_inlier_ratio);
  get_parameter("max_fitness_rmse", params_.max_fitness_rmse);
  get_parameter("max_tracking_translation_correction", params_.max_tracking_translation_correction);
  get_parameter(
    "max_tracking_rotation_correction_deg",
    params_.max_tracking_rotation_correction_deg);
  get_parameter("max_initial_translation_correction", params_.max_initial_translation_correction);
  get_parameter("max_initial_rotation_correction_deg", params_.max_initial_rotation_correction_deg);
  get_parameter("max_hessian_condition", params_.max_hessian_condition);
  get_parameter("yaw_search_range_deg", params_.yaw_search_range_deg);
  get_parameter("yaw_search_step_deg", params_.yaw_search_step_deg);
  get_parameter("localization_frequency", params_.localization_frequency);
  get_parameter("publish_frequency", params_.publish_frequency);
  get_parameter("tf_timeout", params_.tf_timeout);
  get_parameter("use_4dof", params_.use_4dof);
  get_parameter("require_convergence", params_.require_convergence);

  get_parameter("publish_aligned_cloud", params_.publish_aligned_cloud);
  get_parameter("enable_tf_modify", params_.enable_tf_modify);
  get_parameter("auto_initial_pose", params_.auto_initial_pose);
  get_parameter("map_frame", params_.map_frame);
  get_parameter("odom_frame", params_.odom_frame);
  get_parameter("base_link_frame", params_.base_link_frame);
  get_parameter("pcd_file", params_.pcd_file);
  get_parameter("cloud_registered_topic", params_.cloud_registered_topic);
  get_parameter("localization_pose_topic", params_.localization_pose_topic);
  get_parameter("aligned_cloud_topic", params_.aligned_cloud_topic);
  get_parameter("modify_shared_memory_key", params_.modify_shared_memory_key);
  get_parameter("X", params_.initial_tf_modify[0]);
  get_parameter("Y", params_.initial_tf_modify[1]);
  get_parameter("Rotation", params_.initial_tf_modify[2]);

  double legacy_value = -1.0;
  get_parameter("global_leaf_size", legacy_value);
  if (legacy_value > 0.0) {
    params_.map_fine_leaf_size = legacy_value;
    RCLCPP_WARN(get_logger(), "'global_leaf_size' is deprecated; use 'map_fine_leaf_size'");
  }
  get_parameter("registered_leaf_size", legacy_value);
  if (legacy_value > 0.0) {
    params_.source_fine_leaf_size = legacy_value;
    RCLCPP_WARN(get_logger(), "'registered_leaf_size' is deprecated; use 'source_fine_leaf_size'");
  }
  get_parameter("max_dist_sq", legacy_value);
  if (legacy_value > 0.0) {
    params_.fine_max_correspondence_distance = std::sqrt(legacy_value);
    RCLCPP_WARN(
      get_logger(),
      "'max_dist_sq' is deprecated; use 'fine_max_correspondence_distance'");
  }
  if (params_.num_threads <= 0) {
    params_.num_threads = std::max(1, omp_get_max_threads());
  }
}

void LocalizationNode::validateParameters()
{
  params_.num_threads = std::max(1, params_.num_threads);
  params_.num_neighbors = std::max(5, params_.num_neighbors);
  params_.accumulation_frames = std::clamp(params_.accumulation_frames, 1, 20);
  params_.min_source_points = std::max(20, params_.min_source_points);
  params_.min_target_points = std::max(20, params_.min_target_points);
  params_.coarse_max_iterations = std::max(1, params_.coarse_max_iterations);
  params_.fine_max_iterations = std::max(1, params_.fine_max_iterations);
  params_.final_refine_iterations = std::max(0, params_.final_refine_iterations);
  params_.coarse_every_n = std::max(1, params_.coarse_every_n);
  params_.yaw_search_top_k = std::max(1, params_.yaw_search_top_k);
  params_.yaw_search_max_iterations = std::max(1, params_.yaw_search_max_iterations);

  const auto require_positive = [](const double value, const char * name) {
      if (!(value > 0.0) || !std::isfinite(value)) {
        throw std::invalid_argument(std::string(name) + " must be finite and > 0");
      }
    };
  require_positive(params_.map_coarse_leaf_size, "map_coarse_leaf_size");
  require_positive(params_.map_fine_leaf_size, "map_fine_leaf_size");
  require_positive(params_.source_coarse_leaf_size, "source_coarse_leaf_size");
  require_positive(params_.source_fine_leaf_size, "source_fine_leaf_size");
  require_positive(
    params_.coarse_max_correspondence_distance,
    "coarse_max_correspondence_distance");
  require_positive(params_.fine_max_correspondence_distance, "fine_max_correspondence_distance");
  require_positive(params_.rotation_epsilon_deg, "rotation_epsilon_deg");
  require_positive(params_.translation_epsilon, "translation_epsilon");
  require_positive(params_.robust_kernel_width, "robust_kernel_width");
  require_positive(params_.max_fitness_rmse, "max_fitness_rmse");
  require_positive(params_.localization_frequency, "localization_frequency");
  require_positive(params_.publish_frequency, "publish_frequency");

  if (params_.map_coarse_leaf_size < params_.map_fine_leaf_size) {
    RCLCPP_WARN(get_logger(), "map coarse leaf < fine leaf; swapping them");
    std::swap(params_.map_coarse_leaf_size, params_.map_fine_leaf_size);
  }
  if (params_.source_coarse_leaf_size < params_.source_fine_leaf_size) {
    RCLCPP_WARN(get_logger(), "source coarse leaf < fine leaf; swapping them");
    std::swap(params_.source_coarse_leaf_size, params_.source_fine_leaf_size);
  }
  if (params_.scan_min_z >= params_.scan_max_z || params_.map_min_z >= params_.map_max_z) {
    throw std::invalid_argument("minimum z filter must be smaller than maximum z filter");
  }
  if (params_.min_scan_range < 0.0 || params_.max_scan_range <= params_.min_scan_range) {
    throw std::invalid_argument("scan range limits are invalid");
  }
  if (params_.min_inlier_ratio <= 0.0 || params_.min_inlier_ratio > 1.0) {
    throw std::invalid_argument("min_inlier_ratio must be in (0, 1]");
  }
  if (params_.local_map_radius > 0.0 &&
    (params_.local_map_z_half_extent <= 0.0 || params_.local_map_recenter_distance <= 0.0))
  {
    throw std::invalid_argument("enabled local map requires positive z extent and recenter distance");
  }
  if (params_.uwb_enabled && params_.auto_seed &&
    (!std::isfinite(params_.yaw_search_step_deg) || params_.yaw_search_step_deg < 1.0 ||
    params_.yaw_search_step_deg > 90.0))
  {
    throw std::invalid_argument("UWB bootstrap needs a yaw search step in [1, 90] degrees");
  }
  if (params_.yaw_search_range_deg < 0.0 || params_.yaw_search_range_deg > 180.0) {
    throw std::invalid_argument("yaw_search_range_deg must be in [0, 180]");
  }
  if (params_.pcd_file.empty()) {
    throw std::invalid_argument("pcd_file is empty");
  }
  if (params_.enable_tf_modify && params_.modify_shared_memory_key.empty()) {
    throw std::invalid_argument("modify_shared_memory_key is empty");
  }
  for (const double value : params_.initial_tf_modify) {
    if (!std::isfinite(value)) {
      throw std::invalid_argument("X, Y and Rotation must be finite");
    }
  }
}

}  // namespace backend
