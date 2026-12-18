#include <small_gicp_localization/registration.hpp>
#include <pcl/console/print.h>
#include <Eigen/Eigenvalues>
#include <pcl/io/pcd_io.h>
#include <small_gicp/factors/gicp_factor.hpp>
#include <small_gicp/factors/robust_kernel.hpp>
#include <small_gicp/pcl/pcl_point_traits.hpp>
#include <small_gicp/registration/reduction_omp.hpp>
#include <small_gicp/registration/registration.hpp>
#include <small_gicp/util/downsampling_omp.hpp>
#include <small_gicp/util/normal_estimation_omp.hpp>
#include <omp.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <functional>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace small_gicp_localization
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

double deg2rad(const double degrees) {return degrees * kPi / 180.0;}
double rad2deg(const double radians) {return radians * 180.0 / kPi;}

bool finiteTransform(const Eigen::Isometry3d & transform)
{
  return transform.matrix().allFinite() &&
         transform.matrix().row(3).isApprox(Eigen::RowVector4d(0.0, 0.0, 0.0, 1.0), 1e-9);
}

}  // namespace

bool Registration::loadPcdFile(const std::string & pcd_file)
{
  const auto begin = std::chrono::steady_clock::now();
  InputCloud raw;
  if (pcl::io::loadPCDFile<pcl::PointXYZI>(pcd_file, raw) < 0) {
    PCL_ERROR("Failed to read PCD: %s\n", pcd_file.c_str());
    return false;
  }
  InputCloud filtered;
  filtered.reserve(raw.size());
  for (const auto & point : raw) {
    if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z) &&
      point.z >= options_.map_min_z && point.z <= options_.map_max_z)
    {
      filtered.push_back(point);
    }
  }
  if (filtered.size() < static_cast<std::size_t>(options_.min_target_points)) {
    PCL_ERROR("Map has too few valid points after filtering: %zu\n",
      filtered.size());
    return false;
  }
  if (!buildMapLevel(filtered, options_.map_fine_leaf_size, fine_map_)) {
    return false;
  }
  if (std::abs(options_.map_coarse_leaf_size - options_.map_fine_leaf_size) < 1e-9) {
    coarse_map_ = fine_map_;
  } else if (!buildMapLevel(filtered, options_.map_coarse_leaf_size, coarse_map_)) {
    return false;
  }
  map_ready_.store(true);
  const auto elapsed = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - begin).count();
  PCL_INFO("Map preprocessing: raw=%zu, filtered=%zu, coarse=%zu, fine=%zu, %.1f ms\n",
    raw.size(), filtered.size(), coarse_map_.full_cloud->size(),
    fine_map_.full_cloud->size(), elapsed);
  return true;
}

bool Registration::buildMapLevel(
  const InputCloud & input, const double leaf_size, MapLevel & output)
{
  output.leaf_size = leaf_size;
  output.full_cloud = small_gicp::voxelgrid_sampling_omp<InputCloud, CovCloud>(
    input, leaf_size, options_.num_threads);
  if (!output.full_cloud ||
    output.full_cloud->size() < static_cast<std::size_t>(options_.min_target_points))
  {
    PCL_ERROR("Map level %.3f m has too few points\n", leaf_size);
    return false;
  }
  output.full_tree = std::make_shared<CovTree>(
    output.full_cloud, small_gicp::KdTreeBuilderOMP(options_.num_threads));
  // Essential GICP fix: the original node never estimated target covariances.
  small_gicp::estimate_covariances_omp(
    *output.full_cloud, *output.full_tree, options_.num_neighbors, options_.num_threads);
  output.active_cloud = output.full_cloud;
  output.active_tree = output.full_tree;
  return true;
}

bool Registration::cropMapLevel(MapLevel & level, const Eigen::Vector3d & center)
{
  if (options_.local_map_radius <= 0.0) {
    level.active_cloud = level.full_cloud;
    level.active_tree = level.full_tree;
    return true;
  }
  const double radius_sq = options_.local_map_radius * options_.local_map_radius;
  auto local_cloud = std::make_shared<CovCloud>();
  local_cloud->reserve(std::min<std::size_t>(level.full_cloud->size(), 50000));
  for (const auto & point : *level.full_cloud) {
    const double dx = static_cast<double>(point.x) - center.x();
    const double dy = static_cast<double>(point.y) - center.y();
    const double dz = static_cast<double>(point.z) - center.z();
    if (dx * dx + dy * dy <= radius_sq && std::abs(dz) <= options_.local_map_z_half_extent) {
      local_cloud->push_back(point);
    }
  }
  if (local_cloud->size() < static_cast<std::size_t>(options_.min_target_points)) {
    PCL_WARN("Local map at (%.2f, %.2f, %.2f) is too small (%zu); using full map\n",
      center.x(), center.y(), center.z(), local_cloud->size());
    level.active_cloud = level.full_cloud;
    level.active_tree = level.full_tree;
    return true;
  }
  level.active_cloud = local_cloud;
  level.active_tree = std::make_shared<CovTree>(
    local_cloud, small_gicp::KdTreeBuilderOMP(options_.num_threads));
  return true;
}

bool Registration::updateLocalMaps(const Eigen::Vector3d & center)
{
  if (options_.local_map_radius <= 0.0) {
    coarse_map_.active_cloud = coarse_map_.full_cloud;
    coarse_map_.active_tree = coarse_map_.full_tree;
    fine_map_.active_cloud = fine_map_.full_cloud;
    fine_map_.active_tree = fine_map_.full_tree;
    local_map_valid_ = true;
    local_map_center_ = center;
    return true;
  }
  const Eigen::Vector2d shift = (center - local_map_center_).head<2>();
  if (local_map_valid_ && shift.norm() < options_.local_map_recenter_distance) {
    return true;
  }
  const auto begin = std::chrono::steady_clock::now();
  if (!cropMapLevel(coarse_map_, center)) {
    return false;
  }
  if (fine_map_.full_cloud == coarse_map_.full_cloud) {
    fine_map_.active_cloud = coarse_map_.active_cloud;
    fine_map_.active_tree = coarse_map_.active_tree;
  } else if (!cropMapLevel(fine_map_, center)) {
    return false;
  }
  local_map_center_ = center;
  local_map_valid_ = true;
  const auto elapsed = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - begin).count();
  PCL_INFO("Local map: coarse=%zu, fine=%zu, center=(%.2f, %.2f), %.1f ms\n",
    coarse_map_.active_cloud->size(), fine_map_.active_cloud->size(), center.x(),
    center.y(), elapsed);
  return true;
}

Registration::CovCloud::Ptr Registration::preprocessSource(
  const InputCloud & cloud, const double leaf_size) const
{
  auto downsampled = small_gicp::voxelgrid_sampling_omp<InputCloud, CovCloud>(
    cloud, leaf_size, options_.num_threads);
  if (!downsampled || downsampled->size() < static_cast<std::size_t>(options_.min_source_points)) {
    return nullptr;
  }
  // Reuse an OMP-built tree instead of creating a single-threaded temporary tree.
  auto source_tree = std::make_shared<CovTree>(
    downsampled, small_gicp::KdTreeBuilderOMP(options_.num_threads));
  small_gicp::estimate_covariances_omp(
    *downsampled, *source_tree, options_.num_neighbors, options_.num_threads);
  return downsampled;
}

Registration::StageResult Registration::runRegistration(
  const MapLevel & target, const CovCloud::Ptr & source,
  const Eigen::Isometry3d & initial_guess, const double max_correspondence_distance,
  const int max_iterations) const
{
  StageResult output;
  output.transform = initial_guess;
  if (!target.active_cloud || !target.active_tree || !source ||
    source->size() < static_cast<std::size_t>(options_.min_source_points))
  {
    return output;
  }
  using RobustGicpFactor =
    small_gicp::RobustFactor<small_gicp::Cauchy, small_gicp::GICPFactor>;
  small_gicp::Registration<RobustGicpFactor, small_gicp::ParallelReductionOMP> registration;
  registration.reduction.num_threads = options_.num_threads;
  registration.rejector.max_dist_sq = max_correspondence_distance * max_correspondence_distance;
  registration.criteria.rotation_eps = deg2rad(options_.rotation_epsilon_deg);
  registration.criteria.translation_eps = options_.translation_epsilon;
  registration.optimizer.max_iterations = std::max(1, max_iterations);
  registration.point_factor.robust_kernel.c = options_.robust_kernel_width;

  const auto result = registration.align(
    *target.active_cloud, *source, *target.active_tree, initial_guess);
  output.transform = result.T_target_source;
  output.hessian = result.H;
  output.finite = finiteTransform(output.transform) && output.hessian.allFinite();
  output.converged = result.converged;
  output.iterations = result.iterations + 1;
  return output;
}

Registration::MatchQuality Registration::evaluateAlignment(
  const MapLevel & target, const CovCloud::Ptr & source,
  const Eigen::Isometry3d & transform, const double max_correspondence_distance) const
{
  MatchQuality quality;
  if (!target.active_tree || !source || source->empty() || !finiteTransform(transform)) {
    return quality;
  }
  const double max_distance_sq = max_correspondence_distance * max_correspondence_distance;
  double sum_squared_distance = 0.0;
  std::int64_t inliers = 0;
#pragma omp parallel for num_threads(options_.num_threads) schedule(guided, 32) \
  reduction(+ : sum_squared_distance, inliers)
  for (std::int64_t i = 0; i < static_cast<std::int64_t>(source->size()); ++i) {
    const Eigen::Vector4d query = transform * small_gicp::traits::point(*source, i);
    std::size_t index = 0;
    double squared_distance = std::numeric_limits<double>::infinity();
    if (target.active_tree->nearest_neighbor_search(query, &index, &squared_distance) > 0 &&
      squared_distance <= max_distance_sq)
    {
      sum_squared_distance += squared_distance;
      ++inliers;
    }
  }
  if (inliers <= 0) {
    return quality;
  }
  quality.valid = true;
  quality.num_inliers = static_cast<std::size_t>(inliers);
  quality.inlier_ratio = static_cast<double>(inliers) / static_cast<double>(source->size());
  quality.rmse = std::sqrt(sum_squared_distance / static_cast<double>(inliers));
  return quality;
}

Registration::StageResult Registration::runCoarseRegistration(
  const CovCloud::Ptr & source, const Eigen::Isometry3d & initial_guess,
  const bool enable_yaw_search, const bool full_circle, const Eigen::Vector3d & pivot,
  const Eigen::Vector3d & antenna_delta) const
{
  const Eigen::Isometry3d projected_initial = projectTo4DoF(initial_guess);
  const double range = full_circle ? 180.0 : options_.yaw_search_range_deg;
  if (!enable_yaw_search || range <= 0.0 ||
    options_.yaw_search_step_deg <= 0.0)
  {
    return runRegistration(
      coarse_map_, source, projected_initial, options_.coarse_max_correspondence_distance,
      options_.coarse_max_iterations);
  }

  struct Hypothesis
  {
    Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
    double score{std::numeric_limits<double>::infinity()};
  };
  std::vector<Hypothesis> hypotheses;
  for (double delta = -range;
    delta <= range + 1e-9; delta += options_.yaw_search_step_deg)
  {
    Eigen::Isometry3d pose = projected_initial;
    pose.linear() = Eigen::AngleAxisd(
      deg2rad(delta), Eigen::Vector3d::UnitZ()).toRotationMatrix() * projected_initial.linear();
    if (full_circle) {
      // Pivot about the measured antenna, compensating motion since its stamp.
      pose.translation() = pivot -
        Eigen::AngleAxisd(deg2rad(delta), Eigen::Vector3d::UnitZ()) * antenna_delta;
    }
    pose = projectTo4DoF(pose);
    const auto quality = evaluateAlignment(
      coarse_map_, source, pose, options_.coarse_max_correspondence_distance);
    hypotheses.push_back(
      {
        pose, quality.valid ? quality.rmse / std::max(0.05, quality.inlier_ratio) :
        std::numeric_limits<double>::infinity()});
  }
  std::sort(
    hypotheses.begin(), hypotheses.end(),
    [](const Hypothesis & lhs, const Hypothesis & rhs) {return lhs.score < rhs.score;});

  const std::size_t top_k = std::min<std::size_t>(
    hypotheses.size(), static_cast<std::size_t>(options_.yaw_search_top_k));
  StageResult best_short;
  double best_score = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < top_k; ++i) {
    auto candidate = runRegistration(
      coarse_map_, source, hypotheses[i].pose, options_.coarse_max_correspondence_distance,
      options_.yaw_search_max_iterations);
    if (!candidate.finite) {
      continue;
    }
    candidate.transform = projectTo4DoF(candidate.transform);
    const auto quality = evaluateAlignment(
      coarse_map_, source, candidate.transform, options_.coarse_max_correspondence_distance);
    const double score = quality.valid ? quality.rmse / std::max(0.05, quality.inlier_ratio) :
      std::numeric_limits<double>::infinity();
    if (score < best_score) {
      best_score = score;
      best_short = candidate;
    }
  }
  const Eigen::Isometry3d refinement_seed =
    best_short.finite ? best_short.transform : projected_initial;
  return runRegistration(
    coarse_map_, source, refinement_seed, options_.coarse_max_correspondence_distance,
    options_.coarse_max_iterations);
}

Eigen::Isometry3d Registration::projectTo4DoF(const Eigen::Isometry3d & pose) const
{
  if (!options_.use_4dof) {
    return pose;
  }
  const double yaw = std::atan2(pose.linear()(1, 0), pose.linear()(0, 0));
  Eigen::Isometry3d projected = Eigen::Isometry3d::Identity();
  projected.translation() = pose.translation();
  projected.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return projected;
}

double Registration::hessianCondition(
  const Eigen::Matrix<double, 6, 6> & hessian) const
{
  if (!hessian.allFinite()) {
    return std::numeric_limits<double>::infinity();
  }
  const Eigen::Matrix<double, 6, 6> symmetric = 0.5 * (hessian + hessian.transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> solver(symmetric);
  if (solver.info() != Eigen::Success) {
    return std::numeric_limits<double>::infinity();
  }
  const double minimum = solver.eigenvalues().minCoeff();
  const double maximum = solver.eigenvalues().maxCoeff();
  if (minimum <= 1e-12 || maximum <= 0.0) {
    return std::numeric_limits<double>::infinity();
  }
  return maximum / minimum;
}

bool Registration::passesQualityGates(
  const MatchQuality & quality, const StageResult & result,
  const Eigen::Isometry3d & initial_guess, const bool was_tracking,
  std::string & rejection_reason) const
{
  if (!result.finite || !quality.valid || !std::isfinite(quality.rmse)) {
    rejection_reason = "non-finite or empty result";
    return false;
  }
  if (options_.require_convergence && !result.converged) {
    rejection_reason = "optimizer did not meet convergence epsilon";
    return false;
  }
  if (quality.inlier_ratio < options_.min_inlier_ratio) {
    std::ostringstream stream;
    stream << "inlier ratio " << quality.inlier_ratio << " < " << options_.min_inlier_ratio;
    rejection_reason = stream.str();
    return false;
  }
  if (quality.rmse > options_.max_fitness_rmse) {
    std::ostringstream stream;
    stream << "RMSE " << quality.rmse << " m > " << options_.max_fitness_rmse << " m";
    rejection_reason = stream.str();
    return false;
  }

  const Eigen::Isometry3d correction = initial_guess.inverse() * result.transform;
  const double translation = correction.translation().norm();
  const double rotation = rad2deg(Eigen::AngleAxisd(correction.linear()).angle());
  const double max_translation = was_tracking ?
    options_.max_tracking_translation_correction : options_.max_initial_translation_correction;
  const double max_rotation = was_tracking ?
    options_.max_tracking_rotation_correction_deg : options_.max_initial_rotation_correction_deg;
  if (translation > max_translation || rotation > max_rotation) {
    std::ostringstream stream;
    stream << "correction jump " << translation << " m / " << rotation <<
      " deg exceeds " << max_translation << " m / " << max_rotation << " deg";
    rejection_reason = stream.str();
    return false;
  }

  if (options_.max_hessian_condition > 0.0) {
    const double condition = hessianCondition(result.hessian);
    if (!std::isfinite(condition) || condition > options_.max_hessian_condition) {
      std::ostringstream stream;
      stream << "Hessian condition " << condition << " > " << options_.max_hessian_condition;
      rejection_reason = stream.str();
      return false;
    }
  }
  return true;
}

}  // namespace small_gicp_localization
