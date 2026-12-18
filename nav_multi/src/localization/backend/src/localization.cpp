#include "backend/localization_node.hpp"
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <chrono>
#include <QSharedMemory>
#include <sstream>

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

void LocalizationNode::setPhase(const std::string & phase)
{
  if (phase_ == phase) {return;}
  phase_ = phase;
  std_msgs::msg::String msg;
  msg.data = phase;
  status_pub_->publish(msg);
}

void LocalizationNode::rejectScan()
{
  ++consecutive_failures_;
  candidate_valid_ = false;
  if (uwb_seed_) {
    setPhase("INITIALIZING_UWB");
  } else if (tracking_valid_) {
    needs_confirmation_ = needs_confirmation_ || consecutive_failures_ >= 3;
    setPhase(needs_confirmation_ ? "SUSPECT" : "OBS_DEGRADED");
  }
}

void LocalizationNode::graphFault(const std::exception & error)
{
  RCLCPP_ERROR(get_logger(), "Graph failed: %s. Holding last accepted transform.", error.what());
  graph_->clear();
  candidate_valid_ = false;
  needs_confirmation_ = true;
  setPhase("SUSPECT");
}

void LocalizationNode::performLocalization()
{
  std::unique_lock<std::mutex> registration_lock(registration_mutex_, std::try_to_lock);
  if (!registration_lock.owns_lock() || !map_ready_.load()) {
    return;
  }

  std::size_t request_generation = 0;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (odom_fault_ || (!manual_seed_pending_ && !tracking_valid_)) {
      return;
    }
    request_generation = registration_request_generation_;
  }

  std::vector<ScanFrame> frames;
  {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    if (!new_scan_available_ || scan_buffer_.empty()) {
      return;
    }
    frames.assign(scan_buffer_.begin(), scan_buffer_.end());
    new_scan_available_ = false;
  }

  if (uwb_seed_) {
    const double dt = (frames.back().stamp.nanoseconds() - pairs_.back().stamp) * 1e-9;
    if (dt < -params_.max_age) {return;}
    if (dt > params_.seed_timeout) {
      candidate_valid_ = false;
      if (!tracking_valid_) {
        setPhase("WAIT_UWB");
        return;
      }
      uwb_seed_ = false;
      pairs_.clear();
      setPhase("SUSPECT");
    }
  }
  const auto stamp_ns = frames.back().stamp.nanoseconds();
  if (graph_ && tracking_valid_ && !needs_confirmation_ && !consecutive_failures_ &&
    !graph_->due(stamp_ns, frames.back().odom_T_base)) {return;}
  const auto total_begin = std::chrono::steady_clock::now();
  auto raw_source = assembleSourceCloud(frames);
  if (!raw_source || raw_source->size() < static_cast<std::size_t>(params_.min_source_points)) {
    rejectScan();
    RCLCPP_WARN(
      get_logger(), "Skipping registration: only %zu source points after filtering",
      raw_source ? raw_source->size() : 0UL);
    return;
  }

  bool was_tracking = false;
  bool seed_pending = false;
  std::size_t cycle = 0;
  std::size_t failures = 0;
  Eigen::Isometry3d initial_guess;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    was_tracking = tracking_valid_ && !uwb_seed_;
    seed_pending = manual_seed_pending_;
    cycle = registration_cycle_++;
    failures = consecutive_failures_;
    if (seed_pending && !seed_has_odom_) {
      map_T_odom_ = manual_map_T_base_ * frames.back().odom_T_base.inverse();
      seed_has_odom_ = true;
    }
    initial_guess = (uwb_seed_ ? uwb_guess_ : map_T_odom_) * frames.back().odom_T_base;
  }
  initial_guess = projectTo4DoF(initial_guess);
  if (!updateLocalMaps(initial_guess.translation())) {
    rejectScan();
    RCLCPP_ERROR(get_logger(), "Failed to prepare local target map");
    return;
  }

  const auto preprocess_begin = std::chrono::steady_clock::now();
  auto fine_source = preprocessSource(*raw_source, params_.source_fine_leaf_size);
  if (!fine_source) {
    rejectScan();
    RCLCPP_WARN(get_logger(), "Fine source cloud is too small after downsampling");
    return;
  }

  const bool run_coarse = !was_tracking || failures > 0 || params_.coarse_every_n <= 1 ||
    (cycle % static_cast<std::size_t>(params_.coarse_every_n) == 0);
  Eigen::Isometry3d stage_guess = initial_guess;
  StageResult coarse_result;
  std::size_t coarse_points = 0;
  if (run_coarse) {
    auto coarse_source = preprocessSource(*raw_source, params_.source_coarse_leaf_size);
    if (coarse_source) {
      coarse_points = coarse_source->size();
      Eigen::Vector3d antenna_delta = Eigen::Vector3d::Zero();
      Eigen::Vector3d pivot = Eigen::Vector3d::Zero();
      if (uwb_seed_) {
        pivot = pairs_.back().map;
        antenna_delta = pairs_.back().odom - frames.back().odom_T_base.translation();
      }
      coarse_result = runCoarseRegistration(
        coarse_source, initial_guess, !was_tracking || failures > 0 || seed_pending,
        uwb_seed_ && !yaw_known_, pivot, antenna_delta);
      if (coarse_result.finite) {
        stage_guess = projectTo4DoF(coarse_result.transform);
      }
    }
  }
  const auto preprocess_elapsed = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - preprocess_begin).count();

  StageResult final_result = runRegistration(
    fine_map_, fine_source, stage_guess, params_.fine_max_correspondence_distance,
    params_.fine_max_iterations);
  if (!final_result.finite) {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (request_generation == registration_request_generation_) {
        rejectScan();
      }
    }
    RCLCPP_WARN(get_logger(), "GICP produced a non-finite fine result");
    return;
  }
  final_result.transform = projectTo4DoF(final_result.transform);
  const bool fine_converged = final_result.converged;
  if (params_.use_4dof && params_.final_refine_iterations > 0) {
    auto refined = runRegistration(
      fine_map_, fine_source, final_result.transform,
      params_.fine_max_correspondence_distance, params_.final_refine_iterations);
    if (refined.finite) {
      refined.transform = projectTo4DoF(refined.transform);
      refined.converged = refined.converged || fine_converged;
      final_result = refined;
    }
  }

  const MatchQuality quality = evaluateAlignment(
    fine_map_, fine_source, final_result.transform,
    params_.fine_max_correspondence_distance);
  std::string rejection_reason;
  if (!passesQualityGates(quality, final_result, initial_guess, was_tracking, rejection_reason)) {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (request_generation == registration_request_generation_) {
        rejectScan();
      }
    }
    RCLCPP_WARN(
      get_logger(), "GICP rejected: %s (source=%zu/%zu, target=%zu, converged=%s, failures=%zu)",
      rejection_reason.c_str(), coarse_points, fine_source->size(), fine_map_.active_cloud->size(),
      final_result.converged ? "true" : "false", failures + 1);
    return;
  }

  const auto & odom_T_base = frames.back().odom_T_base;
  const Eigen::Isometry3d observed = final_result.transform * odom_T_base.inverse();
  if (uwb_seed_) {
    Eigen::Vector3d residual = observed * pairs_.back().odom - pairs_.back().map;
    if (!params_.use_z) {residual.z() = 0;}
    if (!coarse_result.finite || !residual.allFinite() || residual.norm() > params_.gate) {
      rejectScan();
      setPhase("INITIALIZING_UWB");
      return;
    }
  }
  if (needs_confirmation_) {
    // Compare candidates at the same body position even while the robot moves.
    const Eigen::Isometry3d delta = (candidate_ * odom_T_base).inverse() * final_result.transform;
    if (!candidate_valid_ || delta.translation().norm() > params_.max_fitness_rmse ||
      Eigen::AngleAxisd(delta.linear()).angle() > deg2rad(5.0))
    {
      candidate_ = observed;
      candidate_valid_ = true;
      setPhase("RECOVERING");
      return;
    }
  }

  // A confirmed recovery starts a new graph; simple mode keeps the original blend.
  // Use a common normalized gain for position and shortest-arc rotation.
  // Interpolate around the current body, not the distant odometry origin.
  Eigen::Isometry3d map_T_base = final_result.transform;
  if (graph_) {
    try {
      if (!was_tracking || needs_confirmation_) {
        graph_->anchor(stamp_ns, odom_T_base, map_T_base);
      } else {
        if (!graph_->due(stamp_ns, odom_T_base)) {return;}
        if (!graph_->scan(stamp_ns, odom_T_base, map_T_base, final_result.hessian,
            quality.rmse, quality.inlier_ratio)) {
          rejectScan();
          return;
        }
      }
      map_T_base = graph_->transform() * odom_T_base;
      RCLCPP_DEBUG(get_logger(), "Active graph keys: %zu", graph_->size());
    } catch (const std::exception & error) {
      graphFault(error);
      return;
    }
  } else if (was_tracking && !needs_confirmation_) {
    const double var = params_.prior_std * params_.prior_std;
    const double noise = std::max(1e-4, quality.rmse * quality.rmse) /
      std::max(quality.inlier_ratio, 1e-6);
    const double gain = var / (var + noise);
    const Eigen::Isometry3d predicted = map_T_odom_ * odom_T_base;
    map_T_base.translation() = predicted.translation() +
      gain * (final_result.transform.translation() - predicted.translation());
    map_T_base.linear() = Eigen::Quaterniond(predicted.linear()).slerp(
      gain, Eigen::Quaterniond(final_result.transform.linear())).normalized().toRotationMatrix();
  }
  const Eigen::Isometry3d map_T_odom = map_T_base * odom_T_base.inverse();
  const bool was_initial_or_recovery = !was_tracking || needs_confirmation_;
  bool stale_result = false;
  {
    // Lock both state domains so a newer /initialpose cannot be overwritten by this result.
    std::scoped_lock lock(modify_mutex_, state_mutex_);
    if (request_generation != registration_request_generation_) {
      stale_result = true;
    } else {
      map_T_odom_ = map_T_odom;
      if (params_.enable_tf_modify && !modify_reference_valid_) {
        std::array<double, 3> accepted_modify_reference{};
        if (!writeTfModifyValuesLocked(accepted_modify_reference)) {
          accepted_modify_reference = last_modify_values_;
        }
        // Once GICP takes ownership, clear the absolute manual seed. Later panel changes are
        // deltas on top of GICP, and accepting another request never erases those corrections.
        modify_reference_ = accepted_modify_reference;
        modify_reference_valid_ = true;
      }
      uwb_seed_ = false;
      pairs_.clear();
      anchor_ns_ = frames.back().stamp.nanoseconds();
      candidate_valid_ = needs_confirmation_ = false;
      manual_seed_pending_ = false;
      tracking_valid_ = true;
      transform_available_ = true;
      consecutive_failures_ = 0;
    }
  }
  if (stale_result) {
    RCLCPP_INFO(
      get_logger(), "Discarding GICP result for generation %zu after a newer /initialpose",
      request_generation);
    return;
  }

  setPhase("NORMAL");
  publishPose(map_T_base, frames.back().stamp, quality);
  publishAlignedCloud(fine_source, final_result.transform, frames.back().stamp);
  const auto total_elapsed = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - total_begin).count();
  if (was_initial_or_recovery) {
    RCLCPP_INFO(
      get_logger(),
      "GICP accepted: rmse=%.4f m, inliers=%zu/%zu (%.1f%%), xyz=(%.3f, %.3f, %.3f), "
      "yaw=%.2f deg, coarse=%s, preprocess=%.1f ms, total=%.1f ms",
      quality.rmse, quality.num_inliers, fine_source->size(), quality.inlier_ratio * 100.0,
      map_T_base.translation().x(), map_T_base.translation().y(), map_T_base.translation().z(),
      rad2deg(std::atan2(map_T_base.linear()(1, 0), map_T_base.linear()(0, 0))),
      run_coarse ? "on" : "off", preprocess_elapsed, total_elapsed);
  } else {
    RCLCPP_DEBUG(
      get_logger(),
      "GICP accepted: rmse=%.4f m, inliers=%zu/%zu (%.1f%%), xyz=(%.3f, %.3f, %.3f), "
      "yaw=%.2f deg, coarse=%s, preprocess=%.1f ms, total=%.1f ms",
      quality.rmse, quality.num_inliers, fine_source->size(), quality.inlier_ratio * 100.0,
      map_T_base.translation().x(), map_T_base.translation().y(), map_T_base.translation().z(),
      rad2deg(std::atan2(map_T_base.linear()(1, 0), map_T_base.linear()(0, 0))),
      run_coarse ? "on" : "off", preprocess_elapsed, total_elapsed);
  }
}

}  // namespace backend
