#include "backend/localization_node.hpp"
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <chrono>

namespace backend {

// Fit a planar rigid transform to paired antenna tracks. Until yaw is
// observable the coarse scan matcher searches the full circle about the antenna.
void LocalizationNode::prepareUwbSeed(const AntennaPair & pair)
{
  const auto seed = uwb::align(pairs_, pair, params_);
  yaw_known_ = seed.has_yaw;
  uwb_guess_ = seed.transform;
  if (!uwb_seed_ || pair.stamp - last_uwb_ns_ > params_.seed_timeout * 1e9) {
    registration_cycle_ = consecutive_failures_ = 0;
    candidate_valid_ = false;
    ++registration_request_generation_;
  }
  uwb_seed_ = needs_confirmation_ = true;
  manual_seed_pending_ = !tracking_valid_;
  setPhase(candidate_valid_ ? "RECOVERING" : "INITIALIZING_UWB");
}

// All subscriptions and the registration timer share the mutually exclusive
// callback group. Solve the translation factor at measurement time, never
// against the latest pose. A single antenna does not measure heading.
void LocalizationNode::uwbCallback(const geometry_msgs::msg::PoseStamped & msg)
{
  if (odom_fault_ || msg.header.frame_id != params_.uwb_frame ||
    msg.header.stamp.sec < 0 || msg.header.stamp.nanosec >= 1000000000U)
  {
    return;
  }
  const rclcpp::Time raw(msg.header.stamp);
  if (raw.nanoseconds() <= 0 || raw.seconds() + params_.offset <= 0) {return;}
  const auto stamp = raw + rclcpp::Duration::from_seconds(params_.offset);
  const double age = (now() - stamp).seconds();
  if (!uwb::validTime(params_, age, stamp.nanoseconds(), last_uwb_ns_)) {return;}
  const auto & p = msg.pose.position;
  const Eigen::Vector3d point(p.x, p.y, params_.use_z ? p.z : 0.0);
  Eigen::Isometry3d odom_T_body;
  if (!point.allFinite() ||
    !lookupTransform(params_.odom_frame, params_.base_link_frame, stamp, odom_T_body))
  {
    return;
  }
  AntennaPair pair{odom_T_body * params_.antenna, params_.map_T_uwb * point, stamp.nanoseconds()};
  if (!pair.odom.allFinite() || !pair.map.allFinite()) {return;}
  if (tracking_valid_ && stamp.nanoseconds() < anchor_ns_ &&
    (anchor_ns_ - stamp.nanoseconds()) * 1e-9 > params_.max_age) {return;}
  // During loss the last accepted TF is held until two independent scans
  // corroborate the new UWB hypothesis. Never push a raw fix into the TF.
  if (!tracking_valid_ || uwb_seed_ ||
    (params_.auto_seed && consecutive_failures_ >= 3))
  {
    if (!params_.auto_seed || (manual_seed_pending_ && !uwb_seed_)) {return;}
    if (!params_.use_z) {
      pair.map.z() = params_.seed_height + pair.odom.z() - odom_T_body.translation().z();
    }
    prepareUwbSeed(pair);
    last_uwb_ns_ = pair.stamp;
    return;
  }
  const auto error = uwb::residual(pair, map_T_odom_, params_.use_z);
  if (!error.allFinite() || error.norm() > params_.gate) {return;}
  if (graph_) {
    if (needs_confirmation_) {return;}
    try {
      if (graph_->antenna(pair.stamp, pair.odom, pair.map, params_.sigma_xy,
          params_.sigma_z, params_.use_z)) {
        map_T_odom_ = graph_->transform();
        last_uwb_ns_ = pair.stamp;
      }
    } catch (const std::exception & error) {
      graphFault(error);
    }
    return;
  }
  const double prior_var = params_.prior_std * params_.prior_std;
  for (int i = 0; i < 3; ++i) {
    const double sigma = i == 2 ? params_.sigma_z : params_.sigma_xy;
    map_T_odom_.translation()[i] += prior_var / (prior_var + sigma * sigma) * error[i];
  }
  last_uwb_ns_ = stamp.nanoseconds();
}

}  // namespace backend
