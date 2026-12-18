#include "backend/pose_graph.hpp"
#include <gtsam/geometry/Pose3.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam_unstable/nonlinear/IncrementalFixedLagSmoother.h>
#include <algorithm>
#include <cmath>
#include <deque>
#include <stdexcept>

namespace backend {
namespace {
using gtsam::Pose3;
using gtsam::Key;
using Smoother = gtsam::IncrementalFixedLagSmoother;
namespace noise = gtsam::noiseModel;

gtsam::SharedNoiseModel robust(const gtsam::SharedNoiseModel & model, double huber)
{
  return noise::Robust::Create(noise::mEstimator::Huber::Create(huber), model);
}

class AntennaFactor final : public gtsam::NoiseModelFactor1<Pose3> {
public:
  AntennaFactor(Key key, const gtsam::Point3 & lever, const gtsam::Point3 & target,
    const gtsam::SharedNoiseModel & model)
  : gtsam::NoiseModelFactor1<Pose3>(model, key), lever_(lever), target_(target) {}

  gtsam::Vector evaluateError(const Pose3 & pose,
    boost::optional<gtsam::Matrix &> jac = boost::none) const override
  {
    gtsam::Matrix36 H;
    const gtsam::Point3 error = pose.transformFrom(lever_, H) - target_;
    if (jac) {*jac = H.topRows(dim());}
    return error.head(dim());
  }
private:
  gtsam::Point3 lever_, target_;
};

struct Frame {
  Key key;
  int64_t stamp;
  Pose odom;
};

gtsam::ISAM2Params solverParams()
{
  gtsam::ISAM2Params p;
  p.relinearizeSkip = 1;
  p.relinearizeThreshold = 0.01;
  p.findUnusedFactorSlots = true;
  return p;
}
}  // namespace

struct PoseGraph::Impl {
  explicit Impl(double lag) : smoother(lag, solverParams()) {}
  Smoother smoother;
  std::deque<Frame> frames;
  int64_t last_uwb = 0;
  Pose current = Pose::Identity();

  void update(const Frame & frame, const gtsam::NonlinearFactorGraph & factors, const Pose3 & seed)
  {
    gtsam::Values initial;
    initial.insert(frame.key, seed);
    smoother.update(factors, initial, {{frame.key, frame.stamp * 1e-9}});
    frames.push_back(frame);
    while (!frames.empty() && !smoother.timestamps().count(frames.front().key)) {
      frames.pop_front();
    }
    refresh();
  }

  void refresh()
  {
    const auto & f = frames.back();
    current = Pose(smoother.calculateEstimate<Pose3>(f.key).matrix()) * f.odom.inverse();
    if (!current.matrix().allFinite()) {throw std::runtime_error("Non-finite graph result");}
  }
};

PoseGraph::PoseGraph(GraphOptions options) : options_(options)
{
  options_.validate();
  clear();
}
PoseGraph::~PoseGraph() = default;
void PoseGraph::clear() {impl_ = std::make_unique<Impl>(options_.lag);}
std::size_t PoseGraph::size() const {return impl_->frames.size();}
Pose PoseGraph::transform() const
{
  if (!size()) {throw std::logic_error("No anchor");}
  return impl_->current;
}
std::optional<Pose> PoseGraph::estimate(int64_t stamp) const
{
  for (const auto & f : impl_->frames) {
    if (f.stamp == stamp) {return Pose(impl_->smoother.calculateEstimate<Pose3>(f.key).matrix());}
  }
  return std::nullopt;
}

void PoseGraph::anchor(int64_t stamp, const Pose & odom, const Pose & map)
{
  auto fresh = std::make_unique<Impl>(options_.lag);
  const Pose3 pose(map.matrix());
  gtsam::NonlinearFactorGraph factors;
  gtsam::Vector6 sigmas;
  sigmas << .03, .03, .03, .10, .10, .10;
  factors.emplace_shared<gtsam::PriorFactor<Pose3>>(0, pose, noise::Diagonal::Sigmas(sigmas));
  fresh->update({0, stamp, odom}, factors, pose);
  impl_.swap(fresh);
}

bool PoseGraph::due(int64_t stamp, const Pose & odom) const
{
  if (!size()) {return true;}
  const auto & prev = impl_->frames.back();
  if (stamp <= prev.stamp) {return false;}
  const Pose delta = prev.odom.inverse() * odom;
  return (stamp - prev.stamp) * 1e-9 >= options_.interval ||
    delta.translation().norm() >= options_.distance ||
    Eigen::AngleAxisd(delta.linear()).angle() >= options_.angle;
}

bool PoseGraph::scan(int64_t stamp, const Pose & odom, const Pose & map,
  const Matrix6 & hessian, double rmse, double inliers)
{
  if (!size() || !due(stamp, odom) || !map.matrix().allFinite() ||
    !odom.matrix().allFinite() || !hessian.allFinite() || !std::isfinite(rmse) ||
    rmse < 0 || !(inliers > 0 && inliers <= 1)) {return false;}
  const auto & prev = impl_->frames.back();
  const double dt = (stamp - prev.stamp) * 1e-9;
  if (dt >= options_.lag) {return false;}  // require confirmed re-anchoring
  const Pose3 delta((prev.odom.inverse() * odom).matrix());
  const Pose3 predicted((transform() * odom).matrix());
  Pose observation = map;
  if (options_.four_dof) {
    const auto yaw = [](const Eigen::Matrix3d & R) {return std::atan2(R(1,0), R(0,0));};
    const auto R = predicted.rotation().matrix();
    observation.linear() = Eigen::AngleAxisd(yaw(map.linear()) - yaw(R),
      Eigen::Vector3d::UnitZ()).toRotationMatrix() * R;
  }
  const Pose3 measured(observation.matrix());
  const auto cov = scanCovariance(hessian, rmse, inliers, options_.four_dof);
  gtsam::Vector6 sigmas;
  sigmas.head<3>().setConstant(options_.odom_rotation_std);
  sigmas.tail<3>().setConstant(options_.odom_position_std);
  sigmas *= std::sqrt(std::max(0.1, dt / options_.interval + delta.translation().norm()));
  const Matrix6 adj = delta.inverse().AdjointMap();
  Matrix6 innovation_cov = cov + adj * impl_->smoother.marginalCovariance(prev.key) * adj.transpose();
  innovation_cov.diagonal() += sigmas.cwiseProduct(sigmas);
  const auto innovation = Pose3::Logmap(predicted.between(measured));
  const double nis = innovation.dot(innovation_cov.ldlt().solve(innovation));
  if (!std::isfinite(nis) || nis < 0 || nis > options_.innovation_limit) {return false;}

  const Frame next{prev.key + 1, stamp, odom};
  gtsam::NonlinearFactorGraph factors;
  factors.emplace_shared<gtsam::BetweenFactor<Pose3>>(prev.key, next.key, delta,
    noise::Diagonal::Sigmas(sigmas));
  factors.emplace_shared<gtsam::PriorFactor<Pose3>>(next.key, measured,
    robust(noise::Gaussian::Covariance(cov), options_.huber));
  impl_->update(next, factors, predicted);
  return true;
}

bool PoseGraph::antenna(int64_t stamp, const Eigen::Vector3d & in_odom,
  const Eigen::Vector3d & in_map, double sigma_xy, double sigma_z, bool use_z)
{
  if (!size() || stamp <= impl_->last_uwb || stamp < impl_->frames.front().stamp ||
    !in_map.allFinite() || !in_odom.allFinite()) {return false;}
  const auto & frames = impl_->frames;
  const auto it = std::min_element(frames.begin(), frames.end(), [stamp](const auto & a, const auto & b) {
      return std::abs(stamp - a.stamp) < std::abs(stamp - b.stamp);
    });
  // Use the actual odom antenna point at fix time, expressed in that keyframe.
  const double dt = std::abs(stamp - it->stamp) * 1e-9;
  // A transport freshness limit is checked at ingress. Here the interval
  // measures extrapolation from an optimized pose, not network latency.
  if (dt > std::min(options_.lag, 1.0)) {return false;}
  const Eigen::Vector3d lever = it->odom.inverse() * in_odom;
  gtsam::Vector sigmas(use_z ? 3 : 2);
  sigmas.setConstant(std::hypot(sigma_xy, dt * options_.odom_position_std));
  if (use_z) {sigmas[2] = std::hypot(sigma_z, dt * options_.odom_position_std);}
  gtsam::NonlinearFactorGraph factors;
  factors.emplace_shared<AntennaFactor>(it->key, lever, in_map,
    robust(noise::Diagonal::Sigmas(sigmas), options_.huber));
  impl_->smoother.update(factors);
  impl_->refresh();
  impl_->last_uwb = stamp;
  return true;
}
}  // namespace backend
