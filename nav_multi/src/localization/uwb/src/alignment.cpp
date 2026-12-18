#include <uwb/alignment.hpp>
#include <cmath>

namespace uwb {
bool validTime(const Options & cfg, double age, int64_t stamp, int64_t last)
{
  return std::isfinite(age) && age >= 0 && age <= cfg.max_age && stamp > last &&
         (!last || cfg.rate == 0 || (stamp - last) * 1e-9 >= 0.95 / cfg.rate);
}

Eigen::Vector3d residual(const AntennaPair & pair, const Eigen::Isometry3d & transform, bool use_z)
{
  Eigen::Vector3d error = pair.map - transform * pair.odom;
  if (!use_z) {error.z() = 0;}
  return error;
}

Seed align(std::deque<AntennaPair> & history, const AntennaPair & pair, const Options & cfg)
{
  Eigen::Isometry3d guess;
  bool known;
  while (!history.empty() &&
    (history.size() >= 120 || pair.stamp - history.front().stamp > 30000000000LL))
  {
    history.pop_front();
  }
  history.push_back(pair);
  Eigen::Vector2d a = Eigen::Vector2d::Zero(), b = Eigen::Vector2d::Zero();
  for (const auto & sample : history) {
    a += sample.odom.head<2>();
    b += sample.map.head<2>();
  }
  a /= history.size();
  b /= history.size();
  double dot = 0, cross = 0, baseline = 0;
  for (const auto & sample : history) {
    const Eigen::Vector2d x = sample.odom.head<2>() - a;
    const Eigen::Vector2d y = sample.map.head<2>() - b;
    dot += x.dot(y);
    cross += x.x() * y.y() - x.y() * y.x();
    baseline = std::max(baseline, (sample.odom - pair.odom).head<2>().norm());
  }
  known = history.size() >= 5 && baseline >= cfg.min_baseline &&
    std::hypot(dot, cross) > 1e-6;
  guess.setIdentity();
  if (known) {
    guess.linear() = Eigen::AngleAxisd(
      std::atan2(cross, dot), Eigen::Vector3d::UnitZ()).toRotationMatrix();
    guess.translation().head<2>() = b - guess.linear().topLeftCorner<2, 2>() * a;
    double worst = 0;
    for (const auto & sample : history) {
      worst = std::max(worst, (guess * sample.odom - sample.map).head<2>().norm());
    }
    if (worst > cfg.gate) {
      known = false;
      guess.setIdentity();
    }
  }
  if (!known) {guess.translation() = pair.map - pair.odom;}
  guess.translation().z() = pair.map.z() - pair.odom.z();
  return {guess, known};
}
}  // namespace uwb
