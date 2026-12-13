#include <cmath>
#include <chrono>
#include <memory>
#include <string>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>

namespace gz
{
namespace sim
{
namespace systems
{

// Lightweight kinematic obstacle that shuttles back and forth between two fixed
// world points (point_a <-> point_b) at a constant linear speed (m/s).
class ShuttleObstacle : public System,
                        public ISystemConfigure,
                        public ISystemPreUpdate
{
public:
  void Configure(const Entity & entity,
    const std::shared_ptr<const sdf::Element> & sdf,
    EntityComponentManager & ecm, EventManager &) override
  {
    this->model = Model(entity);
    if (!this->model.Valid(ecm)) {
      gzerr << "ShuttleObstacle: invalid model entity\n";
      return;
    }

    this->pointA = sdf->Get<math::Vector3d>("point_a", math::Vector3d::Zero).first;
    this->pointB = sdf->Get<math::Vector3d>("point_b", math::Vector3d::Zero).first;
    this->speed = sdf->Get<double>("speed", 1.0).first;
    this->phaseOffset = sdf->Get<double>("phase_offset", 0.0).first;

    this->segmentLength = (this->pointB - this->pointA).Length();
    if (!std::isfinite(this->speed) || this->speed <= 0.0 ||
      !std::isfinite(this->segmentLength) || this->segmentLength <= 1e-6)
    {
      gzerr << "ShuttleObstacle[" << this->model.Name(ecm)
            << "]: invalid speed or identical endpoints\n";
      return;
    }

    this->halfPeriod = this->segmentLength / this->speed;
    this->ready = true;
    gzmsg << "ShuttleObstacle[" << this->model.Name(ecm) << "] active: ("
          << this->pointA << ") <-> (" << this->pointB << ") at "
          << this->speed << " m/s\n";
  }

  void PreUpdate(const UpdateInfo & info, EntityComponentManager & ecm) override
  {
    if (!this->ready || info.paused) {
      return;
    }

    const double t = std::chrono::duration<double>(info.simTime).count() + this->phaseOffset;
    const double fullPeriod = 2.0 * this->halfPeriod;
    double cycle = std::fmod(t, fullPeriod);
    if (cycle < 0.0) {
      cycle += fullPeriod;
    }
    const double s = (cycle <= this->halfPeriod)
      ? (cycle / this->halfPeriod)
      : (2.0 - cycle / this->halfPeriod);

    const math::Vector3d pos = this->pointA + (this->pointB - this->pointA) * s;
    this->model.SetWorldPoseCmd(ecm, math::Pose3d(pos, math::Quaterniond::Identity));
  }

private:
  Model model{kNullEntity};
  math::Vector3d pointA{math::Vector3d::Zero};
  math::Vector3d pointB{math::Vector3d::Zero};
  double speed{1.0};
  double phaseOffset{0.0};
  double segmentLength{0.0};
  double halfPeriod{1.0};
  bool ready{false};
};

}  // namespace systems
}  // namespace sim
}  // namespace gz

GZ_ADD_PLUGIN(
  gz::sim::systems::ShuttleObstacle,
  gz::sim::System,
  gz::sim::systems::ShuttleObstacle::ISystemConfigure,
  gz::sim::systems::ShuttleObstacle::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(gz::sim::systems::ShuttleObstacle, "gz::sim::systems::ShuttleObstacle")
