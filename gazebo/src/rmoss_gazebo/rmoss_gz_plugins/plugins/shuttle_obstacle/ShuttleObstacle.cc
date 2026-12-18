#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Pose.hh>

namespace gz
{
namespace sim
{
namespace systems
{

// Physics-driven moving obstacle that follows a 2-point shuttle or multi-waypoint
// path with configurable fluctuating speed. Commands link linear/angular velocity
// on a non-kinematic link so DART resolves contact impulses and pushes robots
// without model overlap.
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

    this->waypoints.clear();
    for (auto elem = sdf->FindElement("waypoint"); elem != nullptr;
      elem = elem->GetNextElement("waypoint"))
    {
      this->waypoints.push_back(elem->Get<math::Vector3d>());
    }
    if (this->waypoints.empty()) {
      const auto pointA = sdf->Get<math::Vector3d>("point_a", math::Vector3d::Zero).first;
      const auto pointB = sdf->Get<math::Vector3d>("point_b", math::Vector3d::Zero).first;
      this->waypoints.push_back(pointA);
      this->waypoints.push_back(pointB);
    }

    this->loop = sdf->Get<bool>("loop", false).first;
    this->speed = sdf->Get<double>("speed", 1.0).first;
    this->phaseOffset = sdf->Get<double>("phase_offset", 0.0).first;
    this->speedVariation = std::max(0.0, sdf->Get<double>("speed_variation", 0.0).first);
    this->variationFreq = std::max(0.0, sdf->Get<double>("variation_freq", 0.35).first);
    this->speedVariation2 = std::max(0.0, sdf->Get<double>("speed_variation2", 0.0).first);
    this->variationFreq2 = std::max(0.0, sdf->Get<double>("variation_freq2", 0.17).first);
    this->minSpeedRatio = std::max(0.1, std::min(1.0,
      sdf->Get<double>("min_speed_ratio", 0.2).first));
    this->maxSpeedRatio = std::max(1.0, sdf->Get<double>("max_speed_ratio", 2.0).first);
    this->turnaroundDecelDist = std::max(0.0,
      sdf->Get<double>("turnaround_decel_dist", 0.25).first);
    this->positionGain = std::max(0.0, sdf->Get<double>("position_gain", 12.0).first);
    this->orientationGain = std::max(0.0, sdf->Get<double>("orientation_gain", 25.0).first);
    this->maxCorrectionSpeed = std::max(0.1,
      sdf->Get<double>("max_correction_speed", 1.5).first);

    if (!std::isfinite(this->speed) || this->speed <= 0.0 || this->waypoints.size() < 2) {
      gzerr << "ShuttleObstacle[" << this->model.Name(ecm)
            << "]: invalid speed or insufficient waypoints\n";
      return;
    }

    // Build polyline segments
    this->segments.clear();
    this->totalLength = 0.0;
    const size_t segCount = this->loop ? this->waypoints.size() : (this->waypoints.size() - 1);
    for (size_t i = 0; i < segCount; ++i) {
      const math::Vector3d & a = this->waypoints[i];
      const math::Vector3d & b = this->waypoints[(i + 1) % this->waypoints.size()];
      const math::Vector3d diff = b - a;
      const double len = diff.Length();
      if (!std::isfinite(len) || len <= 1e-6) {
        continue;
      }
      Segment seg;
      seg.start = a;
      seg.end = b;
      seg.dir = diff / len;
      seg.length = len;
      seg.startArc = this->totalLength;
      this->totalLength += len;
      this->segments.push_back(seg);
    }

    if (this->segments.empty() || !std::isfinite(this->totalLength) ||
      this->totalLength <= 1e-6)
    {
      gzerr << "ShuttleObstacle[" << this->model.Name(ecm)
            << "]: zero-length path\n";
      return;
    }

    // Resolve target link for physics velocity commands
    const std::string linkName = sdf->Get<std::string>("link_name", "body").first;
    Entity linkEntity = this->model.LinkByName(ecm, linkName);
    if (linkEntity == kNullEntity) {
      linkEntity = this->model.CanonicalLink(ecm);
    }
    if (linkEntity == kNullEntity) {
      const auto links = this->model.Links(ecm);
      if (!links.empty()) {
        linkEntity = links.front();
      }
    }
    this->link = Link(linkEntity);
    if (this->link.Valid(ecm)) {
      if (!ecm.Component<components::WorldPose>(this->link.Entity())) {
        ecm.CreateComponent(this->link.Entity(), components::WorldPose());
      }
    } else {
      gzwarn << "ShuttleObstacle[" << this->model.Name(ecm)
             << "]: no valid link found, falling back to kinematic pose\n";
    }

    // Start smoothly from the first waypoint (matching the model's initial SDF pose);
    // phase_offset shifts the speed-modulation phase across obstacles.
    this->arcPos = 0.0;
    this->direction = 1.0;

    this->ready = true;
    gzmsg << "ShuttleObstacle[" << this->model.Name(ecm) << "] active: "
          << this->waypoints.size() << " waypoints, length=" << this->totalLength
          << " m, loop=" << (this->loop ? "true" : "false")
          << ", base_speed=" << this->speed << " m/s, var=("
          << this->speedVariation << ", " << this->speedVariation2 << ")\n";
  }

  void PreUpdate(const UpdateInfo & info, EntityComponentManager & ecm) override
  {
    if (!this->ready || info.paused) {
      return;
    }

    const double dt = std::chrono::duration<double>(info.dt).count();
    if (dt <= 0.0) {
      return;
    }

    const double t = std::chrono::duration<double>(info.simTime).count() + this->phaseOffset;
    constexpr double kTwoPi = 6.28318530717958647692;
    const double mod = 1.0
      + this->speedVariation * std::sin(kTwoPi * this->variationFreq * t)
      + this->speedVariation2 * std::cos(kTwoPi * this->variationFreq2 * t + 0.7);
    const double modRatio = std::max(this->minSpeedRatio, std::min(this->maxSpeedRatio, mod));

    double endEase = 1.0;
    if (!this->loop && this->turnaroundDecelDist > 1e-4) {
      const double nearEnd = std::min(this->arcPos, this->totalLength - this->arcPos);
      if (nearEnd < this->turnaroundDecelDist) {
        const double frac = std::max(0.0, nearEnd / this->turnaroundDecelDist);
        endEase = std::max(this->minSpeedRatio, std::sqrt(frac));
      }
    }

    const double instSpeed = this->speed * modRatio * endEase;
    this->arcPos += this->direction * instSpeed * dt;

    if (this->loop) {
      this->arcPos = std::fmod(this->arcPos, this->totalLength);
      if (this->arcPos < 0.0) {
        this->arcPos += this->totalLength;
      }
    } else {
      while (this->arcPos > this->totalLength || this->arcPos < 0.0) {
        if (this->arcPos > this->totalLength) {
          this->arcPos = 2.0 * this->totalLength - this->arcPos;
          this->direction = -1.0;
        } else if (this->arcPos < 0.0) {
          this->arcPos = -this->arcPos;
          this->direction = 1.0;
        }
      }
    }

    math::Vector3d desiredPos;
    math::Vector3d tangentDir;
    this->SamplePath(this->arcPos, desiredPos, tangentDir);
    const math::Vector3d desiredVel = tangentDir * (this->direction * instSpeed);

    if (this->link.Valid(ecm)) {
      const auto curPose = this->link.WorldPose(ecm);
      if (curPose.has_value()) {
        math::Vector3d corrVel = (desiredPos - curPose->Pos()) * this->positionGain;
        const double corrMag = corrVel.Length();
        if (corrMag > this->maxCorrectionSpeed && corrMag > 1e-9) {
          corrVel *= (this->maxCorrectionSpeed / corrMag);
        }
        const math::Vector3d cmdWorldVel = desiredVel + corrVel;

        math::Quaterniond q = curPose->Rot();
        if (q.W() < 0.0) {
          q = math::Quaterniond(-q.W(), -q.X(), -q.Y(), -q.Z());
        }
        const math::Vector3d rotErr(2.0 * q.X(), 2.0 * q.Y(), 2.0 * q.Z());
        const math::Vector3d cmdWorldAngVel = -this->orientationGain * rotErr;

        this->link.SetLinearVelocity(ecm, curPose->Rot().RotateVectorReverse(cmdWorldVel));
        this->link.SetAngularVelocity(ecm, curPose->Rot().RotateVectorReverse(cmdWorldAngVel));
        return;
      }
    }

    this->model.SetWorldPoseCmd(ecm, math::Pose3d(desiredPos, math::Quaterniond::Identity));
  }

private:
  struct Segment
  {
    math::Vector3d start;
    math::Vector3d end;
    math::Vector3d dir;
    double length{0.0};
    double startArc{0.0};
  };

  void SamplePath(double s, math::Vector3d & pos, math::Vector3d & dir) const
  {
    for (size_t i = 0; i < this->segments.size(); ++i) {
      const auto & seg = this->segments[i];
      if (s <= seg.startArc + seg.length || i + 1 == this->segments.size()) {
        const double localS = std::max(0.0, std::min(seg.length, s - seg.startArc));
        pos = seg.start + seg.dir * localS;
        dir = seg.dir;
        return;
      }
    }
    pos = this->waypoints.front();
    dir = math::Vector3d::UnitX;
  }

  Model model{kNullEntity};
  Link link{kNullEntity};
  std::vector<math::Vector3d> waypoints;
  std::vector<Segment> segments;
  bool loop{false};
  double speed{1.0};
  double phaseOffset{0.0};
  double speedVariation{0.0};
  double variationFreq{0.35};
  double speedVariation2{0.0};
  double variationFreq2{0.17};
  double minSpeedRatio{0.2};
  double maxSpeedRatio{2.0};
  double turnaroundDecelDist{0.25};
  double positionGain{12.0};
  double orientationGain{25.0};
  double maxCorrectionSpeed{1.5};
  double totalLength{0.0};
  double arcPos{0.0};
  double direction{1.0};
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
