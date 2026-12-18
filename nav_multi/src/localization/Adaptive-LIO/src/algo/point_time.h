#pragma once
#include "tools/nav_state.h"
#include <algorithm>
#include <vector>

namespace zjloc {
// Trajectory must be finite, strictly ordered and cover the sample. No extrapolation.
// Output is q^{I_end}; original sample coordinates and sensor timestamp are immutable.
inline bool DeskewToEndImu(const Vec3d& raw, double stamp,
                          const std::vector<NavStated>& trajectory,
                          const SE3& T_IL, const SE3& T_WI_end, Vec3d& result) {
    if (!raw.allFinite() || !std::isfinite(stamp) || trajectory.empty() ||
        stamp<trajectory.front().timestamp_ || stamp>trajectory.back().timestamp_ ||
        !T_IL.matrix().allFinite() || !T_WI_end.matrix().allFinite()) return false;
    auto right=std::lower_bound(trajectory.begin(),trajectory.end(),stamp,
        [](const NavStated& s,double t){return s.timestamp_<t;});
    if (right==trajectory.end()) return false;
    SE3 pose=right->GetSE3();
    if (right->timestamp_!=stamp) {
        if (right==trajectory.begin()) return false;
        const auto& left=*std::prev(right);
        const double dt=right->timestamp_-left.timestamp_;
        if (!(dt>0)) return false;
        const double a=(stamp-left.timestamp_)/dt;
        pose=SE3(left.R_.unit_quaternion().slerp(a,right->R_.unit_quaternion()),
                 (1-a)*left.p_+a*right->p_);
    }
    const Vec3d end=T_WI_end.inverse()*pose*T_IL*raw;
    if (!end.allFinite()) return false;
    result=end;
    return true;
}

// Distributes an end-pose correction (dp, dtheta) linearly across [t_begin, t_end]
// while keeping the scan start continuous with the prior trajectory and matching
// corrected_end exactly at the scan end. Used to re-evaluate DeskewToEndImu from
// immutable raw_point/timestamp without double compensation.
inline std::vector<NavStated> BuildCorrectedTrajectory(
    const std::vector<NavStated>& prior_trajectory,
    const SE3& prior_end,
    const SE3& corrected_end) {
    if (prior_trajectory.size() < 2 || !prior_end.matrix().allFinite() ||
        !corrected_end.matrix().allFinite()) {
        return prior_trajectory;
    }
    const double t0 = prior_trajectory.front().timestamp_;
    const double t1 = prior_trajectory.back().timestamp_;
    const double span = t1 - t0;
    if (!(span > 0.0)) return prior_trajectory;
    const Vec3d dp = corrected_end.translation() - prior_end.translation();
    const Vec3d dtheta = (prior_end.so3().inverse() * corrected_end.so3()).log();
    std::vector<NavStated> corrected = prior_trajectory;
    for (auto& state : corrected) {
        const double s = std::clamp((state.timestamp_ - t0) / span, 0.0, 1.0);
        state.p_ += s * dp;
        state.R_ = state.R_ * SO3::exp(s * dtheta);
    }
    return corrected;
}
} // namespace zjloc
