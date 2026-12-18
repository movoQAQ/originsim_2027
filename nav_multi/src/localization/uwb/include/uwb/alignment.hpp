#pragma once
#include <Eigen/Geometry>
#include <cstdint>
#include <deque>
#include <string>

namespace uwb {
struct Options {
    double min_baseline{}, seed_height{}, seed_timeout{};
    bool auto_seed{true};
    bool uwb_enabled{false};
    bool use_z{false};
    std::string uwb_topic, uwb_frame;
    double offset{}, max_age{}, sigma_xy{}, sigma_z{}, gate{}, rate{};
    Eigen::Vector3d antenna{Eigen::Vector3d::Zero()};
    Eigen::Isometry3d map_T_uwb{Eigen::Isometry3d::Identity()};
};
  struct AntennaPair
  {
    Eigen::Vector3d odom;
    Eigen::Vector3d map;
    int64_t stamp;
  };

struct Seed {
  Eigen::Isometry3d transform;
  bool has_yaw;
};

bool validTime(const Options & cfg, double age, int64_t stamp, int64_t last);
Seed align(std::deque<AntennaPair> & history, const AntennaPair & pair, const Options & cfg);
Eigen::Vector3d residual(const AntennaPair & pair, const Eigen::Isometry3d & transform, bool use_z);
}  // namespace uwb
