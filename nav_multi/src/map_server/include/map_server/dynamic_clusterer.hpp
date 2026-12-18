#pragma once

#include "map_server/dynamic_cloud_filter.hpp"
#include <Eigen/Core>
#include <cstddef>
#include <vector>

namespace map_server
{

struct DbscanOptions
{
  double eps_m{0.22};
  int min_points{8};
  double min_extent_m{0.12};
  double max_extent_m{1.4};
  double min_height_m{0.08};
  double min_radius_m{0.25};
  double max_radius_m{0.9};
  double max_z_gap_m{0.6};
  size_t max_clusters{64};

  void validate() const;
};

struct DynamicCluster
{
  Eigen::Vector2d center{0.0, 0.0};
  double z_min{0.0};
  double z_max{0.0};
  double radius_m{0.3};
  Eigen::Vector3d bbox_size{0.5, 0.5, 0.5};
  size_t point_count{0};
  std::vector<DynamicCell> cells;
};

// 网格哈希加速的 2D/2.5D DBSCAN：作用于已完成静态差分与 SOR 的动态前景点云。
class DynamicClusterer
{
public:
  explicit DynamicClusterer(DbscanOptions options = {});

  std::vector<DynamicCluster> cluster(const DynamicCloud &foreground,
                                      double grid_resolution) const;

  const DbscanOptions &options() const
  {
    return options_;
  }

private:
  DbscanOptions options_;
};

} // namespace map_server
