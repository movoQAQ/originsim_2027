#include "map_server/dynamic_clusterer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace map_server
{
namespace
{
struct GridKey
{
  int x{0};
  int y{0};
  bool operator==(const GridKey &other) const
  {
    return x == other.x && y == other.y;
  }
};

struct GridKeyHash
{
  size_t operator()(const GridKey &k) const noexcept
  {
    return (static_cast<size_t>(static_cast<uint32_t>(k.x)) << 32) ^
           static_cast<size_t>(static_cast<uint32_t>(k.y));
  }
};
} // namespace

void DbscanOptions::validate() const
{
  for (double v : {eps_m, min_extent_m, max_extent_m, min_height_m, min_radius_m, max_radius_m,
                   max_z_gap_m})
  {
    if (!std::isfinite(v) || v < 0.0)
    {
      throw std::invalid_argument("Invalid DBSCAN parameter");
    }
  }
  if (eps_m <= 0.0 || min_points < 2 || max_extent_m < min_extent_m ||
      max_radius_m < min_radius_m || max_clusters == 0)
  {
    throw std::invalid_argument("Invalid DBSCAN bounds or cluster limits");
  }
}

DynamicClusterer::DynamicClusterer(DbscanOptions options) : options_(options)
{
  options_.validate();
}

std::vector<DynamicCluster> DynamicClusterer::cluster(const DynamicCloud &foreground,
                                                      double grid_resolution) const
{
  std::vector<DynamicCluster> results;
  if (foreground.size() < static_cast<size_t>(options_.min_points) ||
      !std::isfinite(grid_resolution) || grid_resolution <= 0.0)
  {
    return results;
  }

  const size_t n = foreground.size();
  const double inv_eps = 1.0 / options_.eps_m;
  const double eps_sq = options_.eps_m * options_.eps_m;

  std::unordered_map<GridKey, std::vector<size_t>, GridKeyHash> buckets;
  buckets.reserve(n / 2 + 16);
  std::vector<GridKey> keys(n);
  std::vector<uint8_t> valid_pt(n, 0);

  for (size_t i = 0; i < n; ++i)
  {
    const auto &p = foreground[i];
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
    {
      continue;
    }
    valid_pt[i] = 1;
    const GridKey key{static_cast<int>(std::floor(p.x * inv_eps)),
                      static_cast<int>(std::floor(p.y * inv_eps))};
    keys[i] = key;
    buckets[key].push_back(i);
  }

  const auto regionQuery = [&](size_t idx, std::vector<size_t> &neighbors)
  {
    neighbors.clear();
    const auto &p = foreground[idx];
    const auto &k = keys[idx];
    for (int dy = -1; dy <= 1; ++dy)
    {
      for (int dx = -1; dx <= 1; ++dx)
      {
        const auto it = buckets.find(GridKey{k.x + dx, k.y + dy});
        if (it == buckets.end())
        {
          continue;
        }
        for (size_t j : it->second)
        {
          const auto &q = foreground[j];
          const double ddx = static_cast<double>(p.x) - q.x;
          const double ddy = static_cast<double>(p.y) - q.y;
          if (ddx * ddx + ddy * ddy <= eps_sq &&
              std::abs(static_cast<double>(p.z) - q.z) <= options_.max_z_gap_m)
          {
            neighbors.push_back(j);
          }
        }
      }
    }
  };

  // 0 = unvisited, -1 = noise, >0 = cluster_id
  std::vector<int> labels(n, 0);
  int current_label = 0;
  std::vector<size_t> neighbors;
  std::vector<size_t> seed_neighbors;
  std::vector<size_t> queue;
  std::vector<size_t> members;

  for (size_t i = 0; i < n; ++i)
  {
    if (!valid_pt[i] || labels[i] != 0)
    {
      continue;
    }
    regionQuery(i, neighbors);
    if (static_cast<int>(neighbors.size()) < options_.min_points)
    {
      labels[i] = -1;
      continue;
    }
    if (results.size() >= options_.max_clusters)
    {
      break;
    }

    ++current_label;
    labels[i] = current_label;
    members.clear();
    members.push_back(i);
    queue.clear();
    for (size_t nb : neighbors)
    {
      if (nb != i)
      {
        queue.push_back(nb);
      }
    }

    for (size_t head = 0; head < queue.size(); ++head)
    {
      const size_t q = queue[head];
      if (labels[q] == -1)
      {
        labels[q] = current_label;
        members.push_back(q);
      }
      if (labels[q] != 0)
      {
        continue;
      }
      labels[q] = current_label;
      members.push_back(q);
      regionQuery(q, seed_neighbors);
      if (static_cast<int>(seed_neighbors.size()) >= options_.min_points)
      {
        for (size_t nb : seed_neighbors)
        {
          if (labels[nb] == 0 || labels[nb] == -1)
          {
            queue.push_back(nb);
          }
        }
      }
    }

    double min_x = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();
    double min_z = std::numeric_limits<double>::infinity();
    double max_z = -std::numeric_limits<double>::infinity();
    double sum_x = 0.0;
    double sum_y = 0.0;

    std::unordered_set<DynamicCell, DynamicCellHash> unique_cells;
    unique_cells.reserve(members.size());

    for (size_t idx : members)
    {
      const auto &p = foreground[idx];
      min_x = std::min(min_x, static_cast<double>(p.x));
      max_x = std::max(max_x, static_cast<double>(p.x));
      min_y = std::min(min_y, static_cast<double>(p.y));
      max_y = std::max(max_y, static_cast<double>(p.y));
      min_z = std::min(min_z, static_cast<double>(p.z));
      max_z = std::max(max_z, static_cast<double>(p.z));
      sum_x += p.x;
      sum_y += p.y;
      unique_cells.insert(DynamicCell{static_cast<int>(std::floor(p.x / grid_resolution)),
                                      static_cast<int>(std::floor(p.y / grid_resolution))});
    }

    const double size_x = max_x - min_x;
    const double size_y = max_y - min_y;
    const double size_z = max_z - min_z;
    const double max_xy = std::max(size_x, size_y);

    if (max_xy < options_.min_extent_m || max_xy > options_.max_extent_m ||
        size_z < options_.min_height_m)
    {
      continue;
    }

    DynamicCluster cluster;
    // 用包围盒中点与点云质心的混合中心，减轻激光单侧观测带来的重心偏移。
    const Eigen::Vector2d mean_xy(sum_x / static_cast<double>(members.size()),
                                  sum_y / static_cast<double>(members.size()));
    const Eigen::Vector2d box_xy(0.5 * (min_x + max_x), 0.5 * (min_y + max_y));
    cluster.center = 0.5 * (mean_xy + box_xy);
    cluster.z_min = min_z;
    cluster.z_max = max_z;
    cluster.bbox_size = Eigen::Vector3d(std::max(size_x, 0.25), std::max(size_y, 0.25),
                                        std::max(size_z, 0.25));
    const double half_diag = 0.5 * std::hypot(size_x, size_y);
    cluster.radius_m = std::clamp(half_diag, options_.min_radius_m, options_.max_radius_m);
    cluster.point_count = members.size();
    cluster.cells.assign(unique_cells.begin(), unique_cells.end());
    results.push_back(std::move(cluster));
  }

  return results;
}

} // namespace map_server
