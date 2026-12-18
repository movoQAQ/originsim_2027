#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>
#include <utility>

namespace topology_global_planner::grid
{
struct SearchROI
{
  int min_x{0};
  int min_y{0};
  int max_x{-1};
  int max_y{-1};
  // 可选预计算 Region Mask（全图尺寸，1 表示允许通行区域内）
  const std::vector<uint8_t> * region_mask{nullptr};

  bool hasBounds(int width, int height) const
  {
    return min_x >= 0 && min_y >= 0 && max_x >= min_x && max_y >= min_y &&
           max_x < width && max_y < height;
  }
};

struct EikonalWorkspace
{
  struct Entry
  {
    float value;
    int index;
    bool operator>(const Entry & other) const
    {
      if (value != other.value) {return value > other.value;}
      return index > other.index;
    }
  };
  std::vector<float> values;
  std::vector<uint8_t> accepted;
  std::vector<uint8_t> fixed;
  std::vector<Entry> heap;
};

struct EikonalField
{
  std::vector<float> values;
  size_t expansions{0}, updates{0}, reachable{0};
  double max_residual{0};
  bool complete{false};
};

// |grad T| = cost。数值内核始终按到达势值因果排序，不混入 A* 启发项。
// source >= 0 时只传播到起点及插值邻域，未确定的栅格保持 inf，complete 为 false。
// boundary 可提供精确亚栅格目标周围的局部 Dirichlet 边界值。
// roi 非空时仅在局部包围盒内初始化、传播与残差校验，配合 workspace 复用内存。
EikonalField propagateEikonal(int width, int height, double resolution,
  const std::vector<float> & costs, const std::vector<uint8_t> & traversable,
  int seed, const std::function<void()> & check_cancel,
  const std::vector<std::pair<int, float>> & boundary = {});
EikonalField propagateEikonal(int width, int height, double resolution,
  const std::vector<float> & costs, const std::vector<uint8_t> & traversable,
  int seed, const std::function<void()> & check_cancel,
  const std::vector<std::pair<int, float>> & boundary, int source,
  const SearchROI * roi = nullptr, EikonalWorkspace * workspace = nullptr);
}  // namespace topology_global_planner::grid
