#include "topology_global_planner/grid/eikonal_field.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>

namespace topology_global_planner::grid
{
namespace
{
constexpr float INF = std::numeric_limits<float>::infinity();

float upwind(double a, double b, double step)
{
  if (a > b) {std::swap(a, b);}
  if (!std::isfinite(a)) {return INF;}
  if (!std::isfinite(b) || b - a >= step) {return a + step;}
  // 单调一阶 Godunov 上风格式，选择满足 T >= max(a,b) 的二次方程根。
  return 0.5 * (a + b + std::sqrt(std::max(0.0, 2 * step * step - (a - b) * (a - b))));
}
}  // namespace

EikonalField propagateEikonal(int width, int height, double resolution,
  const std::vector<float> & costs, const std::vector<uint8_t> & traversable,
  int seed, const std::function<void()> & check_cancel,
  const std::vector<std::pair<int, float>> & boundary)
{
  return propagateEikonal(width, height, resolution, costs, traversable, seed, check_cancel,
    boundary, -1);
}

EikonalField propagateEikonal(int width, int height, double resolution,
  const std::vector<float> & costs, const std::vector<uint8_t> & traversable,
  int seed, const std::function<void()> & check_cancel,
  const std::vector<std::pair<int, float>> & boundary, int source,
  const SearchROI * roi, EikonalWorkspace * workspace)
{
  const size_t count = static_cast<size_t>(width) * height;
  if (width < 1 || height < 1 || count > 100000000 || costs.size() != count ||
    traversable.size() != count || seed < 0 || seed >= static_cast<int>(count) ||
    !traversable[seed] || source < -1 || source >= static_cast<int>(count) ||
    !std::isfinite(resolution) || resolution <= 0)
  {throw std::invalid_argument("Invalid Eikonal input");}

  const bool use_roi = roi != nullptr && roi->hasBounds(width, height);
  const int x0 = use_roi ? roi->min_x : 0;
  const int y0 = use_roi ? roi->min_y : 0;
  const int x1 = use_roi ? roi->max_x : (width - 1);
  const int y1 = use_roi ? roi->max_y : (height - 1);
  const int pad_x0 = std::max(0, x0 - 1);
  const int pad_y0 = std::max(0, y0 - 1);
  const int pad_x1 = std::min(width - 1, x1 + 1);
  const int pad_y1 = std::min(height - 1, y1 + 1);

  float max_cost = 0;
  size_t check_counter = 0;
  for (int y = y0; y <= y1; ++y) {
    const size_t row = static_cast<size_t>(y) * width;
    for (int x = x0; x <= x1; ++x) {
      if ((check_counter++ & 1023) == 0) {check_cancel();}
      const size_t i = row + static_cast<size_t>(x);
      if (!std::isfinite(costs[i]) || costs[i] <= 0)
      {throw std::invalid_argument("Eikonal costs must be finite and positive");}
      if (traversable[i]) {max_cost = std::max(max_cost, costs[i]);}
    }
  }

  EikonalWorkspace local_ws;
  EikonalWorkspace & ws = workspace ? *workspace : local_ws;
  if (ws.values.size() != count) {
    ws.values.assign(count, INF);
    ws.accepted.assign(count, 0);
    ws.fixed.assign(count, 0);
  } else {
    // 仅重置局部 ROI 及 1 格护栏，避免每次重规划清零 175k 全图。
    for (int y = pad_y0; y <= pad_y1; ++y) {
      const size_t row = static_cast<size_t>(y) * width;
      std::fill(ws.values.begin() + row + pad_x0, ws.values.begin() + row + pad_x1 + 1, INF);
      std::fill(ws.accepted.begin() + row + pad_x0, ws.accepted.begin() + row + pad_x1 + 1, 0);
      std::fill(ws.fixed.begin() + row + pad_x0, ws.fixed.begin() + row + pad_x1 + 1, 0);
    }
  }
  ws.heap.clear();

  EikonalField result;
  auto & values = ws.values;
  auto & accepted = ws.accepted;
  auto & fixed = ws.fixed;
  auto & heap = ws.heap;
  const auto heap_cmp = std::greater<EikonalWorkspace::Entry>{};
  const auto push_heap = [&](float v, int idx) {
      heap.push_back({v, idx});
      std::push_heap(heap.begin(), heap.end(), heap_cmp);
    };
  const auto pop_heap = [&]() {
      std::pop_heap(heap.begin(), heap.end(), heap_cmp);
      auto e = heap.back();
      heap.pop_back();
      return e;
    };

  const auto neighbors = [&](int i, auto visit) {
      const int x = i % width, y = i / width;
      if (x > x0) {visit(i - 1);}
      if (x < x1) {visit(i + 1);}
      if (y > y0) {visit(i - width);}
      if (y < y1) {visit(i + width);}
    };
  const auto update = [&](int i, bool causal) {
      const int x = i % width, y = i / width;
      const auto at = [&](int j) {
          return traversable[j] && (!causal || accepted[j]) ? values[j] : INF;
        };
      const float a = std::min(x > x0 ? at(i - 1) : INF, x < x1 ? at(i + 1) : INF);
      const float b = std::min(y > y0 ? at(i - width) : INF, y < y1 ? at(i + width) : INF);
      return upwind(a, b, resolution * costs[i]);
    };
  const auto initialize = [&](int i, float value) {
      const int x = i % width, y = i / width;
      if (i < 0 || i >= static_cast<int>(count) || x < x0 || x > x1 || y < y0 || y > y1 ||
        !traversable[i] || !std::isfinite(value) || value < 0)
      {throw std::invalid_argument("Invalid Eikonal boundary");}
      if (fixed[i] && value >= values[i]) {return;}
      values[i] = value; fixed[i] = 1;
      push_heap(value, i);
    };
  if (boundary.empty()) {initialize(seed, 0);}
  else {for (const auto & entry : boundary) {initialize(entry.first, entry.second);}}
  // 只在起点势值确定后截断。为中点积分、双线性插值和中心差分预留邻域。
  double cutoff = INF;
  while (!heap.empty()) {
    if (heap.front().value > cutoff) {break;}
    if ((result.expansions++ & 255) == 0) {check_cancel();}
    const auto entry = pop_heap();
    const int i = entry.index;
    if (entry.value != values[i] || accepted[i]) {continue;}
    accepted[i] = 1;
    if (i == source) {cutoff = entry.value + 8.0 * resolution * max_cost;}
    neighbors(i, [&](int next) {
      if (!traversable[next] || fixed[next] || accepted[next]) {return;}
      const float value = update(next, true);
      if (value < values[next]) {
        values[next] = value;
        ++result.updates;
        push_heap(value, next);
      }
    });
  }
  result.complete = heap.empty();
  // 丢弃前沿的试探值，只有已经确定的值可以用于残差检查和梯度提取。
  if (!result.complete) {
    check_counter = 0;
    for (int y = y0; y <= y1; ++y) {
      const size_t row = static_cast<size_t>(y) * width;
      for (int x = x0; x <= x1; ++x) {
        if ((check_counter++ & 1023) == 0) {check_cancel();}
        const size_t i = row + static_cast<size_t>(x);
        if (!accepted[i]) {values[i] = INF;}
      }
    }
  }
  // 完整性包含局部离散方程残差；不可达格保留 inf，禁止伪造可插值的自由势值。
  check_counter = 0;
  for (int y = y0; y <= y1; ++y) {
    const size_t row = static_cast<size_t>(y) * width;
    for (int x = x0; x <= x1; ++x) {
      if ((check_counter++ & 1023) == 0) {check_cancel();}
      const size_t i = row + static_cast<size_t>(x);
      if (!traversable[i] || !std::isfinite(values[i])) {continue;}
      ++result.reachable;
      if (fixed[i]) {continue;}
      const double residual = std::abs(values[i] - update(static_cast<int>(i), false));
      result.max_residual = std::max(result.max_residual, residual);
      if (residual > 1e-4 * std::max(1.0f, values[i]))
      {throw std::runtime_error("Eikonal field did not converge");}
    }
  }
  check_cancel();
  if (workspace) {
    // 借出已分配数组给调用方（调用方用完可 swap 归还），无新堆分配。
    result.values.swap(ws.values);
  } else {
    result.values = std::move(ws.values);
  }
  return result;
}
}  // namespace topology_global_planner::grid
