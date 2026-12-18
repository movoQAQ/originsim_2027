#include "map_server/edt_2d.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/imgproc.hpp>
namespace map_server
{
DistanceGrid preciseEdt(const BinaryGrid &in)
{
  in.validate();
  DistanceGrid out{in.geometry, std::vector<float>(in.data.size(), std::hypot(in.geometry.width,
                                                                              in.geometry.height) *
                                                                       in.geometry.resolution)};
  if (std::any_of(in.data.begin(), in.data.end(), [](uint8_t v) { return v > 1; }))
    throw std::invalid_argument("Nonbinary obstacles");
  if (std::none_of(in.data.begin(), in.data.end(), [](uint8_t v) { return v == 1; }))
    return out;
  cv::Mat source(in.geometry.height, in.geometry.width, CV_8UC1);
  for (size_t i = 0; i < in.data.size(); ++i)
    source.data[i] = in.data[i] ? 0 : 255;
  cv::Mat distance;
  cv::distanceTransform(source, distance, cv::DIST_L2, cv::DIST_MASK_PRECISE);
  for (size_t i = 0; i < out.data.size(); ++i)
    out.data[i] = distance.ptr<float>()[i] * in.geometry.resolution;
  return out;
}

DistanceGrid preciseEdtWithStaticCache(const BinaryGrid &fused_obstacles,
                                       const BinaryGrid &static_obstacles,
                                       const DistanceGrid &static_edt,
                                       double exact_pad_m)
{
  fused_obstacles.validate();
  static_obstacles.validate();
  static_edt.validate();
  const auto &g = fused_obstacles.geometry;
  if (!(g == static_obstacles.geometry) || !(g == static_edt.geometry) ||
      !std::isfinite(exact_pad_m) || exact_pad_m < 0.0)
  {
    return preciseEdt(fused_obstacles);
  }

  const int width = static_cast<int>(g.width);
  const int height = static_cast<int>(g.height);
  int min_x = width, max_x = -1, min_y = height, max_y = -1;
  for (int y = 0; y < height; ++y)
  {
    const size_t row = static_cast<size_t>(y) * static_cast<size_t>(width);
    for (int x = 0; x < width; ++x)
    {
      const size_t idx = row + static_cast<size_t>(x);
      if (fused_obstacles.data[idx] && !static_obstacles.data[idx])
      {
        min_x = std::min(min_x, x);
        max_x = std::max(max_x, x);
        min_y = std::min(min_y, y);
        max_y = std::max(max_y, y);
      }
    }
  }

  // 无动态新增障碍时直接复用静态底图 EDT，零 OpenCV 耗时。
  if (max_x < min_x)
  {
    return static_edt;
  }

  const double res = g.resolution;
  const int pad_cells = static_cast<int>(std::ceil(exact_pad_m / res)) + 2;
  const int px0 = std::max(0, min_x - pad_cells);
  const int py0 = std::max(0, min_y - pad_cells);
  const int px1 = std::min(width - 1, max_x + pad_cells);
  const int py1 = std::min(height - 1, max_y + pad_cells);
  const int pw = px1 - px0 + 1;
  const int ph = py1 - py0 + 1;

  // 若动态区域已覆盖全图绝大部分，直接跑全图精确 EDT 更简单。
  if (static_cast<size_t>(pw) * static_cast<size_t>(ph) * 10 > g.size() * 7)
  {
    return preciseEdt(fused_obstacles);
  }

  cv::Mat patch_src(ph, pw, CV_8UC1, cv::Scalar(255));
  for (int y = py0; y <= py1; ++y)
  {
    const size_t row = static_cast<size_t>(y) * static_cast<size_t>(width);
    uint8_t *dst = patch_src.ptr<uint8_t>(y - py0);
    for (int x = px0; x <= px1; ++x)
    {
      const size_t idx = row + static_cast<size_t>(x);
      if (fused_obstacles.data[idx] && !static_obstacles.data[idx])
      {
        dst[x - px0] = 0;
      }
    }
  }

  cv::Mat patch_dist;
  cv::distanceTransform(patch_src, patch_dist, cv::DIST_L2, cv::DIST_MASK_PRECISE);

  DistanceGrid out = static_edt;
  const float res_f = static_cast<float>(res);

  // 局部精确窗口内：min(EDT_static, EDT_dynamic) 与全图 EDT 数学严格等价。
  for (int y = py0; y <= py1; ++y)
  {
    const size_t row = static_cast<size_t>(y) * static_cast<size_t>(width);
    const float *src = patch_dist.ptr<float>(y - py0);
    for (int x = px0; x <= px1; ++x)
    {
      const size_t idx = row + static_cast<size_t>(x);
      const float d_dyn = src[x - px0] * res_f;
      if (d_dyn < out.data[idx])
      {
        out.data[idx] = d_dyn;
      }
    }
  }

  // 窗口外以到动态障碍 AABB 的欧氏距离作保守下界，保证 edtSafe 绝不会误放行。
  const float pad_f = static_cast<float>(exact_pad_m);
  for (int y = 0; y < height; ++y)
  {
    const bool y_in = (y >= py0 && y <= py1);
    const int dy = (y < min_y) ? (min_y - y) : ((y > max_y) ? (y - max_y) : 0);
    const size_t row = static_cast<size_t>(y) * static_cast<size_t>(width);
    for (int x = 0; x < width; ++x)
    {
      if (y_in && x >= px0 && x <= px1)
      {
        x = px1;
        continue;
      }
      const size_t idx = row + static_cast<size_t>(x);
      if (out.data[idx] <= pad_f)
      {
        continue;
      }
      const int dx = (x < min_x) ? (min_x - x) : ((x > max_x) ? (x - max_x) : 0);
      const float lb = std::hypot(static_cast<float>(dx), static_cast<float>(dy)) * res_f;
      if (lb < out.data[idx])
      {
        out.data[idx] = lb;
      }
    }
  }

  return out;
}
} // namespace map_server
