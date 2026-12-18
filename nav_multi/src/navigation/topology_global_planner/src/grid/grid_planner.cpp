#include "topology_global_planner/grid/grid_planner.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <vector>

#include "map_server/distance_field.hpp"
#include "topology_global_planner/grid/eikonal_field.hpp"
#include "topology_global_planner/topology_plan.hpp"

namespace topology_global_planner::grid
{
namespace
{
using Clock = std::chrono::steady_clock;
constexpr float INF = std::numeric_limits<float>::infinity();
struct Point {double x, y;};
double squared(double x) {return x * x;}
double distance(Point a, Point b) {return std::hypot(a.x - b.x, a.y - b.y);}
double pointSegmentSquared(Point p, Point a, Point b)
{
  const double norm = squared(b.x - a.x) + squared(b.y - a.y);
  const double t = norm > 0 ? std::clamp(((p.x - a.x) * (b.x - a.x) +
    (p.y - a.y) * (b.y - a.y)) / norm, 0.0, 1.0) : 0;
  return squared(p.x - a.x - t * (b.x - a.x)) + squared(p.y - a.y - t * (b.y - a.y));
}


// 线段与闭矩形的距离，精确覆盖擦角和短于采样间隔的障碍
double rectangleDistanceSquared(Point a, Point b, double x, double y, double resolution)
{
  double first = 0, last = 1;
  bool intersects = true;
  for (const auto & axis : {std::array<double, 3>{a.x, b.x - a.x, x},
    std::array<double, 3>{a.y, b.y - a.y, y}})
  {
    if (std::abs(axis[1]) < 1e-15) {
      if (axis[0] < axis[2] || axis[0] > axis[2] + resolution) {intersects = false;}
    } else {
      double lo = (axis[2] - axis[0]) / axis[1];
      double hi = (axis[2] + resolution - axis[0]) / axis[1];
      if (lo > hi) {std::swap(lo, hi);}
      first = std::max(first, lo); last = std::min(last, hi);
    }
  }
  if (intersects && first <= last) {return 0;}
  const auto point_box = [&](Point p) {
      return squared(std::max({x - p.x, 0.0, p.x - x - resolution})) +
        squared(std::max({y - p.y, 0.0, p.y - y - resolution}));
    };
  double result = std::min(point_box(a), point_box(b));
  for (const auto corner : {Point{x, y}, Point{x + resolution, y},
    Point{x, y + resolution}, Point{x + resolution, y + resolution}})
  {result = std::min(result, pointSegmentSquared(corner, a, b));}
  return result;
}


class SnapshotGeometry
{
public:
  SnapshotGeometry(
    const map_server::MapView & map, double /*clearance*/)
  : map_(map), field_(map.derivedMaps()), width(map.geometry().width),
    height(map.geometry().height), resolution(map.geometry().resolution) {}

  bool cellBlocked(int i) const
  {
    return field_->collision_mask.data[i] != 0 || field_->distance_field.data[i] <= 0.0f;
  }

  int cell(Point p) const
  {
    unsigned int x, y;
    return map_.worldToCell(p.x, p.y, x, y) ? static_cast<int>(y * width + x) : -1;
  }

  Point center(int i) const
  {
    Point p;
    const auto center = map_.geometry().center(i);
    p.x = center.x(); p.y = center.y();
    return p;
  }

  bool pointAllowed(Point p) const
  {
    const int i = cell(p);
    if (i < 0 || cellBlocked(i) ||
      field_->fused_obstacles.data[i] != 0) {return false;}
    const double r = field_->robot_radius_m;
    return p.x - r >= map_.geometry().origin_x && p.y - r >= map_.geometry().origin_y &&
      p.x + r < map_.geometry().origin_x + width * resolution &&
      p.y + r < map_.geometry().origin_y + height * resolution;
  }

  bool edgeAllowed(Point a, Point b) const
  {
    if (!pointAllowed(a) || !pointAllowed(b)) {return false;}
    const double radius = field_->robot_radius_m;
    const int x0 = std::max(0, static_cast<int>(std::floor(
      (std::min(a.x, b.x) - radius - map_.geometry().origin_x) / resolution)));
    const int y0 = std::max(0, static_cast<int>(std::floor(
      (std::min(a.y, b.y) - radius - map_.geometry().origin_y) / resolution)));
    const int x1 = std::min(width - 1, static_cast<int>(std::floor(
      (std::max(a.x, b.x) + radius - map_.geometry().origin_x) / resolution)));
    const int y1 = std::min(height - 1, static_cast<int>(std::floor(
      (std::max(a.y, b.y) + radius - map_.geometry().origin_y) / resolution)));
    for (int y = y0; y <= y1; ++y) {
      for (int x = x0; x <= x1; ++x) {
        const int i = y * width + x;
        const auto raw = field_->fused_obstacles.data[i];
        if (raw == 0 && !cellBlocked(i)) {continue;}
        const double d2 = rectangleDistanceSquared(a, b, map_.geometry().origin_x + x * resolution,
          map_.geometry().origin_y + y * resolution, resolution);
        // 车体半径只施加到未膨胀原始障碍；253 硬掩码只检查中心线。
        if (d2 <= 1e-20 || (raw != 0 && d2 <= radius * radius))
        {return false;}
      }
    }
    return true;
  }

  bool pathAllowed(const nav_msgs::msg::Path & path, const std::function<void()> & check) const
  {
    if (path.poses.empty()) {return false;}
    Point previous{path.poses.front().pose.position.x, path.poses.front().pose.position.y};
    for (const auto & pose : path.poses) {
      check();
      Point p{pose.pose.position.x, pose.pose.position.y};
      if (!edgeAllowed(previous, p)) {return false;}
      previous = p;
    }
    return true;
  }
  const map_server::MapView & map_;
  std::shared_ptr<const map_server::DerivedMaps> field_;
  int width, height;
  double resolution;
};

struct IncompleteStencil {};
struct PotentialView
{
  const EikonalField & field;
  const std::vector<uint8_t> & walkable;
};

struct FieldSample {double value{0}; Point gradient{0, 0};};

// 与旧 NavFn 相同的梯度节点插值思路；屏蔽障碍/不可达节点，禁止 inf 参与运算
bool samplePotential(
  const SnapshotGeometry & geometry, 
  const PotentialView & potential,
  Point point, 
  FieldSample & result)
{
  if (geometry.cell(point) < 0) {return false;}
  const double ux = (point.x - geometry.map_.geometry().origin_x) / geometry.resolution - 0.5;
  const double uy = (point.y - geometry.map_.geometry().origin_y) / geometry.resolution - 0.5;
  const double cx = std::clamp(ux, 0.0, static_cast<double>(geometry.width - 1));
  const double cy = std::clamp(uy, 0.0, static_cast<double>(geometry.height - 1));
  const int x0 = std::floor(cx), y0 = std::floor(cy);
  double weight_sum = 0;
  result = {};
  const auto at = [&](int x, int y) -> double {
      if (x < 0 || y < 0 || x >= geometry.width || y >= geometry.height) {return INF;}
      const int i = y * geometry.width + x;
      const float value = potential.field.values[i];
      // 障碍另一侧的相邻格可能要绕很远才能到达，不能把未传播的格当成障碍。
      if (!potential.field.complete && !std::isfinite(value) && potential.walkable[i]) {
        throw IncompleteStencil{};
      }
      return value;
    };
  for (int dy = 0; dy <= 1; ++dy) {
    for (int dx = 0; dx <= 1; ++dx) {
      const int x = std::min(x0 + dx, geometry.width - 1);
      const int y = std::min(y0 + dy, geometry.height - 1);
      const double value = at(x, y);
      const double weight = (dx ? cx - x0 : 1 - cx + x0) * (dy ? cy - y0 : 1 - cy + y0);
      if (!std::isfinite(value) || weight <= 0) {continue;}
      const auto derivative = [&](double low, double high) {
          if (std::isfinite(low) && std::isfinite(high)) {return 0.5 * (high - low);}
          if (std::isfinite(high)) {return high - value;}
          if (std::isfinite(low)) {return value - low;}
          return 0.0;
        };
      Point gradient{derivative(at(x - 1, y), at(x + 1, y)),
        derivative(at(x, y - 1), at(x, y + 1))};
      const double norm = std::hypot(gradient.x, gradient.y);
      if (norm > 1e-12) {gradient.x /= norm; gradient.y /= norm;}
      result.value += weight * value;
      result.gradient.x += weight * gradient.x;
      result.gradient.y += weight * gradient.y;
      weight_sum += weight;
    }
  }
  if (weight_sum <= 1e-12) {return false;}
  result.value /= weight_sum;
  result.gradient.x /= weight_sum; result.gradient.y /= weight_sum;
  return std::isfinite(result.value) && std::isfinite(result.gradient.x) &&
    std::isfinite(result.gradient.y);
}

nav_msgs::msg::Path extractGradient(
  const SnapshotGeometry & geometry,
  const PotentialView & potential,
  Point start, 
  Point goal, 
  const std_msgs::msg::Header & header,
  const std::function<void()> & check, 
  std::string & failure, 
  size_t & projected)
{
  nav_msgs::msg::Path path;
  path.header = header;
  const auto append = [&](Point p) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = header; pose.pose.orientation.w = 1;
      pose.pose.position.x = p.x; pose.pose.position.y = p.y;
      path.poses.push_back(pose);
    };
  append(start);
  Point current = start;
  const size_t limit = potential.field.values.size() * 8;
  for (size_t iteration = 0; iteration < limit; ++iteration) {
    check();
    if (distance(current, goal) <= 0.6 * geometry.resolution && geometry.edgeAllowed(current, goal)) {
      if (distance(current, goal) > 1e-10) {append(goal);}
      return path;
    }
    FieldSample sample;
    if (!samplePotential(geometry, potential, current, sample)) {failure = "当前位置周围没有有效的势场插值数据"; break;}
    const double norm = std::hypot(sample.gradient.x, sample.gradient.y);
    if (norm < 1e-10) {failure = "当前位置的导航梯度为零，无法确定前进方向"; break;}
    Point direction{-sample.gradient.x / norm, -sample.gradient.y / norm};
    // 中点积分减小特征线转弯处的一阶步进误差；仍由同一势场提供方向。
    const Point midpoint{current.x + 0.25 * geometry.resolution * direction.x,
      current.y + 0.25 * geometry.resolution * direction.y};
    FieldSample middle;
    if (samplePotential(geometry, potential, midpoint, middle)) {
      const double middle_norm = std::hypot(middle.gradient.x, middle.gradient.y);
      if (middle_norm > 1e-10) {direction = {-middle.gradient.x / middle_norm, -middle.gradient.y / middle_norm};}
    }
    bool advanced = false;
    // 先沿连续梯度推进；边界附近在局部可行方向上投影，始终要求势值下降。
    for (int reduction = 0; reduction < 5 && !advanced; ++reduction) {
      const double step = std::ldexp(0.5 * geometry.resolution, -reduction);
      for (double angle : {0.0, 0.13, -0.13, 0.26, -0.26, 0.52, -0.52, 0.79, -0.79, 1.05, -1.05, 1.57, -1.57}) {
        Point candidate{current.x + step * (std::cos(angle) * direction.x - std::sin(angle) * direction.y),
          current.y + step * (std::sin(angle) * direction.x + std::cos(angle) * direction.y)};
        FieldSample next;
        if (!geometry.edgeAllowed(current, candidate) ||
          !samplePotential(geometry, potential, candidate, next) ||
          next.value >= sample.value - 1e-5 * step) {continue;}
        if (angle != 0) {++projected;}
        current = candidate; append(current); advanced = true;
        break;
      }
    }
    if (!advanced) {failure = "找不到既降低势值又不碰撞的前进方向"; break;}
    if (path.poses.size() > 16) {
      const auto & old = path.poses[path.poses.size() - 16].pose.position;
      if (distance(current, {old.x, old.y}) < 0.02 * geometry.resolution)
      {failure = "路径提取在局部停滞，无法继续前进"; break;}
    }
  }
  if (failure.empty()) {failure = "连续路径提取超过允许步数";}
  return nav_msgs::msg::Path();
}
}  // namespace

// 地图快照和几何视图一起拥有，确保逐段复用时引用始终有效。
struct GridPlanner::PreparedMap
{
  PreparedMap(
    const map_server::MapView & snapshot, 
    double clearance,
    const std::function<void()> & check)
  : map(snapshot), geometry(map, clearance)
  {
    const auto field = map.derivedMaps();
    const size_t count = map.geometry().size();
    costs.resize(count);
    walkable.assign(count, 0);
    
    for (size_t i = 0; i < count; ++i) {
      if ((i & 1023) == 0) {
        check();
      }
      
      const float d = field->distance_field.data[i];
      
      if (!std::isfinite(d) || d < 0) {
        throw std::runtime_error("距离场含无效或负数距离，拒绝用于搜索");
      }
      
      // 硬掩码与软代价独立；不可通行格不参与传播，仍提供有限的占位代价。
      const float cost = field->costmap.data[i];
      costs[i] = std::isfinite(cost) ? cost : 1.0f;
      const auto p = geometry.center(i);
      // EDT 至最近障碍格心的距离减去半格对角线，是到障碍格的距离下界。
      // 只对不能由该下界证明安全的格心进行逐格几何检查。
      const double bound = field->robot_radius_m + geometry.resolution * std::sqrt(0.5);
      walkable[i] = geometry.pointAllowed(p) &&
        (d > bound + 1e-6 || geometry.edgeAllowed(p, p));
    }
  }

  map_server::MapView map;
  SnapshotGeometry geometry;
  std::vector<float> costs;
  std::vector<uint8_t> walkable;
};

struct GridPlanner::SearchBuffers
{
  struct Entry
  {
    float priority, value;
    int index;
    bool operator>(const Entry & other) const {return priority > other.priority;}
  };
  std::vector<float> potential;
  std::vector<uint8_t> closed;
  std::vector<Entry> open_heap;
  std::vector<float> roi_costs;
  std::vector<uint8_t> roi_walkable;
  EikonalWorkspace eikonal;
};

GridPlanner::~GridPlanner() = default;

void GridPlanner::beginRequest()
{
  endRequest();
  request_map_ = std::make_unique<map_server::MapView>(*costmap_);
}

void GridPlanner::endRequest()
{
  prepared_.reset();
  request_map_.reset();
}

GridPlanner::GridPlanner(map_server::MapView * costmap, const std::string & global_frame,
  rclcpp::Clock::SharedPtr clock, Options options)
: costmap_(costmap), global_frame_(global_frame), clock_(std::move(clock)), options_(options),
  buffers_(std::make_unique<SearchBuffers>())
{
  if (!costmap_ || !clock_ || global_frame_.empty() ||
    !std::isfinite(options_.tolerance) || options_.tolerance < 0)
  {throw std::invalid_argument("栅格规划参数无效");}
  if (options_.allow_unknown)
  {throw std::invalid_argument("不允许穿越未知区域：后端碰撞地图将未知区域视为不可通行");}
}

nav_msgs::msg::Path GridPlanner::plan(const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal, GoalPolicy policy,
  std::function<bool()> cancelled, PathValidator topology_valid, const SearchROI * roi)
{
  const auto began = Clock::now();
  const auto ms = [](Clock::time_point time) {
      return std::chrono::duration<double, std::milli>(Clock::now() - time).count();
    };
  diagnostics_ = PlanningDiagnostics();
  // 独立调用在返回或异常时释放；分段调用由顶层请求作用域负责释放。
  struct StandaloneScope
  {
    GridPlanner & planner;
    bool standalone;
    ~StandaloneScope() {if (standalone) {planner.endRequest();}}
  } scope{*this, !request_map_};
  const auto check = [&]() {
      if (cancelled && cancelled()) {
        throw PlanningError(PlanningErrorKind::CANCELLED, "规划任务已撤销");
      }
    };
  check();
  if (start.header.frame_id != global_frame_ || goal.header.frame_id != global_frame_)
  {throw std::invalid_argument("栅格规划的起点或目标点坐标系与地图不一致");}
  if (!request_map_) {prepared_.reset();}
  const auto & snapshot = request_map_ ? *request_map_ : *costmap_;
  const auto field = snapshot.derivedMaps();
  if (!snapshot.ready() || !field) {
    throw PlanningError(PlanningErrorKind::MAP_UNAVAILABLE, "缺少与当前地图配套的浮点距离场");
  }
  const auto & dimensions = snapshot.geometry();
  const size_t count = dimensions.size();
  const int width = static_cast<int>(dimensions.width);
  const int height = static_cast<int>(dimensions.height);
  if (width < 3 || height < 3 ||
    field->distance_field.data.size() != count || field->fused_obstacles.data.size() != count)
  {
    throw PlanningError(PlanningErrorKind::MAP_UNAVAILABLE, "当前地图快照的尺寸或距离场数据无效");
  }
  Point begin{start.pose.position.x, start.pose.position.y};
  Point end{goal.pose.position.x, goal.pose.position.y};
  const auto cell = [&](Point point) {
      unsigned int x, y;
      return snapshot.worldToCell(point.x, point.y, x, y) ?
        static_cast<int>(y * dimensions.width + x) : -1;
    };
  const int source = cell(begin), target = cell(end);
  if (source < 0 || target < 0) {
    throw PlanningError(PlanningErrorKind::OUTSIDE_REGION, "起点或目标点超出地图范围");
  }

  const bool use_roi = roi != nullptr && roi->hasBounds(width, height);
  const int roi_x0 = use_roi ? roi->min_x : 0;
  const int roi_y0 = use_roi ? roi->min_y : 0;
  const int roi_x1 = use_roi ? roi->max_x : (width - 1);
  const int roi_y1 = use_roi ? roi->max_y : (height - 1);
  const int pad_x0 = std::max(0, roi_x0 - 1);
  const int pad_y0 = std::max(0, roi_y0 - 1);
  const int pad_x1 = std::min(width - 1, roi_x1 + 1);
  const int pad_y1 = std::min(height - 1, roi_y1 + 1);

  const bool has_region_mask =
    roi != nullptr && roi->region_mask != nullptr && roi->region_mask->size() == count;

  // 若启用 ROI（Region Mask ∩ 局部窗口），只准备 ROI 内格点，避免遍历全图 175k 格点；
  // 边缘保留全局 EDT 与原始轮廓检查，绝不在裁剪边界伪造自由空间。
  std::unique_ptr<SnapshotGeometry> local_geom;
  const SnapshotGeometry * geom_ptr = nullptr;
  const std::vector<float> * costs_ptr = nullptr;
  const std::vector<uint8_t> * walkable_ptr = nullptr;

  if (use_roi || has_region_mask) {
    local_geom = std::make_unique<SnapshotGeometry>(snapshot, options_.clearance_radius);
    geom_ptr = local_geom.get();
    if (buffers_->roi_costs.size() != count) {
      buffers_->roi_costs.assign(count, 1.0f);
      buffers_->roi_walkable.assign(count, 0);
    } else {
      // 清零 1 格护栏与 ROI 区域 walkable，防止跨调用残留旧可通行标记。
      for (int y = pad_y0; y <= pad_y1; ++y) {
        const size_t row = static_cast<size_t>(y) * width;
        std::fill(buffers_->roi_walkable.begin() + row + pad_x0,
          buffers_->roi_walkable.begin() + row + pad_x1 + 1, 0);
      }
    }
    const double bound = field->robot_radius_m + local_geom->resolution * std::sqrt(0.5);
    size_t scanned = 0;
    for (int y = roi_y0; y <= roi_y1; ++y) {
      const size_t row = static_cast<size_t>(y) * width;
      for (int x = roi_x0; x <= roi_x1; ++x) {
        if ((scanned++ & 1023) == 0) {check();}
        const size_t i = row + static_cast<size_t>(x);
        const float d = field->distance_field.data[i];
        if (!std::isfinite(d) || d < 0) {
          throw std::runtime_error("距离场含无效或负数距离，拒绝用于搜索");
        }
        const float cost = field->costmap.data[i];
        buffers_->roi_costs[i] = std::isfinite(cost) ? cost : 1.0f;
        if (has_region_mask && (*roi->region_mask)[i] == 0) {
          buffers_->roi_walkable[i] = 0;
          continue;
        }
        const auto p = local_geom->center(static_cast<int>(i));
        buffers_->roi_walkable[i] = local_geom->pointAllowed(p) &&
          (d > bound + 1e-6 || local_geom->edgeAllowed(p, p));
      }
    }
    costs_ptr = &buffers_->roi_costs;
    walkable_ptr = &buffers_->roi_walkable;
  } else {
    if (!prepared_) {
      prepared_ = std::make_unique<PreparedMap>(snapshot, options_.clearance_radius, check);
    }
    geom_ptr = &prepared_->geometry;
    costs_ptr = &prepared_->costs;
    walkable_ptr = &prepared_->walkable;
  }

  const auto & geometry = *geom_ptr;
  const auto & map = snapshot;
  const auto & costs = *costs_ptr;
  const auto & walkable = *walkable_ptr;

  // 复用搜索工作缓冲区并仅重置 ROI 内单元格，避免每次规划重新分配 175k 数组。
  if (buffers_->potential.size() != count) {
    buffers_->potential.assign(count, INF);
    buffers_->closed.assign(count, 0);
  } else {
    for (int y = roi_y0; y <= roi_y1; ++y) {
      const size_t row = static_cast<size_t>(y) * width;
      std::fill(buffers_->potential.begin() + row + roi_x0,
        buffers_->potential.begin() + row + roi_x1 + 1, INF);
      std::fill(buffers_->closed.begin() + row + roi_x0,
        buffers_->closed.begin() + row + roi_x1 + 1, 0);
    }
  }
  auto & potential = buffers_->potential;
  auto & closed = buffers_->closed;

  const int sx = source % width, sy = source / width;
  if (sx < roi_x0 || sx > roi_x1 || sy < roi_y0 || sy > roi_y1 ||
      !walkable[source] || !geometry.edgeAllowed(begin, geometry.center(source)))
  {throw StartBlocked(start);}
  const double tolerance = policy == GoalPolicy::EXACT ? 0 : options_.tolerance;
  const int tx = target % width, ty = target / width;
  if (tolerance == 0 && (tx < roi_x0 || tx > roi_x1 || ty < roi_y0 || ty > roi_y1 ||
      !walkable[target] || !geometry.edgeAllowed(geometry.center(target), end)))
  {
    throw PlanningError(
      PlanningErrorKind::GOAL_UNREACHABLE, "精确目标点被占用，或目标周围没有足够空间容纳车体");
  }
  std_msgs::msg::Header header;
  header.frame_id = global_frame_; header.stamp = clock_->now();
  const auto make_path = [&](const std::vector<Point> & points) {
      nav_msgs::msg::Path path; path.header = header;
      for (Point p : points) {
        if (!path.poses.empty()) {
          const auto & last = path.poses.back().pose.position;
          if (distance(p, {last.x, last.y}) < 1e-10) {continue;}
        }
        auto pose = start; pose.header = header;
        pose.pose.position.x = p.x; pose.pose.position.y = p.y;
        path.poses.push_back(pose);
      }
      return path;
    };
  const auto valid = [&](const nav_msgs::msg::Path & path) {
      check();
      return geometry.pathAllowed(path, check) && (!topology_valid || topology_valid(path));
    };
  if (distance(begin, end) < 1e-12) {
    auto path = make_path({begin});
    if (!valid(path)) {throw std::runtime_error("起终点重合，但该位置不满足拓扑或车体净空要求");}
    if (!options_.use_final_approach_orientation) {path.poses.back().pose.orientation = goal.pose.orientation;}
    diagnostics_.extraction = "coincident";
    return path;
  }

  buffers_->open_heap.clear();
  auto & open_heap = buffers_->open_heap;
  const auto heap_cmp = std::greater<SearchBuffers::Entry>{};
  const auto push_open = [&](float prio, float val, int idx) {
      open_heap.push_back({prio, val, idx});
      std::push_heap(open_heap.begin(), open_heap.end(), heap_cmp);
    };
  const auto pop_open = [&]() {
      std::pop_heap(open_heap.begin(), open_heap.end(), heap_cmp);
      auto e = open_heap.back();
      open_heap.pop_back();
      return e;
    };
  const auto heuristic = [&](int i) -> float {
      return options_.use_astar ? geometry.resolution *
        std::hypot(i % width - target % width, i / width - target / width) : 0;
    };
  // 八邻域 Dijkstra/A* 仅确定可达目标；路径统一由连续 Eikonal 势场提取。
  potential[source] = 0; push_open(heuristic(source), 0, source);
  size_t expanded = 0;
  while (!open_heap.empty()) {
    if ((expanded++ & 255) == 0) {check();}
    const auto current = pop_open();
    const int i = current.index;
    if (closed[i] || current.value != potential[i]) {continue;}
    closed[i] = 1;
    if (i == target && walkable[target]) {break;}
    const int x = i % width, y = i / width;
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if ((!dx && !dy) || x + dx < roi_x0 || x + dx > roi_x1 ||
            y + dy < roi_y0 || y + dy > roi_y1) {continue;}
        const int next = i + dy * width + dx;
        if (!walkable[next] || closed[next] ||
          (dx && dy && (!walkable[i + dx] || !walkable[i + dy * width]))) {continue;}
        const float candidate = potential[i] + geometry.resolution * (dx && dy ? std::sqrt(2.0) : 1.0) *
          0.5f * (costs[i] + costs[next]);
        if (candidate < potential[next]) {
          potential[next] = candidate;
          push_open(candidate + heuristic(next), candidate, next);
        }
      }
    }
  }
  int selected = walkable[target] && closed[target] &&
    geometry.edgeAllowed(geometry.center(target), end) ? target : -1;
  if (selected < 0 && tolerance > 0) {
    double best_distance = INF;
    size_t scan_i = 0;
    for (int y = roi_y0; y <= roi_y1; ++y) {
      const size_t row = static_cast<size_t>(y) * width;
      for (int x = roi_x0; x <= roi_x1; ++x) {
        if ((scan_i++ & 1023) == 0) {check();}
        const size_t i = row + static_cast<size_t>(x);
        if (!walkable[i] || !closed[i]) {continue;}
        const auto p = geometry.center(static_cast<int>(i));
        const double error = distance(p, {goal.pose.position.x, goal.pose.position.y});
        if (error <= tolerance + 1e-12 && error < best_distance) {
          best_distance = error; selected = static_cast<int>(i); end = p;
        }
      }
    }
  }
  if (selected < 0) {
    throw PlanningError(PlanningErrorKind::GOAL_UNREACHABLE, "未找到满足要求且可到达的目标点");
  }
  diagnostics_.graph_ms = ms(began);
  const auto field_began = Clock::now();
  // 精确目标作为点源：以可见的周围栅格中心初始化局部边界，避免末端绕向格心。
  std::vector<std::pair<int, float>> boundary;
  const int x0 = std::floor((end.x - map.geometry().origin_x) / geometry.resolution - 0.5);
  const int y0 = std::floor((end.y - map.geometry().origin_y) / geometry.resolution - 0.5);
  for (int dy = 0; dy <= 1; ++dy) {
    for (int dx = 0; dx <= 1; ++dx) {
      const int x = x0 + dx, y = y0 + dy;
      if (x < roi_x0 || y < roi_y0 || x > roi_x1 || y > roi_y1) {continue;}
      const int i = y * width + x;
      if (walkable[i] && geometry.edgeAllowed(geometry.center(i), end)) {
        boundary.emplace_back(i, distance(geometry.center(i), end) * 0.5 * (costs[i] + costs[selected]));
      }
    }
  }
  std::string failure;
  nav_msgs::msg::Path continuous;
  auto trace_began = field_began;
  const SearchROI active_roi{roi_x0, roi_y0, roi_x1, roi_y1,
    has_region_mask ? roi->region_mask : nullptr};
  for (int stop = options_.collect_diagnostics ? -1 : source; ; stop = -1) {
    auto navigation = propagateEikonal(width, height, geometry.resolution, costs, walkable,
      selected, check, boundary, stop, &active_roi, &buffers_->eikonal);
    // RAII 归还 workspace.values，保持堆缓冲区零重分配。
    struct ReturnBuffer
    {
      std::vector<float> & target;
      std::vector<float> & src;
      bool keep_for_diag;
      ~ReturnBuffer()
      {
        if (!keep_for_diag && !src.empty()) {
          target.swap(src);
        }
      }
    } return_guard{buffers_->eikonal.values, navigation.values, options_.collect_diagnostics};
    diagnostics_.field_ms = ms(field_began);
    diagnostics_.field_complete = navigation.complete;
    diagnostics_.field_expansions += navigation.expansions;
    diagnostics_.field_reachable = navigation.reachable;
    diagnostics_.max_residual = navigation.max_residual;
    if (!std::isfinite(navigation.values[source]))
    {throw std::runtime_error("连续势场无法连接搜索已判可达的起点，本次规划失败");}
    trace_began = Clock::now();
    try {
      continuous = extractGradient(geometry, {navigation, walkable}, begin, end, header,
        check, failure, diagnostics_.projected_steps);
    } catch (const IncompleteStencil &) {
      // 插值触及尚未确定的可通行格时，改用完整势场重算，仍执行同样的碰撞与拓扑校验。
      diagnostics_.projected_steps = 0;
      continue;
    }
    if (options_.collect_diagnostics) {
      diagnostics_.eikonal_potential = std::move(navigation.values);
    }
    break;
  }
  if (!continuous.poses.empty()) {
      const bool collision_ok = geometry.pathAllowed(continuous, check);

      const bool topology_ok =
          collision_ok && (!topology_valid || topology_valid(continuous));

      if (!collision_ok) {
          failure = "FMM路径碰撞检测失败";
          continuous.poses.clear();
      } else if (!topology_ok) {
          failure = "FMM路径拓扑约束检查失败";
          continuous.poses.clear();
      }
  }
  diagnostics_.extraction_ms = ms(trace_began);
  if (options_.collect_diagnostics) {
    diagnostics_.eikonal_path = continuous;
  }
  diagnostics_.extraction = "eikonal";
  diagnostics_.failure_reason = failure;
  // 连续提取失败必须向上层报告，禁止切换为父节点或图势值折线路径。
  if (continuous.poses.empty()) {
    if (diagnostics_.failure_reason.empty()) {
      diagnostics_.failure_reason = "连续势场提取没有生成路径";
    }
    throw std::runtime_error("连续势场路径提取失败：" + diagnostics_.failure_reason);
  }
  auto path = std::move(continuous);
  if (!valid(path)) {throw std::runtime_error("规划输出未满足车体净空或拓扑约束");}
  // 路径方向由实际亚栅格切线确定，精确端点位置及 GoalPolicy 保持不变。
  for (size_t i = 1; i < path.poses.size(); ++i) {
    const auto & a = path.poses[i - 1].pose.position;
    const auto & b = path.poses[i].pose.position;
    const double yaw = std::atan2(b.y - a.y, b.x - a.x);
    auto & q = path.poses[i].pose.orientation;
    q.x = 0; q.y = 0; q.z = std::sin(yaw / 2); q.w = std::cos(yaw / 2);
  }
  path.poses.front().pose.orientation = start.pose.orientation;
  if (!options_.use_final_approach_orientation) {path.poses.back().pose.orientation = goal.pose.orientation;}
  diagnostics_.total_ms = ms(began);
  check();
  return path;
}
}  // namespace topology_global_planner::grid
