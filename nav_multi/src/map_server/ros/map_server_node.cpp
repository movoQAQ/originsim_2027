#include "ament_index_cpp/get_package_share_directory.hpp"
#include "map_server/map_geometry.hpp"
#include "map_server/map_server.hpp"
#include "map_server/msg/derived_map.hpp"
#include "map_server/msg/dynamic_obstacles.hpp"
#include "map_server/msg/map_status.hpp"
#include "map_server/msg/static_map.hpp"
#include "map_server/msg/tracked_obstacle.hpp"
#include "map_server/ros_adapters.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "tf2_ros/transform_listener.hpp"
#include <pcl/common/point_tests.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include "visualization_msgs/msg/marker_array.hpp"
#include <pcl_conversions/pcl_conversions.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <limits>
namespace map_server
{
namespace
{
double steadySeconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
nav_msgs::msg::MapMetaData metadata(const GridGeometry &g)
{
  nav_msgs::msg::MapMetaData m;
  m.width = g.width;
  m.height = g.height;
  m.resolution = g.resolution;
  m.origin.position.x = g.origin_x;
  m.origin.position.y = g.origin_y;
  m.origin.orientation.w = 1;
  return m;
}
msg::DynamicHealth healthMessage(const DynamicHealth &h, const std_msgs::msg::Header &header)
{
  msg::DynamicHealth out;
  out.header = header;
  out.cloud = static_cast<uint8_t>(h.cloud);
  out.radar_allies = static_cast<uint8_t>(h.radar_allies);
  out.radar_enemies = static_cast<uint8_t>(h.radar_enemies);
  out.cloud_observation_age_s = h.cloud_observation_age_s;
  out.ally_observation_age_s = h.ally_observation_age_s;
  out.enemy_observation_age_s = h.enemy_observation_age_s;
  out.self_filter_verified = h.self_filter_verified;
  out.radar_time_degraded = h.radar_time_degraded;
  out.map_error = h.map_error;
  return out;
}
// 将归一化扩散强度 phi in [0, 1] 映射为同款彩虹热力色标（外缘洋红/紫 -> 蓝 -> 青 -> 绿 -> 黄 -> 核心红）。
void velocityHeatColor(float phi, uint8_t &r, uint8_t &g, uint8_t &b)
{
  const float t = std::clamp(phi, 0.0f, 1.0f);
  struct Stop
  {
    float p;
    float r, g, b;
  };
  static constexpr Stop kStops[] = {
      {0.00f, 200.0f, 20.0f, 255.0f},  // 外缘：紫/洋红
      {0.22f, 40.0f, 60.0f, 255.0f},   // 蓝
      {0.45f, 0.0f, 210.0f, 240.0f},   // 青
      {0.68f, 40.0f, 235.0f, 60.0f},   // 绿
      {0.85f, 255.0f, 225.0f, 0.0f},   // 黄
      {1.00f, 255.0f, 30.0f, 20.0f},   // 核心：红
  };
  constexpr size_t kCount = sizeof(kStops) / sizeof(kStops[0]);
  for (size_t i = 1; i < kCount; ++i)
  {
    if (t <= kStops[i].p)
    {
      const float span = std::max(1e-5f, kStops[i].p - kStops[i - 1].p);
      const float f = (t - kStops[i - 1].p) / span;
      r = static_cast<uint8_t>(std::lround(kStops[i - 1].r + f * (kStops[i].r - kStops[i - 1].r)));
      g = static_cast<uint8_t>(std::lround(kStops[i - 1].g + f * (kStops[i].g - kStops[i - 1].g)));
      b = static_cast<uint8_t>(std::lround(kStops[i - 1].b + f * (kStops[i].b - kStops[i - 1].b)));
      return;
    }
  }
  r = 255;
  g = 30;
  b = 20;
}
} // namespace
class MapServerNode : public rclcpp::Node
{
public:
  MapServerNode() : Node("map_server"), tf_(get_clock()), listener_(tf_)
  {
    MapServerConfig c;
    const auto geometry = declareMapSettings(*this);
    footprint_ = geometry.footprint;
    footprint_frame_ = geometry.footprint_frame;
    c.cost.robot_radius =
        std::max(geometry.robot_radius, calculateMinAndMaxDistances(geometry.footprint).second);
    c.cost.safety_margin = declare_parameter("safety_margin", 0.0);
    c.cost.grid_margin_factor = declare_parameter("grid_margin_factor", c.cost.grid_margin_factor);
    c.cost.inflation_radius = geometry.inflation_radius;
    c.cost.cost_scaling_factor = geometry.cost_scaling_factor;
    c.update_frequency = declare_parameter("update_frequency", 20.0);
    c.processing_timeout = declare_parameter("processing_timeout", 0.25);
    c.cloud_timeout = declare_parameter("cloud_timeout", 0.5);
    c.accumulate_duration = declare_parameter("accumulate_duration", 0.35);
    const int frames = declare_parameter("accumulate_frames", 4),
              max_points = declare_parameter("max_cloud_points", 200000),
              max_accumulated = declare_parameter("max_accumulated_points", 500000);
    if (frames <= 0 || max_points <= 0 || max_accumulated <= 0)
      throw std::invalid_argument("Cloud budgets must be positive");
    c.accumulate_frames = frames;
    c.max_cloud_points = max_points;
    c.max_accumulated_points = max_accumulated;
    c.localization_jump_m = declare_parameter("localization_jump_m", 0.5);
    c.localization_jump_rad = declare_parameter("localization_jump_rad", 0.35);
    c.cloud_filter.roi_min_radius = declare_parameter("roi.min_radius", 0.4);
    c.cloud_filter.roi_max_radius = declare_parameter("roi.max_radius", 8.0);
    c.cloud_filter.roi_min_z = declare_parameter("roi.min_z", -0.45);
    c.cloud_filter.roi_max_z = declare_parameter("roi.max_z", 0.8);
    c.cloud_filter.voxel_size = declare_parameter("voxel_size", 0.03);
    c.cloud_filter.static_voxel_size = declare_parameter("static_voxel_size", 0.05);
    c.cloud_filter.static_distance = declare_parameter("static_distance_threshold", 0.2);
    c.cloud_filter.sor_neighbors = declare_parameter("sor.neighbors", 12);
    c.cloud_filter.sor_stddev = declare_parameter("sor.stddev_multiplier", 2.0);
    c.cloud_filter.min_density = declare_parameter("min_density_per_m2", 400.0);
    c.cloud_filter.min_component_area = declare_parameter("min_component_area", 0.0075);
    c.cloud_filter.component_connection_distance = declare_parameter("component_connection_distance", 0.55);
    c.cloud_memory.hit_rate = declare_parameter("memory.hit_rate", 5.0);
    c.cloud_memory.decay_rate = declare_parameter("memory.decay_rate", 0.7);
    c.cloud_memory.on_threshold = declare_parameter("memory.on_threshold", 0.6);
    c.cloud_memory.off_threshold = declare_parameter("memory.off_threshold", 0.25);
    c.cloud_memory.obstacle_timeout = declare_parameter("memory.obstacle_timeout", 1.0);
    c.cloud_memory.nominal_dt = declare_parameter("memory.nominal_dt", 0.05);
    c.cloud_memory.maximum_evidence_dt = declare_parameter("memory.maximum_evidence_dt", 0.2);
    c.dbscan.eps_m = declare_parameter("dbscan.eps_m", c.dbscan.eps_m);
    c.dbscan.min_points = declare_parameter("dbscan.min_points", c.dbscan.min_points);
    c.dbscan.min_extent_m = declare_parameter("dbscan.min_extent_m", c.dbscan.min_extent_m);
    c.dbscan.max_extent_m = declare_parameter("dbscan.max_extent_m", c.dbscan.max_extent_m);
    c.dbscan.min_height_m = declare_parameter("dbscan.min_height_m", c.dbscan.min_height_m);
    c.dbscan.min_radius_m = declare_parameter("dbscan.min_radius_m", c.dbscan.min_radius_m);
    c.dbscan.max_radius_m = declare_parameter("dbscan.max_radius_m", c.dbscan.max_radius_m);
    c.dbscan.max_z_gap_m = declare_parameter("dbscan.max_z_gap_m", c.dbscan.max_z_gap_m);
    c.tracker.enabled = declare_parameter("tracker.enabled", c.tracker.enabled);
    c.tracker.association_gate_m =
        declare_parameter("tracker.association_gate_m", c.tracker.association_gate_m);
    c.tracker.association_speed_gain_s =
        declare_parameter("tracker.association_speed_gain_s", c.tracker.association_speed_gain_s);
    c.tracker.min_hits = declare_parameter("tracker.min_hits", c.tracker.min_hits);
    c.tracker.max_coast_s = declare_parameter("tracker.max_coast_s", c.tracker.max_coast_s);
    c.tracker.moving_speed_on_mps =
        declare_parameter("tracker.moving_speed_on_mps", c.tracker.moving_speed_on_mps);
    c.tracker.moving_speed_off_mps =
        declare_parameter("tracker.moving_speed_off_mps", c.tracker.moving_speed_off_mps);
    c.tracker.moving_displacement_m =
        declare_parameter("tracker.moving_displacement_m", c.tracker.moving_displacement_m);
    c.tracker.quasi_static_hold_s =
        declare_parameter("tracker.quasi_static_hold_s", c.tracker.quasi_static_hold_s);
    c.tracker.process_noise_accel =
        declare_parameter("tracker.process_noise_accel", c.tracker.process_noise_accel);
    c.tracker.measurement_noise_pos =
        declare_parameter("tracker.measurement_noise_pos", c.tracker.measurement_noise_pos);
    c.tracker.accel_decay_rate =
        declare_parameter("tracker.accel_decay_rate", c.tracker.accel_decay_rate);
    c.tracker.predict_accel_damping =
        declare_parameter("tracker.predict_accel_damping", c.tracker.predict_accel_damping);
    c.tracker.max_speed_mps = declare_parameter("tracker.max_speed_mps", c.tracker.max_speed_mps);
    c.tracker.max_accel_mps2 =
        declare_parameter("tracker.max_accel_mps2", c.tracker.max_accel_mps2);
    c.tracker.uncertainty_rate_mps =
        declare_parameter("tracker.uncertainty_rate_mps", c.tracker.uncertainty_rate_mps);
    c.tracker.max_uncertainty_m =
        declare_parameter("tracker.max_uncertainty_m", c.tracker.max_uncertainty_m);
    c.velocity_field.enabled =
        declare_parameter("velocity_field.enabled", c.velocity_field.enabled);
    c.velocity_field.min_speed_mps =
        declare_parameter("velocity_field.min_speed_mps", c.velocity_field.min_speed_mps);
    c.velocity_field.forward_horizon_s =
        declare_parameter("velocity_field.forward_horizon_s", c.velocity_field.forward_horizon_s);
    c.velocity_field.max_forward_length_m = declare_parameter(
        "velocity_field.max_forward_length_m", c.velocity_field.max_forward_length_m);
    c.velocity_field.core_margin_m =
        declare_parameter("velocity_field.core_margin_m", c.velocity_field.core_margin_m);
    c.velocity_field.back_margin_m =
        declare_parameter("velocity_field.back_margin_m", c.velocity_field.back_margin_m);
    c.velocity_field.lateral_margin_m =
        declare_parameter("velocity_field.lateral_margin_m", c.velocity_field.lateral_margin_m);
    c.velocity_field.lateral_speed_gain_s = declare_parameter(
        "velocity_field.lateral_speed_gain_s", c.velocity_field.lateral_speed_gain_s);
    c.velocity_field.cost_weight =
        declare_parameter("velocity_field.cost_weight", c.velocity_field.cost_weight);
    c.velocity_field.delta_base_m =
        declare_parameter("velocity_field.delta_base_m", c.velocity_field.delta_base_m);
    c.velocity_field.delta_speed_gain_s = declare_parameter("velocity_field.delta_speed_gain_s",
                                                            c.velocity_field.delta_speed_gain_s);
    c.velocity_field.max_delta_m =
        declare_parameter("velocity_field.max_delta_m", c.velocity_field.max_delta_m);
    c.velocity_field.viz_threshold =
        declare_parameter("velocity_field.viz_threshold", c.velocity_field.viz_threshold);
    velocity_field_horizon_s_ = c.velocity_field.forward_horizon_s;
    c.radar.stale_after = declare_parameter("radar.stale_after", 2.5);
    c.radar.confidence_half_life = declare_parameter("radar.confidence_half_life", 2.0);
    c.radar.target_max_age = declare_parameter("radar.target_max_age", 4.0);
    c.radar.active_confidence_min = declare_parameter("radar.active_confidence_min", 0.25);
    c.radar.uncertainty_rate = declare_parameter("radar.uncertainty_rate", 0.1);
    c.radar.uncertainty_max = declare_parameter("radar.uncertainty_max", 0.4);
    c.radar.max_physical_radius = declare_parameter("radar.max_physical_radius", 2.0);
    int self = declare_parameter("radar.self_id", -1);
    if (self > 65535 || self < -1)
      throw std::invalid_argument("Invalid self ID");
    if (self >= 0)
      c.radar.self_id = static_cast<uint16_t>(self);
    robot_ = geometry.robot_base_frame;
    max_points_ = c.max_cloud_points;
    tf_wait_ = declare_parameter("tf_wait_timeout", 0.15);
    if (!std::isfinite(tf_wait_) || tf_wait_ <= 0)
      throw std::invalid_argument("Invalid TF wait timeout");
    const bool dynamic_enabled = declare_parameter("dynamic_obstacles_enabled", true);
    StaticMapFiles files{declare_parameter("yaml_filename", std::string{}),
                         declare_parameter("region_yaml", std::string{}),
                         declare_parameter("height_yaml", std::string{}),
                         declare_parameter("depth_yaml", std::string{}),
                         declare_parameter("static_pcd", std::string{})};
    if (files.static_pcd.rfind("package://", 0) == 0)
    {
      const auto split = files.static_pcd.find('/', 10);
      if (split == std::string::npos)
      {
        throw std::invalid_argument("PCD package URI 缺少文件路径");
      }
      files.static_pcd =
          ament_index_cpp::get_package_share_directory(files.static_pcd.substr(10, split - 10)) +
          files.static_pcd.substr(split);
    }
    else if (!files.static_pcd.empty())
    {
      const std::filesystem::path file(files.static_pcd);
      // 沿用原输入规则：纯文件名从定位包的 PCD 目录读取，带目录的路径保持原义。
      if (!file.is_absolute() && !file.has_parent_path())
      {
        files.static_pcd = "/home/sb/nav2027_origin/" + files.static_pcd;
      }
    }
    const std::string resolved_static_pcd = files.static_pcd;
    if (!dynamic_enabled)
    {
      files.static_pcd.clear();
    }
    if (dynamic_enabled && files.static_pcd.empty())
    {
      throw std::invalid_argument("启用动态障碍必须提供与 map 对齐的参考 PCD");
    }
    server_ = std::make_unique<MapServer>(c);
    if (!server_->loadStaticMap(files))
      throw std::runtime_error(server_->lastError());
    static_ = server_->getStaticMap();

    // Even when dynamic_obstacles_enabled is false, load static_pcd for RViz preview (/map_server/static_cloud)
    // if configured and readable, without enabling any dynamic obstacle pipeline.
    if (!dynamic_enabled && !resolved_static_pcd.empty())
    {
      DynamicCloud loaded;
      if (pcl::io::loadPCDFile(resolved_static_pcd, loaded) >= 0)
      {
        auto finite = std::make_shared<DynamicCloud>();
        finite->reserve(loaded.size());
        for (const auto &pt : loaded)
        {
          if (pcl::isFinite(pt))
            finite->push_back(pt);
        }
        if (!finite->empty())
        {
          auto filtered = std::make_shared<DynamicCloud>();
          const float leaf = static_cast<float>(
              c.cloud_filter.static_voxel_size > 0.0 ? c.cloud_filter.static_voxel_size : 0.05);
          pcl::VoxelGrid<pcl::PointXYZ> vg;
          vg.setInputCloud(finite);
          vg.setLeafSize(leaf, leaf, leaf);
          vg.filter(*filtered);
          preview_static_cloud_ = filtered;
          RCLCPP_INFO(get_logger(), "静态模式下已加载先验 PCD 用于 RViz 预览：%s (%zu pts)",
                      resolved_static_pcd.c_str(), preview_static_cloud_->size());
        }
      }
      else
      {
        RCLCPP_WARN(get_logger(), "静态模式下未能加载预览 PCD：%s", resolved_static_pcd.c_str());
      }
    }

    if (files.region_yaml.empty())
      RCLCPP_INFO(get_logger(),
                  "未提供 Region 语义栅格，区域栅格查询返回 INVALID_REGION；拓扑 YAML 不受影响");
    if (dynamic_enabled && self < 0)
      RCLCPP_WARN(get_logger(), "雷达自身编号未配置，尚不能确认已排除自身目标");
    auto qos = rclcpp::QoS(1).reliable().transient_local();
    derived_pub_ = create_publisher<msg::DerivedMap>("/map_server/derived", qos);
    static_pub_ = create_publisher<msg::StaticMap>("/map_server/static", qos);
    status_pub_ = create_publisher<msg::MapStatus>("/map_server/status", qos);
    dynamic_pub_ = create_publisher<msg::DynamicObstacles>("/map_server/dynamic", qos);
    debug_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/map_server/costmap", qos);
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/map", qos);
    esdf_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/map_server/esdf_grid", qos);
    if (dynamic_enabled || preview_static_cloud_)
      prior_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          "/map_server/static_cloud", qos);
    distance_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "/map_server/nearest_distance_cloud", rclcpp::SensorDataQoS().keep_last(1));
    matches_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "/map_server/nearest_static_cloud", rclcpp::SensorDataQoS().keep_last(1));
    difference_cloud_pub_ =
    create_publisher<sensor_msgs::msg::PointCloud2>(
        "/map_server/difference_cloud",
        rclcpp::SensorDataQoS().keep_last(1));

    filtered_cloud_pub_ =
    create_publisher<sensor_msgs::msg::PointCloud2>(
        "/map_server/filtered_cloud",
        rclcpp::SensorDataQoS().keep_last(1));
    velocity_delta_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "/map_server/velocity_delta_cloud", rclcpp::SensorDataQoS().keep_last(1));
    tracker_markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        "/map_server/tracked_obstacles_markers", rclcpp::QoS(1).reliable());
    esdf_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this] { publishEsdf(); });
    publishStatic();
    if (dynamic_enabled)
    {
      cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
          declare_parameter("cloud_topic", std::string("/cloud_registered")),
          rclcpp::SensorDataQoS().keep_last(1),
          [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m)
          {
            const auto stamp = rclcpp::Time(m->header.stamp).nanoseconds();
            if (stamp <= last_cloud_stamp_ ||
                (latest_ && stamp <= rclcpp::Time(latest_->header.stamp).nanoseconds()) ||
                (pending_ && stamp <= rclcpp::Time(pending_->header.stamp).nanoseconds()))
              return;
            latest_ = m;
            latest_received_ = steadySeconds();
          });
      const auto radar = [this](RadarSource source, msg::RadarTargets::ConstSharedPtr m)
      {
        try
        {
          double s = steadySeconds();
          server_->advanceTime(now().seconds(), s);
          auto f = adaptRadar(*m, source, s);
          if (source == RadarSource::ALLY)
            server_->updateRadarAllies(f);
          else
            server_->updateRadarEnemies(f);
        }
        catch (const std::exception &e)
        {
          RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "雷达目标未通过校验：%s",
                                e.what());
        }
      };
      allies_sub_ = create_subscription<msg::RadarTargets>(
          declare_parameter("radar.allies_topic", std::string("/radar/allies")), 10,
          [radar](msg::RadarTargets::ConstSharedPtr m) { radar(RadarSource::ALLY, m); });
      enemies_sub_ = create_subscription<msg::RadarTargets>(
          declare_parameter("radar.enemies_topic", std::string("/radar/enemies")), 10,
          [radar](msg::RadarTargets::ConstSharedPtr m) { radar(RadarSource::ENEMY, m); });
    }
    else
    {
      RCLCPP_INFO(get_logger(), "当前仅使用静态地图，未启用点云及雷达动态障碍订阅");
    }
    server_->advanceTime(now().seconds(), steadySeconds());
    server_->start();
    timer_ = create_wall_timer(std::chrono::duration<double>(1 / c.update_frequency),
                               [this] { tick(); });
  }

private:
  template <typename Cloud = DynamicCloud>
  void publishDebugCloud(
    const typename Cloud::ConstPtr &cloud,
    const rclcpp::Publisher<
        sensor_msgs::msg::PointCloud2>::SharedPtr &publisher,
    const rclcpp::Time &stamp)
{
    // 1. 创建ROS点云消息
    sensor_msgs::msg::PointCloud2 msg;

    // 2. 将PCL点云转换为ROS点云
    if (cloud)
    {
        pcl::toROSMsg(*cloud, msg);
    }
    else
    {
        // 数据失效时发布空点云
        Cloud empty_cloud;
        empty_cloud.width = 0;
        empty_cloud.height = 1;

        pcl::toROSMsg(empty_cloud, msg);
    }

    // 3. 设置点云坐标系
    msg.header.frame_id = "map";

    // 4. 设置点云时间戳
    msg.header.stamp = stamp;

    // 5. 发布点云
    publisher->publish(msg);
}
  void tick()
  {
    const double time = now().seconds(), steady = steadySeconds();
    if (time < last_time_)
    {
      latest_.reset();
      pending_.reset();
      last_cloud_stamp_ = -1;
      ++producer_id_;
      published_ = 0;
      visualized_ = 0;
      debug_version_ = 0;
      dynamic_version_ = 0;
      marker_version_ = 0;
      last_velocity_delta_.reset();
      publishStatic();
    }
    last_time_ = time;
    server_->advanceTime(time, steady);
    if (!pending_ && latest_)
    {
      pending_ = std::move(latest_);
      pending_received_ = latest_received_;
    }
    if (pending_)
    {
      try
      {
        auto f = adaptCloud(*pending_, tf_, robot_, pending_received_, max_points_);
        server_->updateRegisteredCloud(f);
        last_cloud_stamp_ = rclcpp::Time(pending_->header.stamp).nanoseconds();
        pending_.reset();
      }
      catch (const tf2::TransformException &e)
      {
        if (steady - pending_received_ > tf_wait_)
        {
          server_->reportCloudError();
          pending_.reset();
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "点云观测时刻的坐标变换不可用：%s",
                               e.what());
        }
      }
      catch (const std::exception &e)
      {
        server_->reportCloudError();
        pending_.reset();
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "点云数据未通过校验：%s", e.what());
      }
    }
    std_msgs::msg::Header header;
    header.frame_id = "map";
    header.stamp = now();
    // 动态层独立发布；派生消息记录自身使用的动态版本，状态消息确认发布水位。
    const bool show_distance = distance_pub_->get_subscription_count() != 0;
    const bool show_matches = matches_pub_->get_subscription_count() != 0;
    const bool show_diff = difference_cloud_pub_->get_subscription_count() != 0;
    const bool show_filtered = filtered_cloud_pub_->get_subscription_count() != 0;
    const bool show_vel_delta = velocity_delta_pub_->get_subscription_count() != 0;
    const bool show_markers = tracker_markers_pub_->get_subscription_count() != 0;
    server_->setNearestDebug(show_distance || show_matches);
    server_->setVelocityDeltaDebug(show_vel_delta);
    const auto publication = server_->publication();

// ==================== 新增代码 ====================

// 只有点云数据有效时，才使用点云快照
const auto cloud_debug =
    publication.health.cloud == SourceStatus::VALID
    ? publication.cloud_debug
    : nullptr;

// 判断是否有新的点云快照
if (cloud_debug != last_cloud_debug_)
{
    if (cloud_debug)
    {
        // 获取原始点云观测时间戳
        rclcpp::Time stamp(
            static_cast<int64_t>(
                cloud_debug->stamp_s * 1e9),
            RCL_ROS_TIME);

        if (show_distance && cloud_debug->distances)
            publishDebugCloud<DistanceCloud>(cloud_debug->distances, distance_pub_, stamp);
        if (show_matches && cloud_debug->matches)
            publishDebugCloud(cloud_debug->matches, matches_pub_, stamp);

        // 仅在有订阅者时转换并发布调试点云，避免无谓 CPU 开销
        if (show_diff)
            publishDebugCloud(cloud_debug->difference, difference_cloud_pub_, stamp);
        if (show_filtered)
            publishDebugCloud(cloud_debug->filtered, filtered_cloud_pub_, stamp);
    }
    else
    {
        // 数据失效，发送空点云
        if (show_distance)
            publishDebugCloud<DistanceCloud>(nullptr, distance_pub_, now());
        if (show_matches)
            publishDebugCloud(nullptr, matches_pub_, now());
        if (show_diff)
            publishDebugCloud(nullptr, difference_cloud_pub_, now());
        if (show_filtered)
            publishDebugCloud(nullptr, filtered_cloud_pub_, now());
    }

    // 记录当前发布的快照
    last_cloud_debug_ = cloud_debug;
}

if (show_vel_delta && publication.velocity_delta != last_velocity_delta_)
{
    publishVelocityDeltaCloud(publication.velocity_delta, header);
    last_velocity_delta_ = publication.velocity_delta;
}

// ==================== 新增结束 ====================

// 下面保持原有代码不变
const auto maps = publication.maps;
const auto dynamic = publication.dynamic;
const auto &health = publication.health;
const auto &error = publication.worker_error;
    if (!error.empty())
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "地图派生计算异常：%s",
                            error.c_str());
    if (dynamic && dynamic->version != dynamic_version_)
    {
      msg::DynamicObstacles out;
      out.header = header;
      out.producer_id = producer_id_;
      out.version = dynamic->version;
      out.input_version = dynamic->input_version;
      out.stamp_s = dynamic->stamp_s;
      if (dynamic->cloud_mask)
      {
        out.cloud_info = metadata(dynamic->cloud_mask->geometry);
        out.cloud_mask = dynamic->cloud_mask->data;
      }
      for (const auto &circle : dynamic->circles)
      {
        msg::ObstacleCircle c;
        c.center.x = circle.center.x();
        c.center.y = circle.center.y();
        c.radius_m = circle.radius_m;
        out.circles.push_back(c);
      }
      out.tracks.reserve(dynamic->tracks.size());
      for (const auto &track : dynamic->tracks)
      {
        msg::TrackedObstacle t;
        t.id = track.id;
        t.state = static_cast<uint8_t>(track.state);
        t.position.x = track.position.x();
        t.position.y = track.position.y();
        t.position.z = track.z_center;
        t.velocity.x = track.velocity.x();
        t.velocity.y = track.velocity.y();
        t.velocity.z = 0.0;
        t.acceleration.x = track.acceleration.x();
        t.acceleration.y = track.acceleration.y();
        t.acceleration.z = 0.0;
        t.radius_m = static_cast<float>(track.radius_m);
        t.bbox_size.x = track.bbox_size.x();
        t.bbox_size.y = track.bbox_size.y();
        t.bbox_size.z = track.bbox_size.z();
        t.confidence = static_cast<float>(track.confidence);
        out.tracks.push_back(std::move(t));
      }
      dynamic_pub_->publish(std::move(out));
      dynamic_version_ = dynamic->version;
    }
    if (show_markers && dynamic && dynamic->version != marker_version_)
    {
      publishTrackerMarkers(dynamic->tracks, header);
      marker_version_ = dynamic->version;
    }
    if (maps && maps->version != published_)
    {
      msg::DerivedMap out;
      out.header = header;
      out.producer_id = producer_id_;
      out.info = metadata(maps->geometry);
      out.version = maps->version;
      out.dynamic_version = maps->dynamic_version;
      out.input_version = maps->input_version;
      out.fused_obstacles = maps->fused_obstacles.data;
      out.distance_field = maps->distance_field.data;
      out.costmap = maps->costmap.data;
      out.collision_mask = maps->collision_mask.data;
      out.generated_at_s = maps->generated_at_s;
      out.hard_radius_m = maps->hard_radius_m;
      out.grid_margin_m = maps->grid_margin_m;
      out.robot_radius_m = maps->robot_radius_m;
      out.inflation_radius_m = maps->inflation_radius_m;
      out.cost_scaling_factor = maps->cost_scaling_factor;
      out.fusion_ms = maps->fusion_ms;
      out.edt_ms = maps->edt_ms;
      out.costmap_ms = maps->costmap_ms;
      out.cloud_ms = maps->cloud_ms;
      derived_pub_->publish(std::move(out));
      published_ = maps->version;
    }
    // 晚于静态派生地图启动的 RViz 也要收到全量快照，不依赖下一次障碍变化。
    if (maps && debug_pub_->get_subscription_count() > 0 && maps->version != debug_version_)
    {
      nav_msgs::msg::OccupancyGrid debug;
      debug.header = header;
      debug.info = metadata(maps->geometry);
      for (float v : maps->costmap.data)
        debug.data.push_back(
            std::isfinite(v) ? static_cast<int8_t>(std::clamp((v - 1) * 20.0f, 0.0f, 99.0f)) : 100);
      debug_pub_->publish(std::move(debug));
      debug_version_ = maps->version;
    }
    msg::MapStatus status;
    status.header = header;
    status.producer_id = producer_id_;
    status.derived_version = published_;
    status.dynamic_version = dynamic_version_;
    status.input_version = publication.input_version;
    status.health = healthMessage(health, header);
    status.worker_error = error;
    status_pub_->publish(std::move(status));
  }
  void publishVelocityDeltaCloud(const std::shared_ptr<const VelocityDeltaSnapshot> &snapshot,
                                 const std_msgs::msg::Header &header)
  {
    pcl::PointCloud<pcl::PointXYZRGB> cloud;
    if (snapshot && !snapshot->cells.empty())
    {
      cloud.reserve(snapshot->cells.size());
      for (const auto &c : snapshot->cells)
      {
        pcl::PointXYZRGB pt;
        pt.x = c.x;
        pt.y = c.y;
        pt.z = 0.03f;
        uint8_t r = 0, g = 0, b = 0;
        velocityHeatColor(c.phi, r, g, b);
        pt.r = r;
        pt.g = g;
        pt.b = b;
        cloud.push_back(pt);
      }
    }
    cloud.width = static_cast<uint32_t>(cloud.size());
    cloud.height = 1;
    cloud.is_dense = true;
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(cloud, msg);
    msg.header = header;
    velocity_delta_pub_->publish(std::move(msg));
  }

  void publishTrackerMarkers(const std::vector<TrackedObstacle> &tracks,
                             const std_msgs::msg::Header &header)
  {
    visualization_msgs::msg::MarkerArray array;
    visualization_msgs::msg::Marker clear;
    clear.header = header;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear);

    const auto makePoint = [](double x, double y, double z)
    {
      geometry_msgs::msg::Point p;
      p.x = x;
      p.y = y;
      p.z = z;
      return p;
    };

    for (const auto &t : tracks)
    {
      const bool moving = (t.state == TrackState::MOVING);
      const double hx = 0.5 * std::max(0.25, t.bbox_size.x());
      const double hy = 0.5 * std::max(0.25, t.bbox_size.y());
      const double hz = 0.5 * std::max(0.25, t.bbox_size.z());
      const double cx = t.position.x();
      const double cy = t.position.y();
      const double cz = std::max(hz, t.z_center);

      // 1. 3D 线框包围盒 (12 条棱)
      visualization_msgs::msg::Marker box;
      box.header = header;
      box.ns = "tracker_box";
      box.id = static_cast<int>(t.id);
      box.type = visualization_msgs::msg::Marker::LINE_LIST;
      box.action = visualization_msgs::msg::Marker::ADD;
      box.pose.orientation.w = 1.0;
      box.scale.x = 0.03;
      box.color.r = 1.0f;
      box.color.g = moving ? 0.15f : 0.65f;
      box.color.b = moving ? 0.15f : 0.0f;
      box.color.a = 0.95f;
      box.lifetime = rclcpp::Duration::from_seconds(0.4);

      const geometry_msgs::msg::Point v[8] = {
          makePoint(cx - hx, cy - hy, cz - hz), makePoint(cx + hx, cy - hy, cz - hz),
          makePoint(cx + hx, cy + hy, cz - hz), makePoint(cx - hx, cy + hy, cz - hz),
          makePoint(cx - hx, cy - hy, cz + hz), makePoint(cx + hx, cy - hy, cz + hz),
          makePoint(cx + hx, cy + hy, cz + hz), makePoint(cx - hx, cy + hy, cz + hz),
      };
      constexpr int kEdges[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6},
                                     {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
      box.points.reserve(24);
      for (const auto &e : kEdges)
      {
        box.points.push_back(v[e[0]]);
        box.points.push_back(v[e[1]]);
      }
      array.markers.push_back(std::move(box));

      // 2. 速度矢量箭头 + CA 预测轨迹中心线
      const double spd = t.speed();
      if (moving && spd > 0.1)
      {
        visualization_msgs::msg::Marker arrow;
        arrow.header = header;
        arrow.ns = "tracker_vel";
        arrow.id = static_cast<int>(t.id);
        arrow.type = visualization_msgs::msg::Marker::ARROW;
        arrow.action = visualization_msgs::msg::Marker::ADD;
        arrow.pose.orientation.w = 1.0;
        arrow.scale.x = 0.04;
        arrow.scale.y = 0.09;
        arrow.scale.z = 0.12;
        arrow.color.r = 0.1f;
        arrow.color.g = 1.0f;
        arrow.color.b = 0.25f;
        arrow.color.a = 0.95f;
        arrow.lifetime = rclcpp::Duration::from_seconds(0.4);
        const double arrow_scale = 0.6;
        arrow.points.push_back(makePoint(cx, cy, cz));
        arrow.points.push_back(
            makePoint(cx + t.velocity.x() * arrow_scale, cy + t.velocity.y() * arrow_scale, cz));
        array.markers.push_back(std::move(arrow));

        visualization_msgs::msg::Marker pred;
        pred.header = header;
        pred.ns = "tracker_pred";
        pred.id = static_cast<int>(t.id);
        pred.type = visualization_msgs::msg::Marker::LINE_STRIP;
        pred.action = visualization_msgs::msg::Marker::ADD;
        pred.pose.orientation.w = 1.0;
        pred.scale.x = 0.025;
        pred.color.r = 1.0f;
        pred.color.g = 0.9f;
        pred.color.b = 0.1f;
        pred.color.a = 0.85f;
        pred.lifetime = rclcpp::Duration::from_seconds(0.4);
        constexpr int kSteps = 10;
        const double horizon = std::clamp(velocity_field_horizon_s_, 0.3, 2.5);
        for (int s = 0; s <= kSteps; ++s)
        {
          const double tau = horizon * static_cast<double>(s) / static_cast<double>(kSteps);
          const Eigen::Vector2d p = t.predictPosition(tau);
          pred.points.push_back(makePoint(p.x(), p.y(), 0.08));
        }
        array.markers.push_back(std::move(pred));
      }

      // 3. 悬浮文本标签（ID + 速率 + 状态）
      visualization_msgs::msg::Marker text;
      text.header = header;
      text.ns = "tracker_text";
      text.id = static_cast<int>(t.id);
      text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      text.action = visualization_msgs::msg::Marker::ADD;
      text.pose.position = makePoint(cx, cy, cz + hz + 0.25);
      text.pose.orientation.w = 1.0;
      text.scale.z = 0.22;
      text.color.r = 1.0f;
      text.color.g = 1.0f;
      text.color.b = moving ? 0.2f : 0.85f;
      text.color.a = 1.0f;
      text.lifetime = rclcpp::Duration::from_seconds(0.4);
      char buf[96];
      std::snprintf(buf, sizeof(buf), "ID:%u  %.2fm/s  %s", t.id, spd, moving ? "DYN" : "STAT");
      text.text = buf;
      array.markers.push_back(std::move(text));
    }
    tracker_markers_pub_->publish(std::move(array));
  }

  void publishEsdf()
  {
    if (esdf_pub_->get_subscription_count() == 0)
      return;
    const auto maps = server_->getDerivedMaps();
    if (!maps || maps->version == visualized_)
      return;
    nav_msgs::msg::OccupancyGrid grid;
    grid.header.frame_id = "map";
    grid.header.stamp = now();
    grid.info = metadata(maps->geometry);
    grid.data.reserve(maps->geometry.size());
    // bit-nav /rog_map/field uses raw distance as Intensity, with automatic
    // finite min/max bounds. Keep that mapping while rendering a grid texture.
    float minimum = std::numeric_limits<float>::infinity();
    float maximum = -std::numeric_limits<float>::infinity();
    for (float distance : maps->distance_field.data)
    {
      if (std::isfinite(distance))
      {
        minimum = std::min(minimum, distance);
        maximum = std::max(maximum, distance);
      }
    }
    const double range = maximum > minimum ? double(maximum) - minimum : 1e20;
    for (float distance : maps->distance_field.data)
    {
      grid.data.push_back(
          std::isfinite(distance)
              ? static_cast<int8_t>(
                    std::lround(100.0 * std::clamp((double(distance) - minimum) / range, 0.0, 1.0)))
              : -1);
    }
    esdf_pub_->publish(std::move(grid));
    visualized_ = maps->version;
  }
  void publishStatic()
  {
    msg::StaticMap out;
    out.header.frame_id = "map";
    out.header.stamp = now();
    out.producer_id = producer_id_;
    out.info = metadata(static_->geometry);
    out.footprint = footprint_;
    out.footprint_frame = footprint_frame_;
    out.occupancy = static_->occupancy.data;
    out.region_id = static_->region_id.data;
    if (static_->height)
      out.height = static_->height->data;
    if (static_->depth)
      out.depth = static_->depth->data;
    static_pub_->publish(std::move(out));
    nav_msgs::msg::OccupancyGrid debug;
    debug.header.frame_id = "map";
    debug.header.stamp = now();
    debug.info = metadata(static_->geometry);
    for (auto v : static_->occupancy.data)
      debug.data.push_back(v ? 100 : 0);
    map_pub_->publish(std::move(debug));

    // Keep the complete KD-tree input for late-joining RViz subscribers.
    if (prior_cloud_pub_)
    {
      const auto cloud = server_->getStaticCloud() ? server_->getStaticCloud() : preview_static_cloud_;
      if (cloud)
        publishDebugCloud(cloud, prior_cloud_pub_, now());
    }
  }

  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  std::unique_ptr<MapServer> server_;
  std::shared_ptr<const StaticMap> static_;
  std::string robot_, footprint_frame_;
  Footprint footprint_;
  size_t max_points_;
  double tf_wait_;
  double latest_received_{0}, pending_received_{0}, last_time_{0};
  int64_t last_cloud_stamp_{-1};
  uint64_t published_{0};
  uint64_t producer_id_{
      static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count())};
  sensor_msgs::msg::PointCloud2::ConstSharedPtr latest_, pending_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<msg::RadarTargets>::SharedPtr allies_sub_, enemies_sub_;
  rclcpp::Publisher<msg::DerivedMap>::SharedPtr derived_pub_;
  uint64_t dynamic_version_{0};
  rclcpp::Publisher<msg::StaticMap>::SharedPtr static_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr prior_cloud_pub_;
  DynamicCloud::ConstPtr preview_static_cloud_;
  rclcpp::Publisher<msg::MapStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<msg::DynamicObstacles>::SharedPtr dynamic_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr debug_pub_, map_pub_;
  uint64_t visualized_{0}, debug_version_{0};
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr esdf_pub_;
  rclcpp::TimerBase::SharedPtr timer_, esdf_timer_;
    // 原始差分点云发布器
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
      difference_cloud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr distance_pub_, matches_pub_;

  // SOR滤波后的点云发布器
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
      filtered_cloud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr velocity_delta_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr tracker_markers_pub_;

  // 记录上一次发布的点云与速度扩散场快照
  std::shared_ptr<const CloudDebugSnapshot>
      last_cloud_debug_;
  std::shared_ptr<const VelocityDeltaSnapshot> last_velocity_delta_;
  uint64_t marker_version_{0};
  double velocity_field_horizon_s_{1.4};
};
} // namespace map_server
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try
  {
    rclcpp::spin(std::make_shared<map_server::MapServerNode>());
  }
  catch (const std::exception &e)
  {
    RCLCPP_FATAL(rclcpp::get_logger("map_server"), "%s", e.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
