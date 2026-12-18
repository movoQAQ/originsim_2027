# map_server —— 地图与代价地图生产端

读取静态占据栅格（pgm + yaml），可选融合实地点云与雷达目标，**在后台线程里计算**融合障碍、精确欧氏距离场（EDT）、
浮点代价地图与碰撞掩码，并以「带版本号的不可变快照」形式对外发布。

本包是整个导航栈的**地基层**：`nav_executor` 通过本包导出的 `MapClient` 读取地图与位姿，
自己不碰任何传感器数据。

---

## 1. 启动

```bash
cd ~/nav2027_origin
source install/setup.sh
ros2 launch map_server map_server.launch.py map:=$HOME/nav2027_origin/src/bringup/map/601_left.yaml
```

`map` 参数**没有默认值，必须显式给**（源码里 `DeclareLaunchArgument('map', description='Absolute occupancy map YAML')`
不带 `default_value`）。不加会直接报 `missing required argument 'map'`。

整车场景不需要手动起本包：`bringup/startup.launch.py` 第 202–210 行已经 include 了本 launch，
并且把 `map` 填成了 `src/bringup/map/601_left.yaml`。

### 1.1 启动参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `map` | **无（必填）** | 占据栅格 yaml 的绝对路径；内部覆盖节点参数 `yaml_filename` |
| `static_pcd` | 空 | 参考 PCD 路径；空则沿用 `params_file` 里的值 |
| `region_yaml` | 空 | 语义区域栅格 yaml；空则沿用 `params_file` 里的值 |
| `use_sim_time` | `false` | 是否使用仿真时钟，可选 `true` / `false` |
| `params_file` | `<bringup>/params/params.yaml` | 节点参数文件 |

命令行覆盖规则：`map` / `use_sim_time` **总是**覆盖 `params_file` 中的同名字段；
`static_pcd` / `region_yaml` **只有非空时才**覆盖，留空表示「听 params_file 的」。

需要额外图层时：

```bash
ros2 launch map_server map_server.launch.py \
  map:=$HOME/nav2027_origin/src/bringup/map/601_left.yaml \
  region_yaml:=$HOME/nav2027_origin/src/bringup/map/region_red.yaml
```

### 1.2 只作为库使用

本包同时导出两个库和一个头目录，其他包可以 `#include "map_server/map_client.hpp"` 直接复用：

| 目标 | 输出名 | 内容 |
| --- | --- | --- |
| `map_server_core` | `liborigin_navigation_map_core.so` | 纯算法，9 个 cpp，不依赖 rclcpp |
| `map_server_ros` | `libmap_server_ros.so` | ROS 适配层 + `MapClient`，依赖 `map_server_core` |
| `map_server_node` | `lib/map_server/map_server_node` | 可执行节点 |

`CMakeLists.txt` 里有 `option(MAP_SERVER_CORE_ONLY "Build pure C++ MapServer without ROS" OFF)`，
置 `ON` 可以脱离 ROS 单独编译 `map_server_core`。

---

## 2. 接口

### 2.1 发布（7 个话题 + 1 个定时器）

全部使用 `QoS(1).reliable().transient_local()`，即 latched 语义 —— **后启动的订阅者也能立刻拿到最后一帧**。

| 话题 | 类型 | 频率 | 说明 |
| --- | --- | --- | --- |
| `/map_server/static` | `map_server/StaticMap` | 启动一次 / 时钟回退一次 | 不可变的静态层：占据、区域 id、高度、深度、车体轮廓 |
| `/map_server/derived` | `map_server/DerivedMap` | 版本变化时 | 融合障碍 + 距离场 + 浮点代价 + 碰撞掩码 + 各阶段耗时 |
| `/map_server/dynamic` | `map_server/DynamicObstacles` | 几何变化时 | 动态障碍：点云掩码格 + 圆形障碍列表 |
| `/map_server/status` | `map_server/MapStatus` | 每个 tick（`update_frequency`） | 轻量心跳：版本水位 + 三源健康 + 工作线程错误 |
| `/map_server/costmap` | `nav_msgs/OccupancyGrid` | 版本变化且有订阅者时 | 代价地图的 0–100 整数可视化 |
| `/map_server/esdf_grid` | `nav_msgs/OccupancyGrid` | 200 ms 定时，且有订阅者时 | 距离场的灰度可视化 |
| `/map` | `nav_msgs/OccupancyGrid` | 与 `static` 同步 | 静态占据栅格，给 RViz / 外部工具看 |

三个「可视化」话题都做了**订阅者门控**：`get_subscription_count() == 0` 时直接不计算、不发布，
没人在 RViz 里看的时候不浪费 CPU。

`/map` 的二值化规则是 `v ? 100 : 0`（`v` 为 `uint8` 占据位），**未知格同样按占据发**，
与 `track_unknown_space: true` 的保守策略一致。

### 2.2 订阅（**仅动态模式创建**）

当 `dynamic_obstacles_enabled: false` 时，下面三个订阅者**根本不会被创建**，节点只打一行日志：

```
[map_server]: 当前仅使用静态地图，未启用点云及雷达动态障碍订阅
```

| 话题 | 类型 | 参数 | 说明 |
| --- | --- | --- | --- |
| `/cloud_registered`（可配） | `sensor_msgs/PointCloud2` | `cloud_topic` | 已定位点云。`SensorDataQoS().keep_last(1)`，且**丢弃时间戳不递增的帧** |
| `/radar/allies`（可配） | `map_server/RadarTargets` | `radar.allies_topic` | 友方雷达目标（用于自身剔除校验） |
| `/radar/enemies`（可配） | `map_server/RadarTargets` | `radar.enemies_topic` | 敌方雷达目标 |

`params.yaml` 里 `cloud_topic` 写的是 `/livox/scan`，但该话题名在 `src/` 全仓库 **零命中**，
说明当前接的是一份外部/历史配置，实际上没有生产者在发 —— 这与
`dynamic_obstacles_enabled: false` 是一致的：**现在跑的就是纯静态模式**。

### 2.3 自定义消息

8 个消息全部由本包 `rosidl_generate_interfaces` 生成：

| 消息 | 关键字段 | 用途 |
| --- | --- | --- |
| `StaticMap` | `occupancy` `region_id` `height` `depth` `footprint` `footprint_frame` | 静态层全量快照 |
| `DerivedMap` | `fused_obstacles` `distance_field` `costmap` `collision_mask` + 4 个 `*_ms` 耗时 | 派生层全量快照 |
| `DynamicObstacles` | `cloud_info` `cloud_mask` `circles` | 动态障碍几何 |
| `MapStatus` | `derived_version` `dynamic_version` `input_version` `health` `worker_error` | 心跳 |
| `DynamicHealth` | `VALID/STALE/MISSING/ERROR` + 三个 `*_age_s` + `self_filter_verified` | 三源健康 |
| `RadarTargets` | `observation_valid` `stable_ids` `time_degraded` `targets` | 雷达帧 |
| `RadarTarget` | `id` `position` `observed_at` `physical_radius_m` | 单个目标 |
| `ObstacleCircle` | `center` `radius_m` | 圆形障碍 |

**`DerivedMap` 不是 `OccupancyGrid`**（消息注释原文：`Not an OccupancyGrid`）：它用 `uint8[] fused_obstacles` +
`float32[] distance_field` + `float32[] costmap` 三套并行数组承载同一张栅格，好处是保留浮点精度、
不需要压缩量化。看 `distance_field` 的单位是**米**，不是 0–100。

---

## 3. 输入文件

`map` 指向的 yaml 是标准 ROS 地图格式，本包的读取逻辑在 `src/static_map.cpp`：

```yaml
image: 601_left.pgm
resolution: 0.05
origin: [-23, -21.8, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

**硬性要求**（违反会直接抛异常退出）：

| 项 | 要求 | 违反时报错 |
| --- | --- | --- |
| `origin[2]` | 必须为 0 | `Only axis-aligned map layers are supported` |
| `mode` | 出现则必须是 `trinary` | `Occupancy requires trinary mode` |
| 图像 | **单通道**；占据必须是 `uint8` | `Invalid single-channel layer` / `Occupancy image must be uint8` |
| 阈值 | `0 ≤ free_thresh < occupied_thresh ≤ 1` | `Invalid occupancy thresholds` |
| `negate` | 只能是 0 或 1 | `Invalid occupancy thresholds` |

二值化公式：像素值 `p = v/255`，若 `negate == 0` 则 `p = 1 - p`，最后 `occupancy = (p < free_thresh) ? 0 : 1`。
也就是说 —— **未知格（205 灰）与模糊格一律算作占据**。

可选图层（都要与主图**几何完全一致**）：

| 图层 | 参数 | 图像格式 | yaml 额外要求 |
| --- | --- | --- | --- |
| 区域语义 | `region_yaml` | `uint16` | `labels` 序列，`id` ∈ [1, 65535] 且不重复；图像里出现的 id 必须与 `labels` 完全一致 |
| 高度 | `height_yaml` | `float32` | 不允许 `NaN` / `inf` |
| 深度 | `depth_yaml` | `float32` | 不允许 `NaN` / `inf` |

未提供 `region_yaml` 时节点打日志：

```
未提供 Region 语义栅格，区域栅格查询返回 INVALID_REGION；拓扑 YAML 不受影响
```

`INVALID_REGION` 的值是 `0`（`include/map_server/grid.hpp:19`）。

---

## 4. 参数

参数有两个来源：`bringup/params/params.yaml`（整车实际使用）与本包自带的 `config/map_server.yaml`。
**当前 launch 只读 `params.yaml`**，`config/` 那份是副本，数值不同，不要当生效值看。

### 4.1 与 `map_client` 必须一致的四项

`map_client` 段是本包 `MapClient` 类的参数（由 `nav_executor` 在进程内实例化）。
两侧的**车体几何**是硬校验：`MapClient` 收到 `/map_server/static` 时会比对
`footprint` 与 `footprint_frame`，不一致就抛
`地图生产端与控制端的真实车体轮廓或轮廓坐标系不一致`，整个地图被判为不可用。

| 参数 | `params.yaml`（map_server） | `params.yaml`（map_client） | 说明 |
| --- | --- | --- | --- |
| `global_frame` | `map` | `map` | **强制等于 `map`**，否则抛 `Invalid costmap frame, robot geometry or inflation parameters` |
| `robot_base_frame` | `base_link_fake` | `base_link_fake` | 机器人位姿查询的 target frame |
| `footprint_frame` | `base_link_fake` | `base_link_fake` | 轮廓坐标系，**两侧必须相同** |
| `footprint` | `''` | `''` | 空 = 自动按 `robot_radius` 生成 32 边形 |

`footprint` 非空时按 yaml 序列解析（如 `[[0.3,0.3],[-0.3,0.3],[-0.3,-0.3],[0.3,-0.3]]`），
要求至少 3 个顶点、每个顶点是 `[x,y]`、**必须包含原点**，否则抛
`Footprint must enclose the robot origin`。

### 4.2 代价地图

| 参数 | `params.yaml` | 节点默认 | 说明 |
| --- | --- | --- | --- |
| `robot_radius` | `0.15` | `0.15` | 生成 32 边形轮廓的半径（m） |
| `inflation_radius` | `1.1` | `0.55` | 膨胀半径（m）。**`params.yaml` 里是 1.1** |
| `cost_scaling_factor` | `5.0` | `10.0` | 代价衰减系数，越大衰减越快 |
| `track_unknown_space` | `true` | `true` | 未知区域是否视为障碍 |
| `safety_margin` | `0.0` | `0.0` | 额外路径余量；注释说明「仍由原有规划/平滑配置施加，避免重复」 |
| `grid_margin_factor` | `0.7071067811865476` | 同 | 栅格离散余量系数，乘分辨率得米，当前值 = 半格对角线 |

### 4.3 更新与点云

| 参数 | `params.yaml` | 说明 |
| --- | --- | --- |
| `update_frequency` | `10.0` | 主循环 tick 频率（Hz），节点默认 20.0 |
| `dynamic_obstacles_enabled` | **`false`** | 动态障碍总开关；为 false 时不创建任何传感器订阅，并清空 `static_pcd` |
| `cloud_topic` | `/livox/scan` | 点云话题（节点默认 `/cloud_registered`） |
| `static_pcd` | `rmuc_2025.pcd` | 参考点云；用于区分「静态环境」与「新增动态障碍」 |
| `cloud_timeout` | `0.5` | 点云超过此时间未更新即视为过期（s） |
| `tf_wait_timeout` | `0.15` | 按观测时间查 TF 允许的等待窗口（s）；超时则丢弃该帧并 `reportCloudError()` |
| `max_cloud_points` | `200000` | 单帧点数上限，超限整帧拒绝 |
| `max_accumulated_points` | `500000` | 累积点数预算 |
| `accumulate_frames` | `4` | 最多累积帧数 |
| `accumulate_duration` | `0.35` | 累积时间窗口（s），与帧数共同限制 |

点云 ROI 与滤波：

| 参数 | `params.yaml` | 说明 |
| --- | --- | --- |
| `roi.min_radius` / `roi.max_radius` | `0.4` / `8.0` | 相对机器人的检测内/外半径（m） |
| `roi.min_z` / `roi.max_z` | `0.0` / `0.8` | 检测高度上下限。**注意节点默认是 `-0.45`，`params.yaml` 覆盖为 `0.0`** |
| `voxel_size` | `0.03` | 当前点云体素降采样尺寸 |
| `static_voxel_size` | `0.05` | 参考 PCD 体素降采样尺寸 |
| `static_distance_threshold` | `0.2` | 与静态 PCD 最近点距离超过此值才算动态候选 |
| `sor.neighbors` | `12` | 统计离群点滤波邻居数 |
| `sor.stddev_multiplier` | `2.0` | 标准差倍数，越小过滤越严 |
| `min_density_per_m2` | `400.0` | 二维栅格内保留为障碍所需的最小点密度 |
| `component_connection_distance` | `0.55` | 连通域分析前形态学连接距离 |
| `min_component_area` | `0.0075` | 保留的最小障碍连通域面积（m²） |

动态障碍记忆（带迟滞，防止闪烁）：

| 参数 | `params.yaml` | 说明 |
| --- | --- | --- |
| `memory.hit_rate` | `5.0` | 每秒置信度增长 |
| `memory.decay_rate` | `0.7` | 每秒置信度衰减 |
| `memory.on_threshold` | `0.6` | 达到此值判定为障碍 |
| `memory.off_threshold` | `0.25` | 降到此值才清除；必须低于 `on_threshold` |
| `memory.obstacle_timeout` | `1.0` | 超时未命中强制清除（s） |
| `memory.maximum_evidence_dt` | `0.2` | 单次命中最多计入的时间，避免断流后置信度突增 |

`memory.nominal_dt`（默认 `0.05`）在 `params.yaml` 里**没有配置**，走节点默认值。

雷达：

| 参数 | 节点默认 | 说明 |
| --- | --- | --- |
| `radar.stale_after` | `2.5` | 超过此时间判 STALE |
| `radar.confidence_half_life` | `2.0` | 置信度半衰期 |
| `radar.target_max_age` | `4.0` | 目标最大寿命 |
| `radar.active_confidence_min` | `0.25` | 视为活跃的最低置信度 |
| `radar.uncertainty_rate` / `radar.uncertainty_max` | `0.1` / `0.4` | 不确定性增长速率 / 上限 |
| `radar.max_physical_radius` | `2.0` | 物理半径上限 |
| `radar.self_id` | `-1` | 自身编号；`-1` 表示未配置，此时打警告 `雷达自身编号未配置，尚不能确认已排除自身目标` |
| `radar.allies_topic` / `radar.enemies_topic` | `/radar/allies` / `/radar/enemies` | 雷达话题 |

以上 `radar.*` 全部**未出现在 `params.yaml` 中**，当前全部走节点默认。

### 4.4 `map_client` 段（供下游使用）

| 参数 | `params.yaml` | 说明 |
| --- | --- | --- |
| `require_cloud` | `false` | 是否要求点云健康。**实际会被 `nav_executor` 强制改写成 `dynamic_obstacles_enabled` 的值** |
| `require_radar` | `false` | 是否要求雷达健康 |
| `map_timeout` | `1.0` | 状态心跳最大时效（s）；注意这不是「静态图要定期重算」 |
| `transform_tolerance` | `0.5` | 位姿 TF 允许的最大数据年龄（s） |

`nav_executor` 启动时会读 `params.yaml` 的 `map_server.ros__parameters.dynamic_obstacles_enabled`，
把 `require_cloud` 强制覆盖成同值。所以**静态模式下绝不会去等一个不存在的点云**。

---

## 5. 内部结构

```
输入文件 (pgm/yaml + 可选 region/height/depth + 可选 PCD)
        │
        ▼  loadStaticMap()  ← 启动时一次
  ┌─────────────────┐
  │  StaticMap      │  不可变，/map_server/static 发一次
  └─────────────────┘
        │
        ├──── updateRegisteredCloud()  ← 动态模式，每个 tick 最多处理一帧
        ├──── updateRadarAllies() / updateRadarEnemies()
        │
        ▼  后台线程 MapServer::run()   ← 融合 + EDT + 代价 + 掩码
  ┌─────────────────┐
  │  DerivedMaps    │  版本号递增，/map_server/derived
  └─────────────────┘
```

三条线索要分清：

| 层 | 谁算 | 什么时候 | 发布物 |
| --- | --- | --- | --- |
| 静态层 | 主线程，启动时 | 一次（时钟回退会重发） | `/map_server/static`、`/map` |
| 派生层 | **后台 worker 线程** | 输入变化或 `update_frequency` 到点 | `/map_server/derived` |
| 动态层 | 后台 worker 线程 | 几何变化 | `/map_server/dynamic` |

worker 线程独立于 ROS 回调，所以 EDT 再慢也不会把 `tick` 卡住；反过来如果 worker 卡死，
`MapStatus.health.map_error` 会在超过 `processing_timeout`（默认 `0.25 s`）后置真，
下游 `MapClient` 立即停止使用该地图。

### 5.1 版本号与时钟回退

`tick()` 第一件事是检查时钟：

```cpp
if (time < last_time_)   // ROS 时间回退
{
  ++producer_id_;
  published_ = 0; visualized_ = 0; debug_version_ = 0; dynamic_version_ = 0;
  publishStatic();       // 重发静态层
}
```

`producer_id_` 初值是 `steady_clock` 的纳秒数。**`producer_id` 变化 = 生产端换代**，
`MapClient` 会丢弃上一代的所有快照，避免混用两套几何。所以用 `ros2 bag` 回放、
gazebo 重置、`use_sim_time` 切换时都不会出现「新旧图串味」。

### 5.2 两个可视化话题的换算公式

`/map_server/costmap`（`v` 为浮点代价）：

```cpp
std::isfinite(v) ? static_cast<int8_t>(std::clamp((v - 1) * 20.0f, 0.0f, 99.0f)) : 100
```

即：代价 1 → 0，代价 6 → 99，非有限值（`inf`，即不可通行）→ 100。

`/map_server/esdf_grid`（`d` 为距离场，单位米）：

```cpp
std::isfinite(d) ? static_cast<int8_t>(lround(100.0 * clamp((d - min) / (max - min), 0, 1))) : -1
```

**按当前帧的有限 min/max 做线性归一化**，所以灰度是相对的，跨帧比较没有意义。
代码注释说明这是对齐 bit-nav `/rog_map/field` 的 Intensity 映射。`inf` 距离 → `-1`。

### 5.3 `static_pcd` 的路径补全规则

`ros/map_server_node.cpp` 里对 `static_pcd` 有三条分支：

1. 以 `package://` 开头 → 解析成 `get_package_share_directory(<pkg>) + <rest>`；
2. 绝对路径或带目录的相对路径 → 原样使用；
3. **纯文件名** → 拼接成 `/home/ubuntu/jazzy/sim_origion_nav/PCD/<文件名>`。

第 3 条是**移植遗留**：`/home/ubuntu/...` 在本车（`sb@sb`）上不存在。
当前 `dynamic_obstacles_enabled: false`，`files.static_pcd` 在进分支前就被 `clear()` 了，
所以**暂时无害**；一旦要开动态障碍，必须把 `static_pcd` 写成绝对路径，否则会在
`loadStaticMap` 阶段失败或静默拿不到参考点云。

---

## 6. 与其他包的协作

```
bringup/startup.launch.py ──include──► map_server.launch.py（map = 601_left.yaml）
                                              │
                                              ▼
                                        map_server_node
                                              │  /map_server/static
                                              │  /map_server/derived
                                              │  /map_server/dynamic
                                              │  /map_server/status
                                              ▼
                                    MapClient（库，进程内实例）
                                              │
                                              ▼
                                       nav_executor
```

`MapClient` 是本包 `map_server_ros` 库导出的一个 `rclcpp::Node` 子类，
`nav_executor` 里以 `"navigation_map_client"` 为名实例化（`nav_executor_node.cpp:1034`），
参数从 `params.yaml` 的 `map_client:` 段读（`mapClientOptions()`）。

因此 **`map_server` 必须先启动**。没起来时 `MapClient` 的 `view()` 是空的，
`nav_executor` 会停在 `WAITING_FOR_MAP`。

下游能用到的接口（`map_view.hpp` / `map_client.hpp`）：

| 方法 | 作用 |
| --- | --- |
| `view()` | 取当前冻结快照（`shared_ptr<const MapView>`） |
| `isCurrent()` / `isCurrent(view)` | 快照是否仍然有效 |
| `isUpdating()` | 是否正在重建 |
| `getRobotPose(pose, stamp)` | 查 `map → robot_base_frame` 的位姿（带 `transform_tolerance` 校验） |
| `footprintInBaseFrame(stamp)` | 把轮廓变换到 `base_link_fake` |
| `map.sampleDistance(x, y, sample)` | 一次插值同时拿到米制距离与世界坐标梯度 |
| `map.clearanceMask(radius)` | 生成「净空掩码」，边界 `< radius` 的格子也判为占用 |
| `map.regionAt(p)` | 区域 id 查询（`Eigen::Vector2d`），无图层或越界时返回 `INVALID_REGION`(0) |

---

## 7. 调试

```bash
# 地图是否出来了（尺寸 / 分辨率 / 原点）
ros2 topic echo /map --once --field info

# 心跳与版本水位：derived_version 一直不涨说明后台没算出新图
ros2 topic echo /map_server/status

# 三源健康（静态模式下 cloud 应为 MISSING 或 STALE，不影响使用）
ros2 topic echo /map_server/status --field health

# 车体轮廓（应该是 32 个点）
ros2 topic echo /map_server/static --once --field footprint

# 各阶段耗时（单位 ms），排查 EDT 是否拖慢
ros2 topic echo /map_server/derived --once --field edt_ms
```

RViz 里看代价地图：Add → By topic → `/map_server/costmap` → Map。
看距离场：`/map_server/esdf_grid`，注意灰度是按当前帧 min/max 归一化的。

排查启动失败的三个高频异常：

| 日志 | 原因 |
| --- | --- |
| `Invalid costmap frame, robot geometry or inflation parameters` | `global_frame` 被改成了非 `map`，或半径/膨胀/系数非法 |
| `Only axis-aligned map layers are supported` | yaml 的 `origin` 第三个分量为非 0（有旋转） |
| `Occupancy requires trinary mode` | yaml 里写了 `mode: scale` 之类 |

---

## 8. 已知问题

| 问题 | 影响 |
| --- | --- |
| `static_pcd` 纯文件名硬编码补 `/home/ubuntu/jazzy/sim_origion_nav/PCD/` | 本车路径不存在；开动态障碍时必须写绝对路径 |
| `params.yaml` 的 `cloud_topic: /livox/scan` 在 `src/` 内零命中 | 当前没有生产者；但 `dynamic_obstacles_enabled: false`，暂时不触发 |
| `params.yaml` 的 `static_pcd: rmuc_2025.pcd` 是纯文件名 | 与上一条同源，静态模式下被 `clear()`，暂不影响 |
| `config/map_server.yaml` 与 `params.yaml` 数值不同（`config/` 为 `footprint_frame: base_link`、`inflation_radius: 0.55`、`static_pcd: rmuc2026.pcd`；`params.yaml` 为 `base_link_fake`、`1.1`、`rmuc_2025.pcd`） | `config/` 那份**不生效**，但 `footprint_frame` 不一致会误导排查 —— 改用它会立即触发「车体轮廓坐标系不一致」 |
| `radar.*` 一组参数未写进 `params.yaml`，全部走节点默认 | 想调雷达行为必须显式补进 `params.yaml` |
| `bringup/startup.launch.py` 里 `map` 写死 `601_left.yaml`，无 launch 参数可覆盖 | 换地图必须改源码或直接单独起 `map_server` |
