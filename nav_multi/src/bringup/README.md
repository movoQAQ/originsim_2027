# bringup —— 整车启动入口

本包是整车唯一的启动入口，负责把雷达、定位、TF、地图、串口、裁判、RViz 按依赖顺序拉起来。
包内**没有任何可执行文件**，只有 launch 与配置文件，因此只能用 `ros2 launch`，不能用 `ros2 run`。

---

## 1. 启动

```bash
cd ~/nav2027_origin
source install/setup.sh
ros2 launch bringup startup.launch.py
```

`startup.launch.py` 会拉起以下节点：

| 节点 / launch | 作用 |
| --- | --- |
| `livox_ros_driver2/msg_MID360_launch.py` | 启 MID360 雷达驱动 |
| `backend/backend.launch.py` | 全局定位，默认 GTSAM，仿真自动用出生点初值（实车等待 /initialpose），UWB 关闭 |
| `adaptive_lio/run.launch.py` | 激光惯性里程计，发布 `/odom` 与 TF |
| `modify_map_to_odom/modify.launch.py` | 建立 `map` 与 `odom` 的关系 |
| `bringup/tf.launch.py` | 广播 `aft_mapped→livox_frame`、`map→buff`、`map→outpost` |
| `rm_serial/rm_serial.launch.py` | 下位机串口通信 |
| `dec_tree` 的 `referee_fake` | 假裁判系统，10 Hz 发布 `/Referee` |
| `rclcpp_components/component_container` | 组件容器（当前未加载任何组件） |
| `rviz2` + `rviz/` 下指定的一份配置 | 可视化（**不分红蓝，全局单份**） |
| `map_server/map_server.launch.py` | 加载 `map/` 下指定的二维地图，发布 `/map` |
| `fake_baselink/fake_baselink.launch.py` | 发布 `base_link` |

`startup.launch.py` 中**默认不启动**的内容（源码中处于注释状态）：`point_lio`、
`nav_executor`、`dec_tree` 的 `root` / `root_simple`、`region_behavior`、`check_invincible`、
`calculate_attack_pose_if_available`、`Sentry_state`，以及 `sc_relocalization`。需要时单独启动，见第 4 节。

---

## 2. launch 参数

| 参数 | 默认值 | 来源 | 说明 |
| --- | --- | --- | --- |
| `self_color` | `red` | `params/global_config.yaml` 的 `self_color` | 己方颜色 |
| `use_fake_referee` | `true` | `params/global_config.yaml` 的 `use_fake_referee` | 是否启用假裁判 |

命令行可覆盖：

```bash
ros2 launch bringup startup.launch.py self_color:=blue
ros2 launch bringup startup.launch.py use_fake_referee:=false
```

**注意**：`self_color` 现在只在四处生效——`.items() ` 传给 `rm_serial`、传给 `dec_tree` 的
`root` / `root_radical` / `root_simple`、传给 `calculate_attack_pose_if_available`、
以及决定 `region_behavior` 用哪份 `region_map`。
**RViz 配置和二维地图已改为不分红蓝**，切换颜色不会再影响二者。

`tf.launch.py` 的 `buff` / `outpost` 坐标读取的是 `global_config.yaml` 中的**静态值**，
按 `self_color` 二选一，不随命令行 `self_color:=` 变化（因为它读的是 yaml 原始值 `self_color_yaml`）。
切换颜色时须同时修改 `global_config.yaml` 的 `self_color`。

---

## 3. 配置文件

### 3.1 `params/global_config.yaml`

顶层字段：

| 字段 | 当前值 | 用途 |
| --- | --- | --- |
| `self_color` | `red` | 己方颜色 |
| `use_fake_referee` | `true` | 假裁判开关 |
| `rviz` | `default_view.rviz` | **不分红蓝**，全局唯一一份 RViz 配置 |
| `map` | `601_left.yaml` | **不分红蓝**，全局唯一一份二维地图 |
| `region_map.red` / `.blue` | `0804_red.yaml` / `0804_blue.yaml` | 供 `region_behavior` 使用的区域语义图（按半场划分，红蓝不对称） |
| `buff` | 红 / 蓝各一组 `x`、`y` | `map→buff` 静态 TF 的平移量 |
| `outpost` | 红 / 蓝各一组 `x`、`y` | `map→outpost` 静态 TF 的平移量 |

**改地图 / 换视角，只改这一处**：

```yaml
rviz: default_view.rviz
map: 601_left.yaml
```

改完必须重新编译，因为 `config` 与 `params` 目录是安装到 `install/` 的：

```bash
colcon build --packages-select bringup
```

> 注意：`colcon build` 只会覆盖、不会清理已安装的旧文件。若此前装过 `pcd_map`，
> 需要手动 `rm -rf install/bringup/share/bringup/pcd_map`。

### 3.2 `params/params.yaml`

`map_server`、`nav_executor`、`topology_planner`、`map_client` 的节点参数。作为 `params_file`
传给 `map_server.launch.py`，同时也被 `nav_executor` 的 launch 引用。

### 3.3 `map/`

二维占据栅格地图目录，以 `xxx.pgm` + `xxx.yaml` 成对存放。当前 `map_server` 加载的是
`601_left.yaml`（`resolution: 0.05`，`origin: [-23.0, -21.8, 0]`，对应 662×697 栅格，
物理尺寸 33.1×34.85 m）。

该目录中另有大量历史地图（`0804`、`whr`、`rmuc_2025` 等），保留供切换使用。

### 3.4 `rviz/`

RViz 配置文件目录。当前使用 `default_view.rviz`。`nav2_red.rviz` / `nav2_blue.rviz` 保留但不再被引用。

### 3.5 `pcd_map/`

点云地图数据库（`.pcd` / `.pcd_db`），供 `sc_relocalization` 使用。
**已从 `INSTALL_TO_SHARE` 中移除**，不再安装到 `install/`；`src` 下的源文件保留。
`sc_relocalization` 目前也不在启动列表里，其 `run.launch.py` 的 `map_path` 默认值仍指向
`/home/sb/origin_nav2026_developing/601-0616.pcd_db`（另一套部署路径，需重新启用时注意核对）。

---

## 4. 单独启动未启用的模块

```bash
# 重定位（需自行确认 map_path 指向正确的 pcd_db）
ros2 launch sc_relocalization run.launch.py map_path:=/绝对路径/xxx.pcd_db

# 导航
ros2 launch nav_executor navigation_launch.py

# 区域行为
ros2 launch region_behavior region_behavior.launch.py
```

---

## 7. 已知问题

| 问题 | 影响 |
| --- | --- |
| `self_color` 未以参数形式传给 `tf.launch.py` 的坐标逻辑 | 命令行 `self_color:=blue` 不会改变 `buff` / `outpost`，仍用 `global_config.yaml` 里的原始颜色值 |
| `tf.launch.py` 中 `aft_mapped→base_link` 与 `map→odom` 两个 TF 被注释 | 分别改由 `aft_mapped→livox_frame` 与 `modify_map_to_odom` 承担 |
| 组件容器 `container` 未加载任何 `ComposableNode` | 该容器当前为空转状态 |
| `package.xml` 中三处 `TODO` 与 13 个缺失的 `exec_depend` | `rosdep` 无法完整解析依赖 |
| `map_server` 内部 `static_pcd` 相对路径兜底指向 `/home/ubuntu/jazzy/sim_origion_nav/PCD/` | 仅当 `static_pcd` 写裸文件名时触发；当前写的是 `rmuc_2025.pcd_db`，未命中该分支 |
| `sc_relocalization/run.launch.py` 的 `map_path` 默认值指向 `origin_nav2026_developing` | 该路径属另一套部署，与本工作空间无关；重新启用前需改 |

