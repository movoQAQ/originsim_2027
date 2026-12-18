# nav_executor —— 异步拓扑导航执行器

接收外部目标点，完成全局拓扑规划、路径平滑、MPC 局部控制与异常恢复，最终向底盘输出速度指令。

本包同时提供**可执行文件**与 **launch 文件**，两者都可以用，整车场景推荐用 launch（会一并带上参数文件）。

---

## 1. 启动

```bash
cd ~/nav2027_origin
source install/setup.sh
ros2 launch nav_executor navigation_launch.py
```

`navigation_launch.py` 只启动一个节点 `nav_executor_node`。`bringup_launch.py` 是对它的 include 包装，
参数与默认值完全相同，用哪个都可以。

包内**没有**集成进 `bringup/startup.launch.py`，整车启动后需要单独拉起。

### 启动参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `namespace` | 空 | 顶层命名空间 |
| `use_sim_time` | `false` | 是否使用仿真时钟 |
| `params_file` | `<bringup>/params/params.yaml` | 参数文件全路径 |
| `topology_file` | 空 | 覆盖 `TopoPlanner.topology_yaml`；为空则使用 `params_file` 中的值 |
| `use_respawn` | `false` | 崩溃后是否自动重启 |
| `log_level` | `info` | 日志级别 |

launch 内部会把 `params_file` 通过参数 `navigation_params_file` 传给节点自身，
节点据此为内部的 `navigation_map_client` 构造 `NodeOptions`（读取其中 `map_client` 段）。
因此 `--params-file` 必须指向包含 `map_client:` 段的文件，缺该段会抛
`缺少地图客户端参数` 并退出。

---

## 2. 接口

### 2.1 订阅

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `goal_pose` | `geometry_msgs/PoseStamped` | 目标点。`header.frame_id` 不可为空，否则拒绝；不在 `map` 系时会自动做 TF 转换（0.1 s 超时）；四元数会被归一化 |

目标被拒绝的三种情况（只告警，**不会取消正在执行的任务**）：

- `header.frame_id` 为空 → `目标未指定坐标系`
- 位置或四元数含非法值 / 模长过小 → `目标位置或朝向数据无效`
- 急停尚未解除 → `目标被拒绝：急停尚未解除，请先解除急停再发送目标`

重复目标（与当前目标距离小于 `goal_tolerance`）会被直接忽略，保持当前路径。

### 2.2 发布

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `plan` | `nav_msgs/Path` | 当前完整路径；无路径时也发布空路径，用于撤销 RViz 中的残留 |
| `plan_original` | `nav_msgs/Path` | 平滑前的原始全局路径 |
| `plan_smoothed` | `nav_msgs/Path` | 平滑后的路径 |
| `/nav_executor/footprint` | `visualization_msgs/Marker` | 车体轮廓，随 tick 刷新 |
| `nav_executor/goal_id` | `std_msgs/UInt64` | 当前目标编号。**节点启动时立即发布一次**，之后每次任务状态变化都发 |
| `nav_executor/state` | `std_msgs/String` | 任务状态名，见下表 |
| `nav_executor/segment` | `std_msgs/String` | 当前段信息，格式 `<index>/<total> <CONNECTOR\|NORMAL> <connector_id> <action>` |
| `/serial/gimbal_region_cmd` | `rm_interfaces/GimbalRegionCmd` | 通道区域低头指令，仅 `connector_executor.enabled` 为真时创建 |

任务状态（`nav_executor/state`）取值：

| 值 | 含义 |
| --- | --- |
| `IDLE` | 无任务 |
| `WAITING_FOR_MAP` | 已收到目标，等待地图或定位就绪 |
| `PLANNING` | 规划中 |
| `PATH_READY` | 路径已就绪，正在执行 |
| `RECOVERING` | 正在脱困 |
| `RECOVERY_PENDING` | 等待脱困条件满足 |
| `TERMINAL_FAILED` | 连续失败，任务终止 |
| `SUCCEEDED` | 到达目标 |
| `FAILED` | 本轮规划或执行失败（可能重试） |

### 2.3 服务

全部为 `std_srvs/srv/Trigger`。

| 服务 | 行为 |
| --- | --- |
| `nav_executor/cancel` | 取消任务、停止执行器、作废旧规划 |
| `nav_executor/replan` | 重新规划当前目标；无活动目标时返回 `No active goal` |
| `nav_executor/emergency_stop` | **锁存式急停**，发布零速度指令。之后所有目标都会被拒绝 |
| `nav_executor/reset_emergency_stop` | 解除急停。**同时会取消当前任务**，须重新下发目标 |

调用示例：

```bash
ros2 service call /nav_executor/cancel std_srvs/srv/Trigger {}
ros2 service call /nav_executor/replan std_srvs/srv/Trigger {}
ros2 service call /nav_executor/emergency_stop std_srvs/srv/Trigger {}
ros2 service call /nav_executor/reset_emergency_stop std_srvs/srv/Trigger {}
```

**急停是锁存的**：一旦触发，节点不会自动恢复，必须显式调用 `reset_emergency_stop`，
且恢复后原目标已作废，需重新发送。现场调试忘记解除急停，是「发点没反应」的常见原因之一。

---

## 3. 上游依赖

`nav_executor` 不自己读取原始传感器，全部通过 `map_server` 的客户端接口取地图与位姿。

| 依赖项 | 来源 | 缺失后果 |
| --- | --- | --- |
| 占据栅格 / ESDF / 派生层 | `map_server` 的 `MapClient` | 停在 `WAITING_FOR_MAP` |
| 机器人位姿 TF | `map_server` 参数 `robot_base_frame`（默认 `base_link_fake`） | 有目标也不开始规划 |
| 里程计 | 参数 `odom_topic`（默认 `/odom`） | 无法做速度闭环 |
| 速度输出 | 参数 `cmd_vel_topic`（默认 `/cmd_vel`） | 规划正常但车不动 |

**启动顺序**：`map_server` 必须先起来，否则节点会一直停在 `WAITING_FOR_MAP`。

---

## 4. 参数

参数有两个来源，优先级为：命令行 > `params_file`。

| 文件 | 包含的段 | 说明 |
| --- | --- | --- |
| `bringup/params/params.yaml` | `map_server`、`map_client`、`nav_executor`、`topology_planner` | **实际使用**（launch 默认值） |
| `nav_executor/config/nav_executor.yaml` | `nav_executor`、`topology_planner` | 本包自带副本，数值与上者不同（更偏仿真调参），当前 launch 不读取 |

### 4.1 核心参数

| 参数 | `params.yaml` 值 | 说明 |
| --- | --- | --- |
| `tick_frequency` | `20.0` | 主循环频率，用于检查规划结果、任务状态与路径阻塞 |
| `controller_frequency` | `50.0` | 局部控制与速度输出频率 |
| `goal_tolerance` | `0.05` | 重复目标去重距离阈值，**不是**到点判据 |
| `xy_goal_tolerance` | `0.3` | 控制器判定到点的位置容差 |
| `yaw_goal_tolerance` | `3.14` | 到点的朝向容差，接近不限制朝向 |
| `stopped_velocity_tolerance` | `0.05` | 到点时判定平移速度已足够低 |
| `planning_timeout` | `5.0` | 单次规划总时限，含拓扑搜索与平滑 |
| `retry_delay` | `1.0` | 规划失败后的重试等待 |
| `max_planning_failures` | `3` | 重规划次数上限 |
| `odom_topic` | `/odom` | 里程计话题 |
| `cmd_vel_topic` | `/cmd_vel` | 速度指令话题 |
| `odom_timeout` | `0.5` | 里程计最大数据年龄 |
| `tf_timeout` | `0.5` | 位姿与路径 TF 最大数据年龄 |
| `control_timeout` | `0.2` | 单次控制结果的有效时限 |
| `log_enabled` | `false` | 是否输出任务状态日志 |

### 4.2 子模块开关（`params.yaml` 中均为 `false`）

| 子模块 | 开关 | 说明 |
| --- | --- | --- |
| `path_smoother` | `enabled: false` | 全路径联合 Minimum Jerk 平滑，失败安全回退 |
| `connector_executor` | `enabled: false` | 通道区域低头指令，启用后才创建 `/serial/gimbal_region_cmd` 发布者 |
| `recovery` | `enabled: false` | 规划受阻时的脱困行为 |

`route_monitor` 则是 `enabled: true`，负责偏离、卡住、路径阻塞的检测与触发重规划。

### 4.3 MPC

`MPC` 段控制局部跟踪。关键项：

| 参数 | `params.yaml` 值 | 说明 |
| --- | --- | --- |
| `dt` / `horizon` | `0.02` / `25` | 预测时域 0.5 s |
| `vx_max` / `vy_max` | `4.3` / `4.3` | 平移速度上限 |
| `omega_max` | `2.0` | 角速度上限 |
| `use_small_gyro_mode` | `true` | 小陀螺模式，车头朝向与路径切线分离 |
| `fixed_wz` | `0.0` | 小陀螺固定角速度，0 表示不主动旋转 |
| `reference_speed` | `3.0` | 参考轨迹速度上限，不是直接发布的速度 |
| `collision_margin` | `0.02` | 在已有外扩轮廓之外的额外硬碰撞净空 |

### 4.4 拓扑

`topology_planner` 段的 `TopoPlanner.topology_yaml` 指定拓扑文件，相对路径基于
`topology_global_planner` 的配置目录。当前 `params.yaml` 中未显式设置该键，
回退到包默认值；`nav_executor/config/nav_executor.yaml` 中写的是 `topo25.yaml`。

`topology_global_planner/config/` 下现有两个文件：`topo25.yaml`、`topo26.yaml`。
可用 launch 参数覆盖：

```bash
ros2 launch nav_executor navigation_launch.py \
  topology_file:=$HOME/nav2027_origin/src/navigation/topology_global_planner/config/topo26.yaml
```

---

## 5. 与其他包的协作

```
dec_tree (root / root_base / root_simple)
        │  发布 /goal_pose
        ▼
   nav_executor ──► /cmd_vel ──► 底盘
        │
        ├──► /nav_executor/goal_id   ──► dec_tree 判断目标是否已受理
        │
        └──► nav_executor/state      ──► dec_tree 判断任务是否结束
```

`dec_tree` 的 `NavExecutorAdapter`（`nav_executor_adapter.py`）在 `send_goal()` 中先检查
`goal_id` 是否为空，为空则打印 `未收到goal_id, 暂不发点` 并直接返回，**不发点**。
因此必须先启动 `nav_executor`，再启动决策树。

---

## 6. 调试

```bash
# 观察任务状态变化
ros2 topic echo /nav_executor/state

# 观察当前段
ros2 topic echo /nav_executor/segment

# 观察路径
ros2 topic echo /plan --once --field poses

# 手动下发目标（单位：米 / 四元数）
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}"
```

开启状态日志需把 `params.yaml` 中 `log_enabled` 设为 `true`，之后终端会打印
任务状态、目标编号、路径版本、重规划次数与原因。

---

## 7. 已知问题

| 问题 | 影响 |
| --- | --- |
| `params.yaml` 与 `config/nav_executor.yaml` 数值不一致 | 两处参数易混淆，`config/` 那份当前不生效 |
| 未集成进 `bringup/startup.launch.py` | 整车启动后须单独拉起，否则决策树不发点 |
