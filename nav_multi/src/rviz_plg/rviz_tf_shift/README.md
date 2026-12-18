# RViz TF 调整与赛前自检面板

`rviz_tf_shift` 在 RViz 中提供 TF 调整控件和四行赛前自检：`MapServer`、`NavExecutor`、`串口`、`cmd_vel_chassis`。自检每 500 ms 刷新一次，检测的是 ROS 图中节点、服务和收到的消息；它不会代替地图或导航节点，也不会调用导航服务。

## 安装、布局与使用

在工作区根目录执行：

```bash
colcon build --packages-select rviz_tf_shift
source install/setup.bash
ros2 launch bringup startup.launch.py
```

重新构建后需要**重新启动 RViz** 才能加载新的面板库。面板上方左侧是方向盘，右侧是 X、Y、Rot 数值框和“强制发布”；按钮把当前数值写入供 `map->odom` 调整使用的共享内存，并非修改 YAML 文件。下方是自检区；当 Dock 较矮时可以在面板内滚动查看。

启动 RViz 后，`Rviz2Panel` 会放在左侧 `Displays` 上方，旧配置里保存的相反 Dock 顺序也会被调整。可以拖动两者之间的分割线微调高度，再用 RViz 的 **Ctrl+S**（或 File → Save Config）保存当前窗口比例；确认保存目标是实际加载的 `default_view.rviz`。保存窗口布局与上方的“强制发布”无关。

## 灯色及通用问题

| 灯色 | 含义 |
| --- | --- |
| 灰色 | 面板刚创建、尚未完成检测，或 RViz ROS 节点未初始化。 |
| 绿色 | 该行所有检查通过。 |
| 黄色 | 仅 NavExecutor 使用：服务及心跳正常，但当前处于恢复或可重试失败状态。 |
| 红色 | 该行至少有一个条件未满足；详情区可同时列出多个原因。 |

若出现 **“无法取得 RViz ROS 节点”**，表示面板未能从 RViz 获取 ROS 节点，自检无法订阅或查询；先查看 RViz 启动日志和 ROS 环境，重新启动 RViz。

以下超时基于**本机接收时间**，不是消息头的 ROS 时间戳。刚启动后还未收到第一条消息时出现“尚未收到”是正常过渡状态；持续出现则按下表排查。

## MapServer

绿色需要 `/map_server` 在线、`/map_server/status` 心跳在 **1500 ms** 内、`derived_version > 0`、`worker_error` 为空、`health.map_error` 为 false，且点云健康状态不是 `STALE` 或 `ERROR`。绿色时显示“派生地图版本 N”。静态地图模式下点云状态 `MISSING` **不会**导致红灯。

| 面板显示 | 意思与排查方向 |
| --- | --- |
| `/map_server 未启动` | ROS 图找不到地图节点；查看启动终端中 `map_server_node` 是否退出、地图 YAML/图像路径是否可读，以及节点启动错误。RViz 无地图时先检查这一项。 |
| `尚未收到 /map_server/status` | 尚未收到状态消息；检查节点是否已启动并发布该话题。 |
| `/map_server/status 超时 N ms` | 收到过状态，但最近 1500 ms 未再更新；检查节点是否退出、卡住或 ROS 通信是否中断。 |
| `派生地图未就绪` | `derived_version == 0`；地图节点尚未完成派生地图生成，检查地图处理日志。 |
| `地图计算异常: ...` | `worker_error` 非空，冒号后是地图节点给出的原始错误；按该错误检查地图输入或计算流程。 |
| `地图健康状态异常` | `health.map_error == true`，查看地图节点日志和同一行其他错误。 |
| `动态点云过期或异常` | 云数据健康状态为 `STALE` 或 `ERROR`；动态模式下检查点云输入、时间戳与 TF。静态模式 `MISSING` 是允许的。 |

只在 RViz 中放入一个 `.pgm` 文件不会自动发布 `/map`；地图节点通过对应的 `.yaml` 加载图像。可用以下命令确认地图节点和话题（在运行 ROS 的终端中）：

```bash
ros2 node list
ros2 topic info /map --verbose
ros2 topic echo /map_server/status --once --qos-durability transient_local
```

## NavExecutor

绿色要求三个节点（`/nav_executor`、`/navigation_map_client`、`/topology_planner`）都在线、四个服务已就绪、`/nav_executor/footprint` 心跳在 **1500 ms** 内，且状态是 `IDLE`、`PLANNING`、`PATH_READY` 或 `SUCCEEDED`。绿色时显示当前状态。

| 面板显示 | 意思与排查方向 |
| --- | --- |
| `/nav_executor`、`/navigation_map_client` 或 `/topology_planner 未启动` | 对应节点未在 ROS 图中发现；检查导航进程及启动终端。三个名字可能分别报错。 |
| `/nav_executor/cancel`、`/nav_executor/replan`、`/nav_executor/emergency_stop` 或 `/nav_executor/reset_emergency_stop 服务不可用` | 对应 Trigger 服务尚未就绪；检查导航节点是否正常完成启动。这只是就绪查询，面板**不会调用**这些服务。 |
| `尚未收到 /nav_executor/footprint` | 尚未收到主循环发布的轮廓 Marker；检查主循环、轮廓生成所需的地图/TF 和节点日志。 |
| `/nav_executor/footprint 超时 N ms` | 曾收到 Marker，但超过 1500 ms 没有新消息；检查主循环是否卡住、节点是否退出，或轮廓是否因地图/TF 不可用而无法发布。 |
| `尚未收到 /nav_executor/state` | 未收到任务状态；检查 `/nav_executor/state` 发布情况。该话题使用 transient_local，**收到后不会因为节点发现时序而清空，也不做超时判定**；节点、服务及轮廓仍单独检查。 |
| `导航状态异常: WAITING_FOR_MAP` | 任务正在等待可用地图；检查 MapServer、地图客户端和 TF。 |
| `导航状态异常: TERMINAL_FAILED` | 任务进入终止失败状态；检查导航日志及任务失败原因。 |
| `导航状态异常: 其他值` | 状态不属于本面板识别的正常或恢复状态，需查看发布端和日志。 |

**黄色**表示上述节点、服务和心跳均正常，但任务状态为 `RECOVERING`、`RECOVERY_PENDING` 或 `FAILED`；分别表示恢复中、等待恢复、可重试失败。若同时存在节点/服务/心跳故障，则仍显示红色。

```bash
ros2 service list
ros2 topic echo /nav_executor/state --once --qos-durability transient_local
ros2 topic info /nav_executor/footprint --verbose
```

## 串口

此行检查 `/receive_from_c`、`/send_to_c` 两个节点和 `/Referee` 心跳（**1200 ms**）；`/serial/connection_time` 仅用于显示连接耗时，并非绿灯的必要条件。

| 面板显示 | 意思与排查方向 |
| --- | --- |
| `receive_from_c 未启动` / `send_to_c 未启动` | 对应串口收发节点不在 ROS 图中；检查串口启动流程和进程日志。 |
| `尚未收到 /Referee` | 尚未收到裁判系统消息；检查串口连接、收包节点及话题。 |
| `/Referee 超时 N ms` | 曾收到数据，但最近 1200 ms 没有新消息；检查串口链路和发布频率。 |
| `收发节点正常，/Referee 持续更新` | 绿灯；未获取到有效的连接耗时也可保持绿色。 |
| `...连接耗时 N s` | 绿灯，并显示从 `/serial/connection_time` 收到的秒数；不是持续连接时长。 |

```bash
ros2 topic info /Referee --verbose
ros2 topic info /serial/connection_time --verbose
```

## cmd_vel_chassis

此行只检查 `/cmd_vel_chassis`（`geometry_msgs/msg/Twist`）的接收心跳（**700 ms**）并显示最后一次收到的 `vx`、`vy`、`wz`；速度等于零也可正常显示绿色。

| 面板显示 | 意思与排查方向 |
| --- | --- |
| `尚未收到 /cmd_vel_chassis` | 面板启动后尚无消息；检查底盘速度话题的发布节点。 |
| `消息超时 N ms` 及 `vx/vy/wz` | 超过 700 ms 没有新消息，数字是最后一次收到的速度，并非当前速度；检查发布进程和话题频率。 |
| `vx=... vy=... wz=...` | 最近 700 ms 内有消息；显示实时接收值。 |

```bash
ros2 topic info /cmd_vel_chassis --verbose
ros2 topic hz /cmd_vel_chassis
```
