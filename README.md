# originsim

ROS 2 Jazzy Gazebo 仿真与导航联调工作空间。

## 目录

| 目录 / 文件 | 内容 |
| --- | --- |
| `gazebo/` | RMUC 2027 双 MID360 + 大 yaw 巡航 + 舵轮动力学仿真场景与模型 |
| `nav/` | 导航工作空间（独立管理，联调时自行放入） |
| `map_edit/` | 地图编辑功能包 |
| `start.sh` | 仿真与导航（含 `root_simple` 决策树）一键启动入口（强制 NVIDIA 独显） |
| `sim.sh` | 单独启动 Gazebo 仿真入口 |
| `bringup.sh` | 单独启动定位、地图与 RViz 入口 |
| `nav.sh` | 单独启动导航执行器入口 |
| `root.sh` | 单独启动 `root_simple` 巡航决策树入口 |
| `edit.sh` | 地图编辑启动入口 |

## 启动

```bash
./start.sh
```

## 底盘与大 yaw

Gazebo 通过 `gazebo/src/rm_interfaces` 软链接复用 `nav/src/serial/rm_interfaces`。首次编译前应先放好导航工作空间。仿真由 `robot_base` 直接订阅 `/serial/gimbal_region_cmd`，无需打开实车串口。

| chassis_mode | pass_special_region | 行为 |
| --- | --- | --- |
| 2 | 0 | 底盘同向变速，云台保持世界方向或按巡航开关扫描 |
| 1 | 1 | 底盘跟随大 yaw。进入 connector 的前 0.5 秒发送 500 停转标记，随后锁存首次有效相对角（度），退出后恢复模式 2 |
| 1 | 0 | 导航急停。仿真底盘输出零速度，参考实车协议仅能请求退出陀螺，不能替代硬件急停 |

模式消息由导航执行器周期发布。仿真超过 300 ms 未收到有效模式消息时恢复原速度控制。模式 2 即使平移为零也会旋转。角速度指令为 `sqrt(47) + 2 sin(πt)` rad/s，周期 2 秒，整周期均方根 7 rad/s。实际角速度受舵轮动力学、限幅和负载影响。

实车串口只传模式和角度。针对 [参考固件 b4d2f34](https://github.com/mydsn/origin_2026_autosentry/tree/b4d2f34e95a194c47c664cf7a8bb68a95cd32749) 的 [补丁](firmware/nav_spin.patch) 仅修改常规导航陀螺分支，保留原有停转、坡道、受击、异常及斜坡处理。补丁保留源文件 GBK 编码。在参考仓库根目录用 `git apply` 应用补丁后需另行编译、烧录并验证。

## 多车型启动

编辑根目录的 [robot.yaml](robot.yaml)，再运行 `./start_multi.sh`。切换车型需停止本次仿真并重新启动。这个入口使用单独编译的 `nav_multi/`，与 `./start.sh` 共用仿真互斥锁。

| robot | 模型 | 点云 |
| --- | --- | --- |
| `omni`（默认） | Sentry250 四全向轮，保留 112 个被动滚子 | 单 MID360，俯仰 30°，10 Hz，625 × 32，IMU 200 Hz |
| `swerve`（兼容 `swere`） | 原舵轮 | 原双 MID360 |

Sentry250 的原始 SDF 和网格在 `gazebo/src/rmu_gazebo_simulator/resource/models/sentry250/`。启动时 [prepare_omni.py](prepare_omni.py) 在当次日志目录生成带驱动和传感器的 SDF、导航 TF、桥接配置和单雷达 Adaptive-LIO 配置。点云从 `/livox/lidar/pointcloud` 转到 `/velodyne_points`，雷达光心按安装面上方 47 mm 计算。仿真使用 GPU 射线采样，未复现 Livox 非重复扫描时序。

进入 connector 的对齐区时，`/serial/gimbal_region_cmd` 的模式 1 和区域标志 1 同时触发 `roll_fold` 折至 90°。退出区域恢复模式 2 后展开至 0°，急停或消息中断时保留上次目标。折叠是位置控制，导航没有等待折叠完成的通行联锁。可通过 `/joint_states` 查看实际角度。
