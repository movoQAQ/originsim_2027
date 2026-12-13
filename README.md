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
