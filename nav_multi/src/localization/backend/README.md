# 定位后端

- apps/：ROS 参数、TF、点云、里程计健康度与 UWB 接口
- src/：关键帧管理、恢复、GTSAM 4.2 IncrementalFixedLagSmoother 与观测噪声
- include/backend/：核心接口。独立依赖 ../small_gicp_localization 与 ../uwb
- config/backend.yaml：唯一配置源。backend.type 为 gtsam 或 simple。uwb.enabled 默认 false。
- test/：graph_test.cpp 与 localization_modes.py

需要带 gtsam_unstable 的 GTSAM 4.2（Jazzy 可安装 ros-jazzy-gtsam）。
本机也支持用户目录下从 apt 包提取的 ~/.local/opt/nav2027-gtsam42/opt/ros/jazzy。
在工作区根目录执行：

    source /opt/ros/jazzy/setup.bash
    colcon build --symlink-install --packages-up-to backend
    source install/setup.bash
    ctest --test-dir build/backend --output-on-failure
    python3 src/localization/backend/test/localization_modes.py
    ros2 launch backend backend.launch.py pcd_file:=/absolute/path/map.pcd

主启动文件已包含该节点，勿再启动第二份。前端保持本地 odom，不进行后端回写或自动重置。
GTSAM 模式按 0.2 m、5° 或 0.5 s 选帧，窗口默认 15 s。相对运动、通过验收的配准位姿和
天线位置作为因子。UWB 使用观测时刻的 odom 坐标，转换到最近关键帧，最大间隔 1 s。
图异常时保持最后验收的变换，确认恢复后重新锚定。simple 模式沿用单步加权。
参考 https://github.com/T-DT-Algorithm/z-localization 的后端组织。未使用 SC。
## 选择初值来源

在 config/backend.yaml 的 uwb 下设置 enabled，重启定位节点后生效。

- 家里（默认 false）不订阅 UWB。等待 RViz 的 /initialpose 后，对新点云进行 GICP。
  初值表示 map 下的 base_link_frame（默认 aft_mapped）。未通过验收时不发布初值 TF。
- 赛场（true，initialize: true）等待 /uwb_pose（geometry_msgs/PoseStamped）。
  坐标单位米，frame_id 默认 uwb，时间戳必须有效，姿态字段不参与计算。
  配置 zero_pose（地图下 UWB 原点及 yaw_deg）、antenna_position_body（aft_mapped 下的天线位置）、
  time_offset_seconds（运动时刻减消息时刻）。零值是占位，需按安装和场地标定。
  默认只用 XY，initial_body_z 为初始车体高度。UWB 不可用时仍可人工给 /initialpose。
- enabled: true 且 initialize: false 时，仅在人工初始化后进行 UWB 位置辅助。

UWB 初始航向未知时绕天线搜索 360°；30 秒内至少 5 个时刻对齐的位置对，且运动基线
达到 min_baseline（默认 3 m）后，尝试水平刚体拟合。残差过大则回到全角度搜索。
匹配结果必须符合天线位置约束且连续两次一致才能生效。对称场地可能出现航向歧义。
参考 https://github.com/T-DT-Algorithm/z-localization 的时空对齐方式，采用固定标定，
不在线估计时间偏移或外参。

/localization/status（std_msgs/String）报告 WAIT_INITIALPOSE 或 WAIT_UWB、
INITIALIZING 或 INITIALIZING_UWB、NORMAL、OBS_DEGRADED、SUSPECT、RECOVERING。
连续三次配准失败后保留已验收的 TF，允许新的赛场 UWB 候选重新搜索，需两帧确认；
/odom/status 报告硬故障后停止发布并重新等待初值。前端故障本身仍需恢复里程计。

