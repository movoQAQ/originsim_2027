# Small GICP

本包提供 small_gicp_localization::scan_matcher 配准库，保留原有内嵌 small_gicp 头文件。
ROS 节点、初始化、全局定位和 TF 发布已移至 ../backend。旧 launch 转发至 backend。
请构建整个后端：colcon build --symlink-install --packages-up-to backend。
