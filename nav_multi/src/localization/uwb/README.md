# UWB

uwb::uwb_alignment 是独立的 ament C++ 库，负责时间校验、重复抑制、天线轨迹对齐与位置残差。
backend/apps/node_uwb.cpp 负责 /uwb_pose (PoseStamped) 和 TF，避免重复订阅和重复发布。
统一配置在 ../backend/config/backend.yaml，默认关闭。启用前需标定 zero_pose、
antenna_position_body 和 time_offset_seconds。默认 use_z 为 false。
