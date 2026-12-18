#pragma once

#include <memory>
#include <string>
#include <stdexcept>
#include <unordered_set>

#include "minco_controller/mpc_solver.hpp"
#include "minco_controller/path_trajectory.hpp"
#include "minco_controller/timed_trajectory.hpp"
#include "minco_controller/trajectory_safety.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/node.hpp"
#include "map_server/footprint.hpp"

namespace map_server {class MapClient; class MapView;}

namespace minco_controller
{
class MapChanged : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

class ControllerInfeasible : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

// MPC 预测运动存在碰撞风险
class PredictedCollision : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

class MincoMpcController
{
public:
  void initialize(
    const rclcpp::Node::WeakPtr & node, const std::string & name,
    const std::shared_ptr<map_server::MapClient> & costmap
  );
  void setPlan(
    const nav_msgs::msg::Path & path,
    const double recovery_speed = 0,
    const double recovery_acceleration = 0,
    const std::vector<std::pair<double, double>> & connector_ranges = {},
    const bool seamless = false,
    const Eigen::Vector2d & initial_velocity = Eigen::Vector2d::Zero()
  );
  // 与 PathTrajectory 严格互斥：直接消费 L3 连续时空轨迹，禁止二次梯形重参数化。
  void setTimedTrajectory(
    std::shared_ptr<const TimedTrajectory> trajectory,
    bool seamless = false
  );
  bool hasTimedTrajectory() const {return timed_trajectory_ != nullptr && timed_trajectory_->valid();}
  std::shared_ptr<const TimedTrajectory> activeTimedTrajectory() const {return timed_trajectory_;}
  // 采样当前执行轨迹在未来 ROS 时刻 ros_time_ns 处的名义运动状态 (map 系 p, v, a)，用于未来锚点热切。
  bool sampleCurrentReference(
    int64_t ros_time_ns,
    Eigen::Vector2d & pos,
    Eigen::Vector2d & vel,
    Eigen::Vector2d & acc
  ) const;
  // 校验当前执行轨迹从 from_ros_ns 到 to_ros_ns（及末尾制动包络）在指定地图快照上是否安全。
  bool checkCurrentTrajectorySafeUntil(
    const map_server::MapView & snapshot,
    const map_server::Footprint & footprint,
    int64_t from_ros_ns,
    int64_t to_ros_ns,
    double robot_yaw
  ) const;
  double maxLateralAcceleration() const {return max_lateral_acceleration_;}
  double normalBrakingDeceleration() const {return normal_braking_deceleration_;}
  double controlDelay() const {return control_delay_;}
  void setVelocityFieldOptions(const map_server::VelocityFieldOptions & options);
  // 必须在停稳、设置 Recovery 路径后传入冻结的初始接触状态
  void setRecoveryContacts(const RecoveryContacts & contacts);
  void reset();
  void notifyZeroCommandPublished();

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & measured_speed,
    nav_msgs::msg::Path * prediction_path = nullptr         // 空指针表示不需要预测轨迹的调用方仍然可以只传两个参数
  );

private:
  void checkPrediction(
    const std::vector<State> & prediction,
    const std::string & stage,
    const TrajectorySafety & field,
    size_t start_index = 0,
    double start_time = 0.0,
    double step_dt = 0.0
  ) const;

  rclcpp::Node::WeakPtr node_;
  std::shared_ptr<map_server::MapClient> costmap_;
  MPCConfig config_;
  std::unique_ptr<MpcSolver> solver_;
  PathTrajectory trajectory_;
  std::shared_ptr<const TimedTrajectory> timed_trajectory_;
  int64_t last_sample_ros_ns_{0};
  std::string plan_frame_;
  double reference_speed_{0.6}, reference_acceleration_{1.0}, reference_yaw_rate_{1.0};
  double max_lateral_acceleration_{2.5};
  bool normal_braking_check_enabled_{true};
  double normal_braking_deceleration_{4.5};
  double control_delay_{0.10}, output_delay_{0.025};
  double deadzone_{0.02}, velocity_noise_threshold_{0.03}, fixed_wz_{0.0};
  double progress_time_{0.0}, collision_margin_{0.02};
  bool small_gyro_mode_{true};
  bool recovery_mode_{false};
  RecoveryContacts recovery_contacts_;
  double recovery_acceleration_{0.0};
  double connector_speed_{0.8};
  map_server::VelocityFieldGenerator velocity_field_;
  TrajectorySafetyCache safety_cache_;
};
}  // namespace minco_controller
