#pragma once
#include <backend/pose_graph.hpp>
#include <small_gicp_localization/registration.hpp>
#include <uwb/alignment.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <small_gicp/ann/kdtree_omp.hpp>
#include <small_gicp/pcl/pcl_point.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <atomic>
#include <array>
#include <cstddef>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

class QSharedMemory;

namespace backend
{

class LocalizationNode : public rclcpp::Node, private small_gicp_localization::Registration
{
public:
  explicit LocalizationNode(const rclcpp::NodeOptions & options);
  ~LocalizationNode() override;

private:
  using AntennaPair = uwb::AntennaPair;
  struct Parameters : RegistrationOptions, uwb::Options
  {
    double localization_frequency{5.0};
    double publish_frequency{30.0};
    double tf_timeout{0.10};

    double prior_std{0.1};
    bool use_graph{true};
    GraphOptions graph;
    bool publish_aligned_cloud{false};
    bool enable_tf_modify{true};
    bool auto_initial_pose{false};

    std::string map_frame{"map"};
    std::string odom_frame{"odom"};
    std::string base_link_frame{"base_link"};
    std::string pcd_file;
    std::string cloud_registered_topic{"cloud_registered"};
    std::string localization_pose_topic{"localization_pose"};
    std::string aligned_cloud_topic{"gicp_aligned_cloud"};
    std::string modify_shared_memory_key{"direction"};
    std::array<double, 3> initial_tf_modify{{0.0, 0.0, 0.0}};
  };

  struct ScanFrame
  {
    std::shared_ptr<InputCloud> cloud_odom;
    Eigen::Isometry3d odom_T_base{Eigen::Isometry3d::Identity()};
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
  };

  Parameters params_;
  std::unique_ptr<PoseGraph> graph_;
  void graphFault(const std::exception & error);
  std::deque<ScanFrame> scan_buffer_;
  std::mutex scan_mutex_;
  bool new_scan_available_{false};

  std::mutex state_mutex_;
  Eigen::Isometry3d map_T_odom_{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d manual_map_T_base_{Eigen::Isometry3d::Identity()};
  bool manual_seed_pending_{false};
  bool tracking_valid_{false};
  bool transform_available_{false};
  bool modify_reference_valid_{false};
  std::array<double, 3> modify_reference_{{0.0, 0.0, 0.0}};
  std::size_t registration_request_generation_{1};
  std::deque<AntennaPair> pairs_;
  Eigen::Isometry3d uwb_guess_{Eigen::Isometry3d::Identity()};
  bool uwb_seed_{false};
  bool yaw_known_{false};
  bool seed_has_odom_{false};
  void prepareUwbSeed(const AntennaPair & pair);
  bool odom_fault_{false};
  bool needs_confirmation_{false};
  bool candidate_valid_{false};
  Eigen::Isometry3d candidate_{Eigen::Isometry3d::Identity()};
  int64_t last_scan_ns_{0};
  int64_t anchor_ns_{0};
  int64_t last_uwb_ns_{0};
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr uwb_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr health_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  std::string phase_;
  void setPhase(const std::string & phase);
  void uwbCallback(const geometry_msgs::msg::PoseStamped & msg);
  void rejectScan();
  std::size_t registration_cycle_{0};
  std::size_t consecutive_failures_{0};

  std::mutex registration_mutex_;
  std::mutex modify_mutex_;
  std::unique_ptr<QSharedMemory> modify_shared_memory_;
  std::array<double, 3> last_modify_values_{{0.0, 0.0, 0.0}};

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_pose_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr aligned_cloud_pub_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  rclcpp::TimerBase::SharedPtr localization_timer_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  void declareAndLoadParameters();
  void validateParameters();
  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg);
  void initialPoseCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr & msg);
  void publishTransform();
  void performLocalization();

  bool initializeTfModifier();
  std::array<double, 3> readTfModifyValues();
  bool writeTfModifyValues(const std::array<double, 3> & values);
  bool writeTfModifyValuesLocked(const std::array<double, 3> & values);
  Eigen::Isometry3d transformFromModifyValues(const std::array<double, 3> & values) const;
  Eigen::Isometry3d applyTfModify(
    const Eigen::Isometry3d & base,
    const std::array<double, 3> & values,
    const std::array<double, 3> & reference) const;

  bool lookupTransform(
    const std::string & target_frame, const std::string & source_frame,
    const rclcpp::Time & stamp, Eigen::Isometry3d & transform) const;
  std::shared_ptr<InputCloud> assembleSourceCloud(const std::vector<ScanFrame> & frames) const;
  void publishPose(
    const Eigen::Isometry3d & map_T_base, const rclcpp::Time & stamp,
    const MatchQuality & quality);
  void publishAlignedCloud(
    const std::shared_ptr<CovCloud> & source, const Eigen::Isometry3d & map_T_base,
    const rclcpp::Time & stamp);
};

}  // namespace backend
