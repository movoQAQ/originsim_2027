#ifndef LIDAR_ODOM_M_H__
#define LIDAR_ODOM_M_H__
#include "common/timer/timer.h"
#include "lio/lidarFactor.h"
#include "algo/point_time.h"
#include "algo/frame_commit.h"
#include "algo/lidar_geometry_quality.h"
#include "algo/lidar_sampling.h"

#include "algo/eskf.hpp"
#include "algo/cloud_filter.h"
#include "algo/imu_odom_predictor.h"
#include "algo/match_quality.h"
#include "algo/aux_time_crop.h"
#include <atomic>
#include <optional>
#include "algo/static_imu_init.h"
#include "lio/lio_utils.h"

#include <condition_variable>

#include "tools/tool_color_printf.hpp"
#include "common/timer/timer.h"
#include "common/utility.h"
#include "tools/point_types.h"

namespace zjloc
{

     struct lioOptions_m
     {
          std::string lidar_covariance_mode="fixed";
          double fixed_position_variance=0.001; // m^2 (sigma ~ 3.2cm), fixed-mode LiDAR translation observation variance
          double fixed_rotation_variance=0.00025; // rad^2 (sigma ~ 0.9deg), fixed-mode LiDAR rotation observation variance
          GeometryOptions geometry;
          double match_max_translation=2.0; // metres, hard same-time innovation limit
          double match_max_rotation=1.0; // radians, hard same-time innovation limit
          int max_consecutive_rejections=0; // 0 disables consecutive-rejection fault
          double max_uncorrected_seconds=0.0; // 0 disables uncorrected-age fault
          // Geometry/residual safeguards against weak-axis ESKF locking and voxel_map poisoning.
          double degraded_reject_min_eigenvalue=0.5;
          double weak_subspace_min_eigenvalue=2.0;
          double weak_subspace_variance_ceiling=10.0;
          double map_update_min_geometry_eigenvalue=2.0;
          double map_update_max_dominant_axis_ratio=0.85;
          double map_update_max_cost_per_residual=1.8e-4;
          int map_update_recovery_clean_frames=2;
          bool enable_high_quality_recapture=true;
          double recapture_max_innovation_score=500.0;
          double recapture_min_geometry_eigenvalue=5.0;
          double recapture_max_dominant_axis_ratio=0.75;
          double recapture_max_cost_per_residual=1.6e-4;
          int diagnostic_stride=10;
          double surf_res;
          bool log_print;
          int max_num_iteration;
          //   ct_icp
          double size_voxel_map;
          double min_distance_points;
          int max_num_points_in_voxel;
          double max_distance;
          double weight_alpha;
          double weight_neighborhood;
          double max_dist_to_plane_icp;
          double huber_delta = 0.08; // Ceres Huber loss delta, synced with EvaluateLidarGeometry
          bool enable_eskf_prior_in_ceres = true;
          double ceres_prior_lidar_noise_std = 0.02; // m, scales ESKF prior against point-to-plane residuals
          double ceres_prior_min_position_var = 1e-3; // m^2 floor to prevent double-counting with ESKF update
          double ceres_prior_min_rotation_var = 2.5e-4; // rad^2 floor to prevent double-counting with ESKF update
          bool enable_iterative_re_deskew = true;
          double re_deskew_min_rotation_rad = 0.002;
          double re_deskew_min_translation_m = 0.005;
          bool enable_voxel_rolling_replace = true;
          int voxel_replace_min_age_frames = 20;
          int transient_voxel_max_points = 3;
          int transient_voxel_max_age_frames = 30;
          int max_voxel_age_frames = 600;
          int init_num_frames;
          int voxel_neighborhood;
          int max_number_neighbors;
          int threshold_voxel_occupancy;
          bool estimate_normal_from_neighborhood;
          int min_number_neighbors;
          double power_planarity;
          int num_closest_neighbors;

          double sampling_rate;

          int max_num_residuals;
          int min_num_residuals;

          double thres_orientation_norm;
          double thres_translation_norm;
          int fov_segment_stride = 2;
          double sparse_scene_distance_thresh = 20.0;
          double sparse_nearest_neighbor_ratio = 3.0;
          double sparse_min_planarity = 0.15;
          double map_update_translation_trigger = 0.15;
          double map_update_rotation_trigger = 0.03;
          int map_update_max_skip_frames = 3;

          // Auxiliary LiDAR bundle fusion options.
          // When enabled, aux points are time-cropped to the main LiDAR scan,
          // transformed to the main LiDAR output frame, merged into the main
          // frame, and then used by the existing addSurfCostFactor() residual path.
          bool enable_aux_bundle_fusion = true;
          double aux_lidar_time_offset = 0.0; // corrected_aux_time = raw_aux_time + offset
          double aux_lidar_sync_margin = 0.01;
          double max_imu_gap_s = 0.05; // unified fatal IMU inter-sample gap threshold
          int ceres_max_inner_iterations = 5;
          int ceres_num_threads = 3;
          size_t lidar_queue_capacity = 200;
          size_t aux_lidar_queue_capacity = 200;
          size_t imu_queue_capacity = 20000;
          ESKFD::Options eskf_options;

     };

     using cloud_pub_m = OutputCloudFilterOptions;
     

     class lidarodom_m
     {
          friend struct LidarOdomTestAccess; // deterministic integration tests exercise real frame transactions
     public:
          lidarodom_m(/* args */);
          ~lidarodom_m();

          bool init(const std::string &config_yaml);

          void pushData(std::vector<point3D> &&, std::pair<double, double> data,bool is_aux,
                        std::chrono::steady_clock::time_point ingress_time = std::chrono::steady_clock::now());
          void pushData(IMUPtr imu);

          void run();
          void RequestStop() {
               {
                    std::lock_guard<std::mutex> lk(mtx_buf);
                    stopping_.store(true);
               }
               cond.notify_all();
          }
          void Fail() {
               if (!faulted_.exchange(true) && fault_callback_) {
                    fault_callback_();
               }
               RequestStop();
          }
          bool Faulted() const { return faulted_.load(); }
          void SetFaultCallback(std::function<void()> callback) { fault_callback_=std::move(callback); }
          void SetStateCallback(std::function<void(const LioStateUpdate&)> callback) { state_callback_=std::move(callback); }

          int getIndex() const { return index_frame.load(); }

          void setFunc(std::function<bool(std::string &topic_name, CloudPtr &cloud, double time)> fun) { pub_cloud_to_ros = std::move(fun); }
          void setFunc(std::function<bool(std::string &topic_name, double time1, double time2)> fun) { pub_data_to_ros = std::move(fun); }
          void setFunc(std::function<bool(const CloudPtr &cloud, const SE3 &pose, double time)> fun) { pub_scantext_data = std::move(fun); }
          void SetAsyncScanPublisher(std::function<bool(CloudPtr &&raw_cloud, const SE3 &pose, double time)> fun) { async_scan_publisher_ = std::move(fun); }
          void SetHasScanSubscriber(std::function<bool()> fun) { has_scan_subscriber_ = std::move(fun); }
          const SE3 &GetAftToBaseInv() const { return T_aft_base_inv_; }
          const cloud_pub_m &GetCloudPubOptions() const { return cloud_pub_options; }

     private:
          struct RegistrationResult
          {
               bool accepted = false;
               bool seed = false;
               bool allow_map_update = true;
               bool recaptured = false;
               bool weak_cov_inflated = false;
               double innovation_score = 0.0;
               const char *reason = "solver_unusable";
               Mat6d observation_covariance = Mat6d::Identity();
               SE3 candidate;
          };

          void loadOptions();
          /// 使用IMU初始化
          void TryInitIMU();

          /// 利用IMU预测状态信息
          /// 这段时间的预测数据会放入imu_states_里
          /// @return false when the current LiDAR frame crosses an IMU gap
          bool Predict();

          /// 对measures_中的点云去畸变
          void Undistort(std::vector<point3D> &points);

          /// 判断 aft_mapped 坐标系下的点是否落在自车滤波盒内（默认变换到 base_link 判定）
          bool IsPointInBodyBox(const Eigen::Vector3d &p_aft) const;

          std::vector<MeasureGroup> getMeasureMents();

          /// 处理同步之后的IMU和雷达数据
          void ProcessMeasurements(MeasureGroup &meas);

          void PrepareAuxPoints(const MeasureGroup &meas,
                                std::vector<point3D> &const_surf,
                                std::vector<point3D> &const_surf_aux);

          RegistrationResult RunRegistrationAndGate(cloudFrame *p_frame,
                                                    const ESKFD::Snapshot &prior);

          void LogFrameDiagnostics(const MeasureGroup &meas,
                                   const RegistrationResult &reg,
                                   const ESKFD::Snapshot &posterior,
                                   double match_ms,
                                   bool map_update_allowed) const;

          void PublishScalarDiagnostics();

          void stateInitialization();

          cloudFrame *buildFrame(std::vector<point3D> &const_surf, state *cur_state,
                                 double timestamp_begin, double timestamp_end);

          void poseEstimation(cloudFrame *p_frame, cloudFrame *p_frame_aux_publish_only,
                              bool allow_map_update);

          bool optimize(cloudFrame *p_frame, const ESKFD::Snapshot &prior);

          void lasermap_fov_segment();

          void map_incremental(cloudFrame *p_frame, cloudFrame *p_frame_aux_publish_only,
                               bool update_map, int min_num_points = 0);

          void publishFrameProducts(const SE3 &pose_of_lo, double stamp,
                                    const cloudFrame *p_frame_aux_publish_only);

          void addPointToMap(voxelHashMap &map, const Eigen::Vector3d &point,
                             double voxel_size,
                             int max_num_points_in_voxel, double min_distance_points,
                             int min_num_points);

          void addSurfCostFactor(std::vector<ceres::CostFunction *> &surf,
                                 std::vector<point3D> &keypoints, const cloudFrame *p_frame);

          // search neighbors
          std::optional<Neighborhood> computeNeighborhoodDistribution(
              const std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d>> &points);

          std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d>>
          searchNeighbors(const voxelHashMap &map, const Eigen::Vector3d &point,
                          int nb_voxels_visited, double size_voxel_map, int max_num_neighbors,
                          int threshold_voxel_capacity = 1, std::vector<voxel> *voxels = nullptr,
                          double max_sq_distance = -1.0);

          inline Sophus::SO3d r2SO3(const Eigen::Vector3d r)
          {
               return Sophus::SO3d::exp(r);
          }

     private:
          /// @brief 数据
          std::string config_yaml_;
          size_t aux_point_cursor_ = 0; // 辅助点云的索引
          StaticIMUInit imu_init_;    // IMU静止初始化
          SE3 TIL_;                   //   lidar 转换到 imu
          SE3 T_aft_base_;            //   base_link 转换到 aft_mapped (IMU)
          SE3 T_aft_base_inv_;        //   aft_mapped (IMU) 转换到 base_link
          MeasureGroup measures_;     // sync IMU and lidar scan
          bool imu_need_init_ = true; // 是否需要估计IMU初始零偏
          std::atomic<int> index_frame{1};
          std::atomic<bool> stopping_{false};
          std::atomic<bool> faulted_{false};
          lioOptions_m options_{};
          cloud_pub_m cloud_pub_options;
          size_t min_aux_points_ = 100;
          Eigen::Matrix3d R_main_aux_ = Eigen::Matrix3d::Identity();
          Eigen::Vector3d t_main_aux_ = Eigen::Vector3d::Zero();


          voxelHashMap voxel_map;

          Eigen::Matrix3d R_imu_lidar = Eigen::Matrix3d::Identity(); //   lidar 转换到 imu坐标系下
          Eigen::Vector3d t_imu_lidar = Eigen::Vector3d::Zero();     //   need init

          /// @brief 滤波器
          ESKFD eskf_;
          std::function<void(const LioStateUpdate&)> state_callback_;
          std::function<void()> fault_callback_;
          uint64_t state_sequence_=0;
          double last_accepted_lidar_stamp_=0;
          bool has_lidar_correction_=false;
          int consecutive_rejections_=0;
          int map_update_holdoff_frames_=0;
          Vec3d gyro_measurement_variance_=Vec3d::Constant(1e-5);
          MatchQuality match_quality_;
          LidarGeometryQuality geometry_quality_;
          SamplingCoverage sampling_coverage_;
          std::vector<LidarCorrespondence> final_correspondences_;
          double match_max_innovation_score_=100.0;
          bool prediction_fault_=false;
          std::vector<NavStated> imu_states_; // ESKF预测期间的状态
          IMUPtr last_imu_ = nullptr;
          double last_init_imu_stamp_ = -std::numeric_limits<double>::infinity();

          double delay_time_;
          Vec3d g_{0, 0, -9.8};

          /// @brief 数据管理及同步
          std::deque<std::vector<point3D>> lidar_buffer_;
          std::deque<std::vector<point3D>> aux_lidar_buffer_;

          std::deque<IMUPtr> imu_buffer_;    // imu数据缓冲
          double last_timestamp_imu_ = -1.0; // 最近imu时间
          double last_timestamp_lidar_ = 0;  // 最近lidar时间
          std::deque<std::pair<double, double>> time_buffer_;
          std::deque<std::chrono::steady_clock::time_point> ingress_time_buffer_;
          std::deque<std::pair<double, double>> aux_lidar_time_buffer_;


          /// @brief mutex
          std::mutex mtx_buf;
          std::condition_variable cond;

          state *current_state;

          std::function<bool(std::string &topic_name, CloudPtr &cloud, double time)> pub_cloud_to_ros;
          std::function<bool(std::string &topic_name, double time1, double time2)> pub_data_to_ros;
          // Callback for ScanContext module (world cloud + world pose)
          std::function<bool(const CloudPtr &cloud, const SE3 &pose, double time)> pub_scantext_data;
          // Async scan publication hook: receives raw world cloud + pose and filters/downsamples off the LIO thread
          std::function<bool(CloudPtr &&raw_cloud, const SE3 &pose, double time)> async_scan_publisher_;
          std::function<bool()> has_scan_subscriber_;

          pcl::PointCloud<pcl::PointXYZI>::Ptr points_world;
          bool has_last_map_maintenance_pose_ = false;
          Eigen::Vector3d last_map_maintenance_translation_ = Eigen::Vector3d::Zero();
          Eigen::Quaterniond last_map_maintenance_rotation_ = Eigen::Quaterniond::Identity();
          int last_map_maintenance_frame_ = 0;

          // Per-instance runtime diagnostic state (avoids static local leakage across instances/tests).
          bool has_speed_log_baseline_ = false;
          std::chrono::steady_clock::time_point prev_speed_log_real_time_{};
          double prev_speed_log_data_time_ = 0.0;
          Eigen::Vector3d last_dist_pos_ = Eigen::Vector3d::Zero();
          double cumulative_dist_ = 0.0;
     };
}

#endif // LIDAR_ODOM_M_H__
