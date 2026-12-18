#include "common/config.hpp"
#include "lidarodom.h"
#include <glog/logging.h>
#include <ceres/ceres.h>
#include <ceres/manifold.h>
#include <ceres/rotation.h>
#include <algorithm>
#include <cmath>
#include <memory>

#include "common/math_utils.h"
#include "common/cloudMap.hpp"
#include "tools/point_types.h"

namespace zjloc
{

     namespace
     {
          Eigen::Quaterniond NormalizeQuaternion(Eigen::Quaterniond q)
          {
               if (!std::isfinite(q.w()) || !std::isfinite(q.x()) ||
                   !std::isfinite(q.y()) || !std::isfinite(q.z()) ||
                   q.norm() < 1e-12)
               {
                    return Eigen::Quaterniond::Identity();
               }
               q.normalize();
               return q;
          }

          SE3 SafeSE3(const Eigen::Quaterniond &q, const Eigen::Vector3d &t)
          {
               return SE3(NormalizeQuaternion(q), t);
          }

          Eigen::Matrix3d RpyToMatrixRad(double roll, double pitch, double yaw)
          {
               const Eigen::AngleAxisd Rx(roll, Eigen::Vector3d::UnitX());
               const Eigen::AngleAxisd Ry(pitch, Eigen::Vector3d::UnitY());
               const Eigen::AngleAxisd Rz(yaw, Eigen::Vector3d::UnitZ());
               return (Rz * Ry * Rx).toRotationMatrix();
          }

          Eigen::Vector3d Vec3FromYaml(const YAML::Node &node, const Eigen::Vector3d &fallback)
          {
               if (!node || !node.IsSequence() || node.size() < 3)
               {
                    return fallback;
               }
               return Eigen::Vector3d(node[0].as<double>(), node[1].as<double>(), node[2].as<double>());
          }
     }

     lidarodom_m::lidarodom_m(/* args */)
     {
          current_state = new state(Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

          index_frame = 1;
          points_world.reset(new pcl::PointCloud<pcl::PointXYZI>());
          points_world->points.reserve(20000);
     }

     lidarodom_m::~lidarodom_m()
     {
          delete current_state;
     }

     void lidarodom_m::loadOptions()
     {
          auto yaml = YAML::LoadFile(config_yaml_);

          auto node = GetNode(config_yaml_);

          if (node["map_options"]) throw std::runtime_error("Retired map_options: active map uses odometry.size_voxel_map");
          if (node["odometry"])
          {
               auto odometry_node = node["odometry"];
               OPTION_CLAUSE(odometry_node, options_, surf_res, double);
               OPTION_CLAUSE(odometry_node, options_, log_print, bool);
               OPTION_CLAUSE(odometry_node, options_, max_num_iteration, int);

               OPTION_CLAUSE(odometry_node, options_, size_voxel_map, double);
               OPTION_CLAUSE(odometry_node, options_, min_distance_points, double);
               OPTION_CLAUSE(odometry_node, options_, max_num_points_in_voxel, int);
               OPTION_CLAUSE(odometry_node, options_, max_distance, double);
               OPTION_CLAUSE(odometry_node, options_, weight_alpha, double);
               OPTION_CLAUSE(odometry_node, options_, weight_neighborhood, double);
               OPTION_CLAUSE(odometry_node, options_, max_dist_to_plane_icp, double);
               OPTION_CLAUSE(odometry_node, options_, init_num_frames, int);
               OPTION_CLAUSE(odometry_node, options_, voxel_neighborhood, int);
               OPTION_CLAUSE(odometry_node, options_, max_number_neighbors, int);
               OPTION_CLAUSE(odometry_node, options_, threshold_voxel_occupancy, int);
               OPTION_CLAUSE(odometry_node, options_, estimate_normal_from_neighborhood, bool);
               OPTION_CLAUSE(odometry_node, options_, min_number_neighbors, int);
               OPTION_CLAUSE(odometry_node, options_, power_planarity, double);
               OPTION_CLAUSE(odometry_node, options_, num_closest_neighbors, int);

               OPTION_CLAUSE(odometry_node, options_, sampling_rate, double);
               OPTION_CLAUSE(odometry_node, options_, max_num_residuals, int);
               OPTION_CLAUSE(odometry_node, options_, min_num_residuals, int);

               for (const char* retired : {"icpmodel", "motion_compensation", "point_to_plane_with_distortion",
                                            "beta_location_consistency", "beta_orientation_consistency",
                                            "beta_constant_velocity", "beta_small_velocity"}) {
                    if (odometry_node[retired]) throw std::runtime_error(std::string("Retired odometry parameter: ")+retired+
                        "; migrate to point_time_model: IMU_DESKEW_END");
               }
               if (!odometry_node["point_time_model"] ||
                   odometry_node["point_time_model"].as<std::string>() != "IMU_DESKEW_END")
                    throw std::runtime_error("point_time_model must be IMU_DESKEW_END");
                OPTION_CLAUSE(odometry_node, options_, thres_orientation_norm, double);
                OPTION_CLAUSE(odometry_node, options_, thres_translation_norm, double);
                OPTION_CLAUSE(odometry_node, options_, fov_segment_stride, int);
                OPTION_CLAUSE(odometry_node, options_, sparse_scene_distance_thresh, double);
                OPTION_CLAUSE(odometry_node, options_, sparse_nearest_neighbor_ratio, double);
                OPTION_CLAUSE(odometry_node, options_, sparse_min_planarity, double);
                OPTION_CLAUSE(odometry_node, options_, map_update_translation_trigger, double);
                OPTION_CLAUSE(odometry_node, options_, map_update_rotation_trigger, double);
                OPTION_CLAUSE(odometry_node, options_, map_update_max_skip_frames, int);
                OPTION_CLAUSE(odometry_node, options_, enable_aux_bundle_fusion, bool);
                OPTION_CLAUSE(odometry_node, options_, aux_lidar_time_offset, double);
                OPTION_CLAUSE(odometry_node, options_, aux_lidar_sync_margin, double);
                OPTION_CLAUSE(odometry_node, options_, lidar_covariance_mode, std::string);
                OPTION_CLAUSE(odometry_node, options_, fixed_position_variance, double);
                OPTION_CLAUSE(odometry_node, options_, fixed_rotation_variance, double);
                OPTION_CLAUSE(odometry_node, options_, match_max_translation, double);
                OPTION_CLAUSE(odometry_node, options_, match_max_rotation, double);
                OPTION_CLAUSE(odometry_node, options_, max_consecutive_rejections, int);
                OPTION_CLAUSE(odometry_node, options_, max_uncorrected_seconds, double);
                OPTION_CLAUSE(odometry_node, options_, degraded_reject_min_eigenvalue, double);
                OPTION_CLAUSE(odometry_node, options_, weak_subspace_min_eigenvalue, double);
                OPTION_CLAUSE(odometry_node, options_, weak_subspace_variance_ceiling, double);
                OPTION_CLAUSE(odometry_node, options_, map_update_min_geometry_eigenvalue, double);
                OPTION_CLAUSE(odometry_node, options_, map_update_max_dominant_axis_ratio, double);
                OPTION_CLAUSE(odometry_node, options_, map_update_max_cost_per_residual, double);
                OPTION_CLAUSE(odometry_node, options_, map_update_recovery_clean_frames, int);
                OPTION_CLAUSE(odometry_node, options_, enable_high_quality_recapture, bool);
                OPTION_CLAUSE(odometry_node, options_, recapture_max_innovation_score, double);
                OPTION_CLAUSE(odometry_node, options_, recapture_min_geometry_eigenvalue, double);
                OPTION_CLAUSE(odometry_node, options_, recapture_max_dominant_axis_ratio, double);
                OPTION_CLAUSE(odometry_node, options_, recapture_max_cost_per_residual, double);
                OPTION_CLAUSE(odometry_node, options_, diagnostic_stride, int);
                OPTION_CLAUSE(odometry_node, options_, ceres_max_inner_iterations, int);
                OPTION_CLAUSE(odometry_node, options_, ceres_num_threads, int);
                OPTION_CLAUSE(odometry_node, options_, huber_delta, double);
                OPTION_CLAUSE(odometry_node, options_, enable_eskf_prior_in_ceres, bool);
                OPTION_CLAUSE(odometry_node, options_, ceres_prior_lidar_noise_std, double);
                OPTION_CLAUSE(odometry_node, options_, ceres_prior_min_position_var, double);
                OPTION_CLAUSE(odometry_node, options_, ceres_prior_min_rotation_var, double);
                OPTION_CLAUSE(odometry_node, options_, enable_iterative_re_deskew, bool);
                OPTION_CLAUSE(odometry_node, options_, re_deskew_min_rotation_rad, double);
                OPTION_CLAUSE(odometry_node, options_, re_deskew_min_translation_m, double);
                OPTION_CLAUSE(odometry_node, options_, enable_voxel_rolling_replace, bool);
                OPTION_CLAUSE(odometry_node, options_, voxel_replace_min_age_frames, int);
                OPTION_CLAUSE(odometry_node, options_, transient_voxel_max_points, int);
                OPTION_CLAUSE(odometry_node, options_, transient_voxel_max_age_frames, int);
                OPTION_CLAUSE(odometry_node, options_, max_voxel_age_frames, int);
                auto geometry=odometry_node["geometry"];
                if(geometry) {
                    if(geometry["reference_length_m"]) options_.geometry.reference_length=geometry["reference_length_m"].as<double>();
                    if(geometry["variance_floor"]) options_.geometry.variance_floor=geometry["variance_floor"].as<double>();
                    if(geometry["variance_ceiling"]) options_.geometry.variance_ceiling=geometry["variance_ceiling"].as<double>();
                    if(geometry["residual_variance_m2"]) options_.geometry.residual_variance=geometry["residual_variance_m2"].as<double>();
                    if(geometry["correlation_inflation"]) options_.geometry.correlation_inflation=geometry["correlation_inflation"].as<double>();
                }
                if ((options_.lidar_covariance_mode!="fixed" && options_.lidar_covariance_mode!="adaptive") ||
                    !std::isfinite(options_.fixed_position_variance) || options_.fixed_position_variance<=0 ||
                    !std::isfinite(options_.fixed_rotation_variance) || options_.fixed_rotation_variance<=0 ||
                    !std::isfinite(options_.huber_delta) || options_.huber_delta<=0 ||
                    !std::isfinite(options_.ceres_prior_lidar_noise_std) || options_.ceres_prior_lidar_noise_std<=0 ||
                    !std::isfinite(options_.ceres_prior_min_position_var) || options_.ceres_prior_min_position_var<0 ||
                    !std::isfinite(options_.ceres_prior_min_rotation_var) || options_.ceres_prior_min_rotation_var<0 ||
                    !std::isfinite(options_.re_deskew_min_rotation_rad) || options_.re_deskew_min_rotation_rad<0 ||
                    !std::isfinite(options_.re_deskew_min_translation_m) || options_.re_deskew_min_translation_m<0 ||
                    options_.voxel_replace_min_age_frames<0 || options_.transient_voxel_max_points<0 ||
                    options_.transient_voxel_max_age_frames<0 || options_.max_voxel_age_frames<0 ||
                    !options_.geometry.Valid() || !std::isfinite(options_.match_max_translation) || options_.match_max_translation<=0 ||
                    !std::isfinite(options_.match_max_rotation) || options_.match_max_rotation<=0 || options_.match_max_rotation>=M_PI ||
                    options_.max_consecutive_rejections<0 || !std::isfinite(options_.max_uncorrected_seconds) || options_.max_uncorrected_seconds<0 ||
                    !std::isfinite(options_.degraded_reject_min_eigenvalue) || options_.degraded_reject_min_eigenvalue<0 ||
                    !std::isfinite(options_.weak_subspace_min_eigenvalue) || options_.weak_subspace_min_eigenvalue<0 ||
                    !std::isfinite(options_.weak_subspace_variance_ceiling) || options_.weak_subspace_variance_ceiling<=0 ||
                    !std::isfinite(options_.map_update_min_geometry_eigenvalue) || options_.map_update_min_geometry_eigenvalue<0 ||
                    !std::isfinite(options_.map_update_max_dominant_axis_ratio) || options_.map_update_max_dominant_axis_ratio<=0 || options_.map_update_max_dominant_axis_ratio>1.0 ||
                    !std::isfinite(options_.map_update_max_cost_per_residual) || options_.map_update_max_cost_per_residual<=0 ||
                    options_.map_update_recovery_clean_frames<0 ||
                    !std::isfinite(options_.recapture_max_innovation_score) || options_.recapture_max_innovation_score<=0 ||
                    !std::isfinite(options_.recapture_min_geometry_eigenvalue) || options_.recapture_min_geometry_eigenvalue<0 ||
                    !std::isfinite(options_.recapture_max_dominant_axis_ratio) || options_.recapture_max_dominant_axis_ratio<=0 || options_.recapture_max_dominant_axis_ratio>1.0 ||
                    !std::isfinite(options_.recapture_max_cost_per_residual) || options_.recapture_max_cost_per_residual<=0 ||
                    options_.diagnostic_stride<1 || options_.min_num_residuals<1 || options_.max_num_residuals<options_.min_num_residuals || options_.max_num_residuals>100000 ||
                    options_.max_num_iteration<1 || options_.ceres_max_inner_iterations<1 || options_.ceres_num_threads<1 ||
                    options_.min_number_neighbors<3 || options_.num_closest_neighbors<1 ||
                    options_.num_closest_neighbors>options_.min_number_neighbors ||
                    !std::isfinite(options_.weight_alpha+options_.weight_neighborhood) ||
                    std::abs(options_.weight_alpha)+std::abs(options_.weight_neighborhood)<=0)
                     throw std::runtime_error("Invalid LiDAR covariance/geometry/matching options");
                if(options_.lidar_covariance_mode=="adaptive") LOG(WARNING)<<"adaptive R is experimental and requires independent calibration";

          }
          if (node["eskf"])
          {
               auto eskf_node = node["eskf"];
               if (eskf_node["gyro_var"]) options_.eskf_options.gyro_var_ = eskf_node["gyro_var"].as<double>();
               if (eskf_node["acce_var"]) options_.eskf_options.acce_var_ = eskf_node["acce_var"].as<double>();
               if (eskf_node["bias_gyro_var"]) options_.eskf_options.bias_gyro_var_ = eskf_node["bias_gyro_var"].as<double>();
               if (eskf_node["bias_acce_var"]) options_.eskf_options.bias_acce_var_ = eskf_node["bias_acce_var"].as<double>();
               if (eskf_node["update_bias_gyro"]) options_.eskf_options.update_bias_gyro_ = eskf_node["update_bias_gyro"].as<bool>();
               if (eskf_node["update_bias_acce"]) options_.eskf_options.update_bias_acce_ = eskf_node["update_bias_acce"].as<bool>();
               if (eskf_node["update_gravity"]) options_.eskf_options.update_gravity_ = eskf_node["update_gravity"].as<bool>();
               if (!std::isfinite(options_.eskf_options.gyro_var_) || options_.eskf_options.gyro_var_ < 0.0 ||
                   !std::isfinite(options_.eskf_options.acce_var_) || options_.eskf_options.acce_var_ < 0.0 ||
                   !std::isfinite(options_.eskf_options.bias_gyro_var_) || options_.eskf_options.bias_gyro_var_ < 0.0 ||
                   !std::isfinite(options_.eskf_options.bias_acce_var_) || options_.eskf_options.bias_acce_var_ < 0.0)
               {
                    throw std::runtime_error("Invalid eskf noise variance options");
               }
          }
          if (node["imu_quality"] && node["imu_quality"]["max_gap_seconds"])
          {
               options_.max_imu_gap_s = node["imu_quality"]["max_gap_seconds"].as<double>();
               if (!std::isfinite(options_.max_imu_gap_s) || options_.max_imu_gap_s <= 0.0)
               {
                    throw std::runtime_error("imu_quality.max_gap_seconds must be finite and positive");
               }
          }
          if (node["cloud_pub"])
          {
               auto pub_node = node["cloud_pub"];
               OPTION_CLAUSE(pub_node, cloud_pub_options, max_z_filter, float);
               OPTION_CLAUSE(pub_node, cloud_pub_options, min_z_filter, float);
               OPTION_CLAUSE(pub_node, cloud_pub_options, space_down_sample, float);
               OPTION_CLAUSE(pub_node, cloud_pub_options, enable_body_filter, bool);
               OPTION_CLAUSE(pub_node, cloud_pub_options, enable_pre_registration_body_filter, bool);
               OPTION_CLAUSE(pub_node, cloud_pub_options, body_filter_in_base_frame, bool);
               OPTION_CLAUSE(pub_node, cloud_pub_options, body_filter_x_min, float);
               OPTION_CLAUSE(pub_node, cloud_pub_options, body_filter_x_max, float);
               OPTION_CLAUSE(pub_node, cloud_pub_options, body_filter_y_min, float);
               OPTION_CLAUSE(pub_node, cloud_pub_options, body_filter_y_max, float);
               OPTION_CLAUSE(pub_node, cloud_pub_options, body_filter_z_min, float);
               OPTION_CLAUSE(pub_node, cloud_pub_options, body_filter_z_max, float);
          }
     }

     bool lidarodom_m::init(const std::string &config_yaml)
     {
          config_yaml_ = config_yaml;
          StaticIMUInit::Options imu_init_options;
          imu_init_options.use_speed_for_static_checking_ = false; // 本节数据不需要轮速计
          auto yaml = YAML::LoadFile(config_yaml_);
          if (yaml["imu_init"])
          {
               auto init_node = yaml["imu_init"];
               if (init_node["init_time_seconds"])
                    imu_init_options.init_time_seconds_ = init_node["init_time_seconds"].as<double>();
               if (init_node["max_samples"])
                    imu_init_options.init_imu_queue_max_size_ = init_node["max_samples"].as<int>();
               if (init_node["max_static_gyro_var"])
                    imu_init_options.max_static_gyro_var = init_node["max_static_gyro_var"].as<double>();
               if (init_node["max_static_acce_var"])
                    imu_init_options.max_static_acce_var = init_node["max_static_acce_var"].as<double>();
               if (init_node["max_static_gyro_mean"])
                    imu_init_options.max_static_gyro_mean = init_node["max_static_gyro_mean"].as<double>();
               if (init_node["max_static_acce_norm_err"])
                    imu_init_options.max_static_acce_norm_err = init_node["max_static_acce_norm_err"].as<double>();
               if (init_node["gravity_norm"])
                    imu_init_options.gravity_norm_ = init_node["gravity_norm"].as<double>();
          }
          imu_init_ = StaticIMUInit(imu_init_options);
          delay_time_ = yaml["delay_time"].as<double>();
          if (!std::isfinite(delay_time_) || delay_time_<0) throw std::runtime_error("delay_time must be finite and nonnegative");
          if (yaml["odometry"]["match_max_innovation_score"])
               match_max_innovation_score_=yaml["odometry"]["match_max_innovation_score"].as<double>();
          if (!std::isfinite(match_max_innovation_score_) || match_max_innovation_score_<=0)
               throw std::runtime_error("match_max_innovation_score must be positive");
          if (yaml["common"] && yaml["common"]["fusion_aft_to_base_xyzrpy"])
          {
               auto arr = yaml["common"]["fusion_aft_to_base_xyzrpy"].as<std::vector<double>>();
               if (arr.size() == 6)
               {
                    const Eigen::Matrix3d R_ab = RpyToMatrixRad(arr[3], arr[4], arr[5]);
                    const Eigen::Vector3d t_ab(arr[0], arr[1], arr[2]);
                    T_aft_base_ = SafeSE3(Eigen::Quaterniond(R_ab), t_ab);
                    T_aft_base_inv_ = T_aft_base_.inverse();
               }
          }
          else
          {
               T_aft_base_ = SE3();
               T_aft_base_inv_ = SE3();
          }
          if (yaml["aux_lidar"])
          {
               auto aux_node = yaml["aux_lidar"];
               if (aux_node["min_points_per_measurement"])
               {
                    min_aux_points_ = aux_node["min_points_per_measurement"].as<size_t>();
               }
               if (aux_node["enable_bundle_fusion"])
               {
                    options_.enable_aux_bundle_fusion = aux_node["enable_bundle_fusion"].as<bool>();
               }
               if (aux_node["time_offset"])
               {
                    options_.aux_lidar_time_offset = aux_node["time_offset"].as<double>();
               }
               if (aux_node["sync_margin"])
               {
                    options_.aux_lidar_sync_margin = aux_node["sync_margin"].as<double>();
               }

               t_main_aux_ = Vec3FromYaml(aux_node["extrinsic_xyz"], Eigen::Vector3d::Zero());
               Eigen::Vector3d rpy_rad = Eigen::Vector3d::Zero();
               if (aux_node["extrinsic_rpy_deg"])
               {
                    rpy_rad = Vec3FromYaml(aux_node["extrinsic_rpy_deg"], Eigen::Vector3d::Zero()) * M_PI / 180.0;
               }
               else if (aux_node["extrinsic_rpy"])
               {
                    rpy_rad = Vec3FromYaml(aux_node["extrinsic_rpy"], Eigen::Vector3d::Zero());
               }
               R_main_aux_ = RpyToMatrixRad(rpy_rad.x(), rpy_rad.y(), rpy_rad.z());
          }
          // lidar和IMU外参
          std::vector<double> ext_t = yaml["mapping"]["extrinsic_T"].as<std::vector<double>>();
          std::vector<double> ext_r = yaml["mapping"]["extrinsic_R"].as<std::vector<double>>();
          Vec3d lidar_T_wrt_IMU = math::VecFromArray(ext_t);
          Mat3d lidar_R_wrt_IMU = math::MatFromArray(ext_r);
          std::cout << yaml["mapping"]["extrinsic_R"] << std::endl;
          Eigen::Quaterniond q_IL(lidar_R_wrt_IMU);
          q_IL = NormalizeQuaternion(q_IL);
          lidar_R_wrt_IMU = q_IL.toRotationMatrix();
          // init TIL
          TIL_ = SafeSE3(q_IL, lidar_T_wrt_IMU);
          R_imu_lidar = lidar_R_wrt_IMU;
          t_imu_lidar = lidar_T_wrt_IMU;
          std::cout << "RIL:\n"
                    << R_imu_lidar << std::endl;
          std::cout << "tIL:" << t_imu_lidar.transpose() << std::endl;
          std::cout << "aux bundle fusion: " << (options_.enable_aux_bundle_fusion ? "enabled" : "disabled")
                    << ", aux_time_offset=" << options_.aux_lidar_time_offset
                    << ", aux_sync_margin=" << options_.aux_lidar_sync_margin << std::endl;
          std::cout << "T_main_aux R:\n" << R_main_aux_ << "\nt:" << t_main_aux_.transpose() << std::endl;

          loadOptions();
          return true;
     }

     void lidarodom_m::pushData(std::vector<point3D> &&msg, std::pair<double, double> data, bool is_aux,
                               std::chrono::steady_clock::time_point ingress_time)
     {
          if (!std::isfinite(data.first) || !std::isfinite(data.second) || data.second <= 0.0)
          {
               LOG(ERROR) << std::setprecision(18)
                          << "drop lidar with invalid time [begin=" << data.first
                          << ", duration=" << data.second << "]";
               return;
          }
          if (is_aux)
               SortFinitePoints(msg);
          else
               RemoveNonFinitePoints(msg);
          bool queue_overflow = false;
          {
               // getMeasureMents() reads all lidar/imu queues while holding mtx_buf.
               // Use the same mutex for writes to avoid data races under high-rate callbacks.
               std::lock_guard<std::mutex> lk(mtx_buf);
               if (stopping_) return;
               if (is_aux)
               {
                    if (!aux_lidar_time_buffer_.empty() && data.first<=aux_lidar_time_buffer_.back().first) {
                         LOG(WARNING)<<"drop out-of-order aux packet"; return;
                    }
                    // Aux is optional: discard oldest complete packets on backlog.
                    if(aux_lidar_buffer_.size()>=options_.aux_lidar_queue_capacity){aux_lidar_buffer_.pop_front();aux_lidar_time_buffer_.pop_front();aux_point_cursor_=0;}
                    aux_lidar_buffer_.push_back(std::move(msg));
                    aux_lidar_time_buffer_.push_back(data);
               }
               else
               {
                    if (data.first <= last_timestamp_lidar_)
                    {
                         // Fail closed: accepting an old scan would make the ESKF
                         // interpolate backwards and can move the map. A real clock
                         // reset requires an explicit estimator reset/restart.
                         LOG(ERROR) << std::setprecision(18)
                                    << "drop non-monotonic lidar [stamp=" << data.first
                                    << ", last=" << last_timestamp_lidar_ << "]";
                         return;
                    }

                    if(lidar_buffer_.size()>=options_.lidar_queue_capacity){
                         queue_overflow = true;
                    } else {
                         lidar_buffer_.push_back(std::move(msg));
                         time_buffer_.push_back(data);
                         ingress_time_buffer_.push_back(ingress_time);
                         last_timestamp_lidar_ = data.first;
                    }
               }
          }
          if (queue_overflow) {
               LOG(ERROR)<<"LiDAR queue overflow; triggering fault";
               Fail();
               return;
          }
          cond.notify_one();
     }
     void lidarodom_m::pushData(IMUPtr imu)
     {
          if (imu == nullptr)
          {
               LOG(ERROR) << "drop null imu";
               return;
          }
          const double timestamp = imu->timestamp_;
          bool queue_overflow = false;
          {
               std::lock_guard<std::mutex> lk(mtx_buf);
               if (!std::isfinite(timestamp))
               {
                    LOG(ERROR) << "drop imu with non-finite timestamp";
                    return;
               }
               if (!imu->gyro_.allFinite() || !imu->acce_.allFinite())
               {
                    LOG(ERROR) << std::setprecision(18)
                               << "drop imu with non-finite measurement [stamp=" << timestamp << "]";
                    return;
               }
               if (timestamp <= last_timestamp_imu_)
               {
                    // Never clear good buffered samples or lower the timestamp
                    // watermark because of one delayed/duplicated UDP packet.
                    LOG(WARNING) << std::setprecision(18)
                                 << "drop non-monotonic imu before buffering [stamp=" << timestamp
                                 << ", last=" << last_timestamp_imu_ << "]";
                    return;
               }

               if(stopping_) return;
               if(imu_buffer_.size()>=options_.imu_queue_capacity){
                    queue_overflow = true;
               } else {
                    last_timestamp_imu_ = timestamp;
                    imu_buffer_.emplace_back(imu);
               }
          }
          if (queue_overflow) {
               LOG(ERROR)<<"LIO IMU queue overflow; triggering fault";
               Fail();
               return;
          }
          cond.notify_one();
     }

     void lidarodom_m::run()
     {
          while (!stopping_)
          {
               std::vector<MeasureGroup> measurements;
               std::unique_lock<std::mutex> lk(mtx_buf);
               cond.wait(lk, [&]
                         { return stopping_ || (measurements = getMeasureMents()).size() != 0; });
               if (stopping_) break;
               lk.unlock();

               for (auto &m : measurements)
               {
                    if(stopping_)break;
                    zjloc::common::Timer::Evaluate([&]()
                                                   { ProcessMeasurements(m); },
                                                   "processMeasurement");
                    const auto process_end = std::chrono::steady_clock::now();
                    // One sample per processed main-LiDAR frame, starting at callback entry.
                    zjloc::common::Timer::Record("frame_callback_to_done",
                         std::chrono::duration<double, std::milli>(process_end - m.ingress_time_).count());

                    {
                         const auto real_time = std::chrono::steady_clock::now();
                         const double data_time = m.lidar_end_time_;
                         if (!has_speed_log_baseline_)
                         {
                              has_speed_log_baseline_ = true;
                              prev_speed_log_real_time_ = real_time;
                              prev_speed_log_data_time_ = data_time;
                         }
                         else if (real_time - prev_speed_log_real_time_ > std::chrono::seconds(5))
                         {
                              const double delta_real = std::chrono::duration<double>(real_time - prev_speed_log_real_time_).count();
                              const double delta_sim = data_time - prev_speed_log_data_time_;
                              if (delta_real > 0.0)
                              {
                                   printf("Processing the rosbag at %.1fX speed.", delta_sim / delta_real);
                              }
                              prev_speed_log_data_time_ = data_time;
                              prev_speed_log_real_time_ = real_time;
                         }
                    }
               }
          }
     }

     void lidarodom_m::PrepareAuxPoints(const MeasureGroup &meas,
                                        std::vector<point3D> &const_surf,
                                        std::vector<point3D> &const_surf_aux)
     {
          if (const_surf_aux.empty())
          {
               return;
          }
          const double frame_dt = std::max(1e-6, meas.lidar_end_time_ - meas.lidar_begin_time_);
          for (auto &aux_point : const_surf_aux)
          {
               // Auxiliary extrinsic convention:
               //   p_main = R_main_aux_ * p_aux + t_main_aux_
               // Apply it in both modes. When bundle fusion is disabled, these
               // transformed points are used by the /livox/scan publication path
               // only and never enter optimization or the voxel map.
               const Eigen::Vector3d p_main = R_main_aux_ * aux_point.raw_point + t_main_aux_;
               aux_point.raw_point = p_main;
               aux_point.point = p_main;
               aux_point.lid = 1;

               aux_point.relative_time = aux_point.timestamp - meas.lidar_begin_time_;
               aux_point.timespan = frame_dt;
               aux_point.alpha_time = std::clamp(aux_point.relative_time / frame_dt, 0.0, 1.0);
          }

          if (options_.enable_aux_bundle_fusion)
          {
               const_surf.reserve(const_surf.size() + const_surf_aux.size());
               for (auto &aux_point : const_surf_aux)
               {
                    const_surf.emplace_back(std::move(aux_point));
               }
               std::vector<point3D>().swap(const_surf_aux);
          }
     }

     lidarodom_m::RegistrationResult lidarodom_m::RunRegistrationAndGate(
         cloudFrame *p_frame, const ESKFD::Snapshot &prior)
     {
          RegistrationResult reg;
          reg.seed = voxel_map.empty();
          reg.reason = reg.seed ? "seed_insufficient_support" : "solver_unusable";
          reg.observation_covariance = Mat6d::Zero();
          reg.observation_covariance.topLeftCorner<3, 3>() = Mat3d::Identity() * options_.fixed_position_variance;
          reg.observation_covariance.bottomRightCorner<3, 3>() = Mat3d::Identity() * options_.fixed_rotation_variance;
          reg.candidate = prior.nav.GetSE3();

          match_quality_ = MatchQuality{};
          geometry_quality_ = LidarGeometryQuality{};
          sampling_coverage_ = SamplingCoverage{};

          if (reg.seed)
          {
               reg.accepted = ESKFD::ValidSnapshot(prior) &&
                              p_frame->point_surf.size() >= static_cast<size_t>(options_.min_num_residuals);
               if (reg.accepted)
               {
                    reg.reason = "seed";
               }
               return reg;
          }

          bool optimized = false;
          zjloc::common::Timer::Evaluate([&]() { optimized = optimize(p_frame, prior); }, "optimize");
          if (!optimized)
          {
               reg.reason = match_quality_.reason;
               return reg;
          }

          reg.candidate = SafeSE3(p_frame->p_state->rotation, p_frame->p_state->translation);
          const double min_eig = geometry_quality_.valid ? geometry_quality_.eigenvalues.minCoeff() : 0.0;
          const double dominant_axis_ratio = sampling_coverage_.retained > 0
                                                 ? sampling_coverage_.dominant_normal_counts.maxCoeff() /
                                                       static_cast<double>(sampling_coverage_.retained)
                                                 : 1.0;
          const double cost_per_residual = match_quality_.residuals > 0
                                               ? match_quality_.final_cost / static_cast<double>(match_quality_.residuals)
                                               : std::numeric_limits<double>::infinity();

          // Reject severely collapsed single-axis / high-residual frames before ESKF fusion or map insertion.
          if (geometry_quality_.valid &&
              options_.degraded_reject_min_eigenvalue > 0.0 &&
              min_eig < options_.degraded_reject_min_eigenvalue &&
              (dominant_axis_ratio > options_.map_update_max_dominant_axis_ratio ||
               cost_per_residual > options_.map_update_max_cost_per_residual))
          {
               reg.accepted = false;
               reg.allow_map_update = false;
               reg.reason = "degenerate_geometry";
               return reg;
          }

          if (options_.lidar_covariance_mode == "adaptive")
          {
               const Mat6d candidate_covariance = BuildAdaptiveCovariance(geometry_quality_, options_.geometry);
               reg.observation_covariance = TransportCandidateCovariance(
                   prior.nav.GetSE3(), reg.candidate, candidate_covariance);
          }
          else if (options_.weak_subspace_min_eigenvalue > 0.0 && geometry_quality_.valid)
          {
               const Mat6d inflated = InflateWeakSubspaceCovariance(
                   reg.observation_covariance, geometry_quality_,
                   options_.weak_subspace_min_eigenvalue,
                   options_.weak_subspace_variance_ceiling,
                   &reg.weak_cov_inflated);
               if (reg.weak_cov_inflated)
               {
                    reg.observation_covariance = TransportCandidateCovariance(
                        prior.nav.GetSE3(), reg.candidate, inflated);
               }
          }

          reg.accepted = AcceptMatch(match_quality_, options_.min_num_residuals, prior, reg.candidate,
                                     reg.observation_covariance, match_max_innovation_score_,
                                     reg.innovation_score, &reg.reason,
                                     options_.match_max_translation, options_.match_max_rotation);

          // Controlled recapture: if an impulsive bump/contact caused an ESKF prior jump that tripped
          // innovation_score, accept a well-constrained 6-DoF low-residual LiDAR match to prevent
          // losing correspondence on the next frame, while blocking map insertion until clean frames confirm.
          if (!reg.accepted && options_.enable_high_quality_recapture &&
              reg.reason != nullptr && std::string(reg.reason) == "innovation_score" &&
              std::isfinite(reg.innovation_score) &&
              reg.innovation_score <= options_.recapture_max_innovation_score &&
              geometry_quality_.valid && geometry_quality_.rank == 6 &&
              min_eig >= options_.recapture_min_geometry_eigenvalue &&
              dominant_axis_ratio <= options_.recapture_max_dominant_axis_ratio &&
              cost_per_residual <= options_.recapture_max_cost_per_residual)
          {
               reg.accepted = true;
               reg.recaptured = true;
               reg.reason = "accepted_recapture";
          }

          if (reg.accepted)
          {
               zjloc::common::Timer::Evaluate([&]()
                                              {
                    reg.accepted = eskf_.ObserveSE3(reg.candidate, reg.observation_covariance);
                    if (!reg.accepted)
                    {
                         reg.reason = "invalid_posterior";
                    } },
                                              "eskf_obs");
          }

          reg.allow_map_update =
              reg.accepted && !reg.recaptured && !reg.weak_cov_inflated &&
              geometry_quality_.valid &&
              min_eig >= options_.map_update_min_geometry_eigenvalue &&
              dominant_axis_ratio <= options_.map_update_max_dominant_axis_ratio &&
              cost_per_residual <= options_.map_update_max_cost_per_residual;
          return reg;
     }

     void lidarodom_m::LogFrameDiagnostics(const MeasureGroup &meas,
                                           const RegistrationResult &reg,
                                           const ESKFD::Snapshot &posterior,
                                           double match_ms,
                                           bool map_update_allowed) const
     {
          const double candidate_posterior_dp = (reg.candidate.translation() - posterior.nav.p_).norm();
          const double candidate_posterior_dr = (posterior.nav.R_.inverse() * reg.candidate.so3()).log().norm();
          const double reported_cost_before =
              match_quality_.residuals > 0 ? match_quality_.first_iter_initial_cost : match_quality_.initial_cost;
          if (index_frame % options_.diagnostic_stride == 0 || !reg.accepted || reg.seed ||
              reg.recaptured || reg.weak_cov_inflated || !map_update_allowed)
          {
               LOG(INFO) << "lio_quality stamp=" << std::setprecision(16) << meas.lidar_end_time_
                         << " accepted=" << reg.accepted << " seed=" << reg.seed
                         << " support=" << match_quality_.residuals
                         << " cost_before=" << reported_cost_before
                         << " cost_after=" << match_quality_.final_cost
                         << " reason=" << reg.reason
                         << " geometry_rank=" << geometry_quality_.rank
                         << " geometry_spectrum=" << geometry_quality_.eigenvalues.transpose()
                         << " information_per_point=" << geometry_quality_.information_per_point
                         << " candidate_count=" << sampling_coverage_.candidates
                         << " kept=" << sampling_coverage_.retained
                         << " normal_bins=" << sampling_coverage_.normal_bins
                         << " spatial_bins=" << sampling_coverage_.spatial_bins
                         << " normal_axis_counts=" << sampling_coverage_.dominant_normal_counts.transpose()
                         << " R_mode=" << options_.lidar_covariance_mode
                         << " R_spectrum=" << Eigen::SelfAdjointEigenSolver<Mat6d>(reg.observation_covariance).eigenvalues().transpose()
                         << " innovation_score=" << reg.innovation_score
                         << " match_ms=" << match_ms
                         << " candidate_posterior_dp=" << candidate_posterior_dp
                         << " candidate_posterior_dr=" << candidate_posterior_dr
                         << " map_update=" << map_update_allowed
                         << " weak_cov=" << reg.weak_cov_inflated
                         << " sequence=" << state_sequence_
                         << " last_accepted=" << last_accepted_lidar_stamp_
                         << " imu_degraded_total_s=" << (last_imu_ ? last_imu_->quality_.degraded_total_seconds : 0.0);
          }
          if (geometry_quality_.valid && geometry_quality_.rank < 6 && index_frame % options_.diagnostic_stride == 0)
          {
               LOG(INFO) << "lio_weak_subspace stamp=" << std::setprecision(16) << meas.lidar_end_time_
                         << " l_ref_m=" << geometry_quality_.reference_length << " normalized_basis=\n"
                         << geometry_quality_.directions.leftCols(6 - geometry_quality_.rank);
          }
     }

     void lidarodom_m::PublishScalarDiagnostics()
     {
          if (!pub_data_to_ros)
          {
               return;
          }
          zjloc::common::Timer::Evaluate([&]()
                                         {
               std::string laser_topic = "velocity";
               const SE3 pred_pose = eskf_.GetNominalSE3();
               const Eigen::Vector3d vel_world = eskf_.GetNominalVel();
               const Eigen::Vector3d vel_base = pred_pose.rotationMatrix().inverse() * vel_world;
               pub_data_to_ros(laser_topic, vel_base.x(), 0);
               if (index_frame % 8 == 0)
               {
                    laser_topic = "dist";
                    const Eigen::Vector3d t = pred_pose.translation();
                    cumulative_dist_ += (t - last_dist_pos_).norm();
                    last_dist_pos_ = t;
                    pub_data_to_ros(laser_topic, cumulative_dist_, 0);
               } },
                                         "pub scalar data");
     }

     void lidarodom_m::ProcessMeasurements(MeasureGroup &meas)
     {
          struct CloudFrameDeleter
          {
               void operator()(cloudFrame *frame) const
               {
                    if (frame != nullptr)
                    {
                         frame->release();
                         delete frame;
                    }
               }
          };

          measures_.lidar_begin_time_ = meas.lidar_begin_time_;
          measures_.lidar_end_time_ = meas.lidar_end_time_;
          measures_.imu_ = meas.imu_;
          measures_.lidar_.clear();
          measures_.aux_lidar_.clear();

          if (imu_need_init_)
          {
               TryInitIMU();
               return;
          }

          if (options_.log_print)
          {
               std::cout << ANSI_COLOR_GREEN << "============== process frame: "
                         << index_frame << ANSI_COLOR_RESET << std::endl;
          }
          imu_states_.clear();

          // 1. Predict nominal/error state across frame via IMU.
          bool imu_prediction_valid = false;
          zjloc::common::Timer::Evaluate([&]() { imu_prediction_valid = Predict(); }, "predict");
          if (!imu_prediction_valid)
          {
               // No state-clock jump across a missing interval. Fail closed;
               // restart the whole node rather than resetting only one estimator.
               LOG(ERROR) << std::setprecision(18)
                          << "drop lidar frame because IMU prediction is incomplete [begin="
                          << meas.lidar_begin_time_ << ", end=" << meas.lidar_end_time_ << "]";
               prediction_fault_ = true;
               Fail();
               return;
          }

          zjloc::common::Timer::Evaluate([&]() { stateInitialization(); }, "state init");

          // 2. Transform/merge auxiliary points and deskew frames.
          std::vector<point3D> const_surf = std::move(meas.lidar_);
          std::vector<point3D> const_surf_aux = std::move(meas.aux_lidar_);
          PrepareAuxPoints(meas, const_surf, const_surf_aux);

          std::unique_ptr<cloudFrame, CloudFrameDeleter> p_frame;
          std::unique_ptr<cloudFrame, CloudFrameDeleter> p_frame_aux_publish_only;
          zjloc::common::Timer::Evaluate([&]()
                                         { p_frame.reset(buildFrame(const_surf, current_state,
                                                                    meas.lidar_begin_time_,
                                                                    meas.lidar_end_time_)); },
                                         "build frame");

          if (!options_.enable_aux_bundle_fusion && !const_surf_aux.empty())
          {
               zjloc::common::Timer::Evaluate([&]()
                                              { p_frame_aux_publish_only.reset(buildFrame(const_surf_aux, current_state,
                                                                                          meas.lidar_begin_time_,
                                                                                          meas.lidar_end_time_)); },
                                              "build aux publish frame");
          }

          // 3. Match, validate, and fuse observation into ESKF before touching map/products.
          const auto prior = eskf_.ExportSnapshot();
          const auto match_start = std::chrono::steady_clock::now();
          const RegistrationResult reg = RunRegistrationAndGate(p_frame.get(), prior);

          const auto posterior = eskf_.ExportSnapshot();
          if (!ESKFD::ValidSnapshot(posterior))
          {
               Fail();
               return;
          }

          // 4. Commit authoritative filter state to frame caches and publish posterior snapshot.
          CommitFrameState(posterior.nav, *current_state);
          *p_frame->p_state = *current_state;
          if (p_frame_aux_publish_only)
          {
               *p_frame_aux_publish_only->p_state = *current_state;
          }
          if (reg.accepted)
          {
               consecutive_rejections_ = 0;
               last_accepted_lidar_stamp_ = meas.lidar_end_time_;
               has_lidar_correction_ = has_lidar_correction_ || !reg.seed;
          }
          else
          {
               ++consecutive_rejections_;
          }

          // Value snapshot leaves the LIO thread before expensive re-deskew/map/cloud work.
          if (state_callback_)
          {
               state_callback_({posterior, ++state_sequence_,
                                last_accepted_lidar_stamp_, gyro_measurement_variance_, has_lidar_correction_});
          }

          if (reg.accepted)
          {
               if (!reg.seed && options_.enable_iterative_re_deskew && imu_states_.size() >= 2)
               {
                    const SE3 prior_end = prior.nav.GetSE3();
                    const SE3 post_end = posterior.nav.GetSE3();
                    const double dp_post = (post_end.translation() - prior_end.translation()).norm();
                    const double dr_post = (prior_end.so3().inverse() * post_end.so3()).log().norm();
                    if (dp_post >= options_.re_deskew_min_translation_m ||
                        dr_post >= options_.re_deskew_min_rotation_rad)
                    {
                         const auto refined_traj = BuildCorrectedTrajectory(imu_states_, prior_end, post_end);
                         for (auto &pt : p_frame->point_surf)
                         {
                              Vec3d refined_end;
                              if (DeskewToEndImu(pt.raw_point, pt.timestamp, refined_traj, TIL_, post_end, refined_end))
                              {
                                   pt.end_point = refined_end;
                              }
                         }
                         if (p_frame_aux_publish_only)
                         {
                              for (auto &pt : p_frame_aux_publish_only->point_surf)
                              {
                                   Vec3d refined_end;
                                   if (DeskewToEndImu(pt.raw_point, pt.timestamp, refined_traj, TIL_, post_end, refined_end))
                                   {
                                        pt.end_point = refined_end;
                                   }
                              }
                         }
                    }
               }
               RegisterCommittedPoints(posterior.nav.GetSE3(), p_frame->point_surf);
          }

          bool allow_map_update = reg.allow_map_update;
          if (!reg.accepted)
          {
               allow_map_update = false;
               map_update_holdoff_frames_ =
                   std::max(map_update_holdoff_frames_, options_.map_update_recovery_clean_frames);
          }
          else if (!reg.seed)
          {
               if (!reg.allow_map_update)
               {
                    map_update_holdoff_frames_ =
                        std::max(map_update_holdoff_frames_, options_.map_update_recovery_clean_frames);
               }
               else if (map_update_holdoff_frames_ > 0)
               {
                    --map_update_holdoff_frames_;
                    allow_map_update = false;
               }
          }

          const double match_ms = std::chrono::duration<double, std::milli>(
                                      std::chrono::steady_clock::now() - match_start)
                                      .count();
          LogFrameDiagnostics(meas, reg, posterior, match_ms, allow_map_update);

          // 5. Maintain map/cloud products on accepted frames, or check lock-loss fault on rejection.
          if (reg.accepted)
          {
               zjloc::common::Timer::Evaluate([&]()
                                              { poseEstimation(p_frame.get(), p_frame_aux_publish_only.get(), allow_map_update); },
                                              "poseEstimate");
          }
          else
          {
               const double uncorrected_age = meas.lidar_end_time_ - last_accepted_lidar_stamp_;
               const bool too_many_rejections =
                   options_.max_consecutive_rejections > 0 &&
                   consecutive_rejections_ >= options_.max_consecutive_rejections;
               const bool uncorrected_too_long =
                   options_.max_uncorrected_seconds > 0.0 &&
                   uncorrected_age > options_.max_uncorrected_seconds;
               if (too_many_rejections || uncorrected_too_long)
               {
                    LOG(ERROR) << std::setprecision(16)
                               << "LIO lock lost; triggering fault. consecutive_rejections="
                               << consecutive_rejections_
                               << " uncorrected_s=" << uncorrected_age
                               << " reason=" << reg.reason;
                    Fail();
               }
          }

          PublishScalarDiagnostics();
          index_frame++;
     }

     void lidarodom_m::poseEstimation(cloudFrame *p_frame, cloudFrame *p_frame_aux_publish_only,
                                      bool allow_map_update)
     {
          // Called only after candidate acceptance and ESKF correction.
          // The auxiliary frame in non-fusion mode is output-only. buildFrame()
          // already performed motion compensation; refresh only its world points
          // with the optimized main-LiDAR pose before publishing. It is deliberately
          // not passed to optimize(), residual construction, or map insertion.
          if (p_frame_aux_publish_only != nullptr)
          {
               for (auto &point : p_frame_aux_publish_only->point_surf)
               {
                    transformPoint(point, current_state->rotation, current_state->translation);
               }
          }

          const Eigen::Vector3d current_translation = current_state->translation;
          const Eigen::Quaterniond current_rotation(current_state->rotation);
          bool should_update_map = allow_map_update;
          if (should_update_map && index_frame > options_.init_num_frames && has_last_map_maintenance_pose_)
          {
               const double translation_delta = (current_translation - last_map_maintenance_translation_).norm();
               const double rotation_delta = (SO3(last_map_maintenance_rotation_).inverse()*SO3(current_rotation)).log().norm();
               const bool moved_enough =
                   translation_delta >= options_.map_update_translation_trigger ||
                   rotation_delta >= options_.map_update_rotation_trigger;
               const bool skipped_too_long =
                   options_.map_update_max_skip_frames > 0 &&
                   (index_frame - last_map_maintenance_frame_) >= options_.map_update_max_skip_frames;
               should_update_map = moved_enough || skipped_too_long;
          }

          if (should_update_map)
          { //   update map here
                zjloc::common::Timer::Evaluate([&]()
                                               { map_incremental(p_frame, p_frame_aux_publish_only, true); },
                                               "map update");
                has_last_map_maintenance_pose_ = true;
                last_map_maintenance_translation_ = current_translation;
                last_map_maintenance_rotation_ = current_rotation;
                last_map_maintenance_frame_ = index_frame;
          }
          else
          {
               zjloc::common::Timer::Evaluate([&]()
                                              { map_incremental(p_frame, p_frame_aux_publish_only, false); },
                                              "map update");
          }

          const bool stride_hit = options_.fov_segment_stride <= 1 || (index_frame % options_.fov_segment_stride) == 0;
          if (should_update_map && (stride_hit || index_frame <= options_.init_num_frames))
          {
                zjloc::common::Timer::Evaluate([&]()
                                               { lasermap_fov_segment(); },
                                              "fov segment");
          }
     }

     bool lidarodom_m::optimize(cloudFrame *p_frame, const ESKFD::Snapshot &prior)
     {
          // Candidate is frame-local; persistent caches are committed only after gating.
          auto& candidate = *p_frame->p_state;
          Eigen::Quaterniond end_quat(candidate.rotation);
          Eigen::Vector3d end_t(candidate.translation);
          const SE3 prior_pose = prior.nav.GetSE3();
          bool use_prior_factor = options_.enable_eskf_prior_in_ceres && ESKFD::ValidSnapshot(prior);
          Mat6d prior_sqrt_info = Mat6d::Zero();
          if (use_prior_factor) {
               Mat6d P_pose = Mat6d::Zero();
               P_pose.topLeftCorner<3, 3>() = prior.covariance.block<3, 3>(0, 0);
               P_pose.topRightCorner<3, 3>() = prior.covariance.block<3, 3>(0, 6);
               P_pose.bottomLeftCorner<3, 3>() = prior.covariance.block<3, 3>(6, 0);
               P_pose.bottomRightCorner<3, 3>() = prior.covariance.block<3, 3>(6, 6);
               P_pose = 0.5 * (P_pose + P_pose.transpose());
               P_pose.topLeftCorner<3, 3>().diagonal().array() += options_.ceres_prior_min_position_var;
               P_pose.bottomRightCorner<3, 3>().diagonal().array() += options_.ceres_prior_min_rotation_var;
               Eigen::SelfAdjointEigenSolver<Mat6d> es(P_pose);
               if (es.info() == Eigen::Success && es.eigenvalues().minCoeff() > 1e-12) {
                    const Vec6d inv_sqrt_eigs =
                        es.eigenvalues().cwiseSqrt().cwiseInverse() * options_.ceres_prior_lidar_noise_std;
                    prior_sqrt_info = inv_sqrt_eigs.asDiagonal() * es.eigenvectors().transpose();
               } else {
                    use_prior_factor = false;
               }
          }
          std::vector<point3D> keypoints;
          grid_sampling(p_frame->point_surf, keypoints, options_.sampling_rate * options_.surf_res);
          std::mt19937_64 rng(0); // reproducible selection, independent of previous rejected frames
          std::shuffle(keypoints.begin(), keypoints.end(), rng);
          ceres::Solver::Options solver_options;
          solver_options.max_num_iterations = options_.ceres_max_inner_iterations;
          solver_options.num_threads = options_.ceres_num_threads;
          solver_options.trust_region_strategy_type = ceres::LEVENBERG_MARQUARDT;
          for (int iter=0; iter<options_.max_num_iteration; ++iter) {
               for (auto& point : keypoints) point.point = end_quat * point.end_point + end_t;
               std::vector<ceres::CostFunction*> factors;
               final_correspondences_.clear();
               common::Timer::Evaluate([&] { addSurfCostFactor(factors, keypoints, p_frame); }, "factor_build_knn");
               match_quality_.residuals = static_cast<int>(factors.size());
               ceres::Problem problem;
               problem.AddParameterBlock(end_quat.coeffs().data(), 4, new ceres::EigenQuaternionManifold);
               problem.AddParameterBlock(end_t.data(), 3);
               auto* loss = factors.empty() ? nullptr : new ceres::HuberLoss(options_.huber_delta);
               for (auto* factor : factors)
                    problem.AddResidualBlock(factor, loss, end_t.data(), end_quat.coeffs().data());
               if (match_quality_.residuals < options_.min_num_residuals) {match_quality_.reason="insufficient_support";return false;}
               if (use_prior_factor) {
                    problem.AddResidualBlock(
                        CT_ICP::SE3PriorFunctor::Create(prior_pose.translation(),
                                                        prior_pose.unit_quaternion(),
                                                        prior_sqrt_info),
                        nullptr, end_t.data(), end_quat.coeffs().data());
               }
               const Eigen::Vector3d old_t=end_t;
               const Eigen::Quaterniond old_q=end_quat;
               ceres::Solver::Summary summary;
               common::Timer::Evaluate([&] { ceres::Solve(solver_options, &problem, &summary); }, "ceres_solve");
               if (iter == 0) {
                    match_quality_.first_iter_initial_cost = summary.initial_cost;
               }
               match_quality_.initial_cost=summary.initial_cost;
               match_quality_.final_cost=summary.final_cost;
               if (!summary.IsSolutionUsable() || !end_t.allFinite() ||
                   !end_quat.coeffs().allFinite() || end_quat.norm()<1e-12) return false;
               end_quat.normalize();
               candidate.rotation=end_quat;
               candidate.translation=end_t;
               const bool converged =
                   (end_t-old_t).norm()<options_.thres_translation_norm &&
                   AngularDistance(end_quat,old_q)<options_.thres_orientation_norm;
               if (!converged && iter + 1 < options_.max_num_iteration &&
                   options_.enable_iterative_re_deskew && imu_states_.size() >= 2) {
                    const SE3 opt_pose(end_quat, end_t);
                    const double dp_prior = (opt_pose.translation() - prior_pose.translation()).norm();
                    const double dr_prior = (prior_pose.so3().inverse() * opt_pose.so3()).log().norm();
                    if (dp_prior >= options_.re_deskew_min_translation_m ||
                        dr_prior >= options_.re_deskew_min_rotation_rad) {
                         const auto refined_traj = BuildCorrectedTrajectory(imu_states_, prior_pose, opt_pose);
                         for (auto& kp : keypoints) {
                              Vec3d refined_end;
                              if (DeskewToEndImu(kp.raw_point, kp.timestamp, refined_traj, TIL_, opt_pose, refined_end)) {
                                   kp.end_point = refined_end;
                              }
                         }
                    }
               }
               if (converged) break;
          }
          common::Timer::Evaluate([&] {
               geometry_quality_=EvaluateLidarGeometry(final_correspondences_,candidate.rotation.toRotationMatrix(),
                                                      candidate.translation,options_.geometry.reference_length,
                                                      options_.huber_delta);
          }, "geometry_diagnostic");
          match_quality_.usable=options_.max_num_iteration>0 && geometry_quality_.valid;
          return match_quality_.usable;
     }

     std::optional<Neighborhood> lidarodom_m::computeNeighborhoodDistribution(const std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d>> &points)
     {
          Neighborhood neighborhood;
          if (points.empty())
          {
               return std::nullopt;
          }
          // Compute the normals
          Eigen::Vector3d barycenter(Eigen::Vector3d(0, 0, 0));
          for (auto &point : points)
          {
               barycenter += point;
          }

          barycenter /= (double)points.size();
          neighborhood.center = barycenter;

          Eigen::Matrix3d covariance_Matrix(Eigen::Matrix3d::Zero());
          for (auto &point : points)
          {
               for (int k = 0; k < 3; ++k)
                    for (int l = k; l < 3; ++l)
                         covariance_Matrix(k, l) += (point(k) - barycenter(k)) *
                                                    (point(l) - barycenter(l));
          }
          covariance_Matrix(1, 0) = covariance_Matrix(0, 1);
          covariance_Matrix(2, 0) = covariance_Matrix(0, 2);
          covariance_Matrix(2, 1) = covariance_Matrix(1, 2);
          neighborhood.covariance = covariance_Matrix;
          Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(covariance_Matrix);
          if (es.info() != Eigen::Success)
          {
               return std::nullopt;
          }

          double sigma_1 = sqrt(std::abs(es.eigenvalues()[2]));
          double sigma_2 = sqrt(std::abs(es.eigenvalues()[1]));
          double sigma_3 = sqrt(std::abs(es.eigenvalues()[0]));
          if (!std::isfinite(sigma_1) || !std::isfinite(sigma_2) || !std::isfinite(sigma_3) || sigma_1 < 1e-12)
          {
               return std::nullopt;
          }

          Eigen::Vector3d normal = es.eigenvectors().col(0);
          if (!normal.allFinite() || normal.norm() < 1e-12)
          {
               return std::nullopt;
          }
          neighborhood.normal = normal.normalized();
          neighborhood.a2D = (sigma_2 - sigma_3) / sigma_1;
          if (!std::isfinite(neighborhood.a2D))
          {
               return std::nullopt;
          }

          return neighborhood;
     }

     void lidarodom_m::addSurfCostFactor(std::vector<ceres::CostFunction *> &surf,
                                         std::vector<point3D> &keypoints, const cloudFrame *p_frame)
     {

          double lambda_weight = std::abs(options_.weight_alpha);
          double lambda_neighborhood = std::abs(options_.weight_neighborhood);
          const double kMaxPointToPlane = options_.max_dist_to_plane_icp;
          const double sum = lambda_weight + lambda_neighborhood;

          lambda_weight /= sum;
          lambda_neighborhood /= sum;

          const short nb_voxels_visited = p_frame->frame_id < options_.init_num_frames
                                              ? 2
                                              : options_.voxel_neighborhood;

          const int kThresholdCapacity = p_frame->frame_id < options_.init_num_frames
                                             ? 1
                                             : options_.threshold_voxel_occupancy;

          size_t num = keypoints.size();
          double knn_ms=0.;
          int num_residuals = 0;
          std::vector<LidarCorrespondence> candidates;
          const int candidate_budget=3*options_.max_num_residuals;
          candidates.reserve(candidate_budget);
          const double sparse_scene_distance_thresh_sq =
              options_.sparse_scene_distance_thresh * options_.sparse_scene_distance_thresh;

          for (int k = 0; k < num; k++)
          {
                auto &keypoint = keypoints[k];
                auto &raw_point = keypoint.raw_point;

                const bool sparse_far_point = raw_point.squaredNorm() >= sparse_scene_distance_thresh_sq;
                const int required_neighbors = sparse_far_point
                                                   ? std::max(options_.num_closest_neighbors + 2,
                                                              std::max(8, options_.min_number_neighbors / 2))
                                                   : options_.min_number_neighbors;
                const int max_neighbors = sparse_far_point
                                              ? std::max(required_neighbors, std::max(10, options_.max_number_neighbors / 2))
                                              : options_.max_number_neighbors;
                const double nearest_neighbor_limit =
                    options_.max_dist_to_plane_icp * options_.sparse_nearest_neighbor_ratio;
                const double max_neighbor_sq_distance = nearest_neighbor_limit * nearest_neighbor_limit;

                std::vector<voxel> voxels;
                const auto knn_start=std::chrono::steady_clock::now();
                auto vector_neighbors = searchNeighbors(voxel_map, keypoint.point,
                                                        nb_voxels_visited,
                                                        options_.size_voxel_map,
                                                        max_neighbors,
                                                        kThresholdCapacity,
                                                        options_.estimate_normal_from_neighborhood
                                                            ? nullptr
                                                            : &voxels,
                                                        max_neighbor_sq_distance);
                knn_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-knn_start).count();

                if (vector_neighbors.size() < required_neighbors)
                     continue;

                auto neighborhood = computeNeighborhoodDistribution(vector_neighbors);
                if (!neighborhood || neighborhood->a2D < options_.sparse_min_planarity)
                {
                     continue;
                }

                if (neighborhood->normal.dot(p_frame->p_state->translation_begin - keypoint.point) < 0)
                {
                     neighborhood->normal = -neighborhood->normal;
                }
                const double planarity_weight = std::pow(neighborhood->a2D, options_.power_planarity);
                const double weight = lambda_weight * planarity_weight + lambda_neighborhood *
                                                      std::exp(-(vector_neighbors[0] -
                                                                 keypoint.point)
                                                                    .norm() /
                                                               (kMaxPointToPlane *
                                                                required_neighbors));

               double point_to_plane_dist;
               for (int i(0); i < options_.num_closest_neighbors; ++i)
               {
                    point_to_plane_dist = std::abs((keypoint.point - vector_neighbors[i]).transpose() * neighborhood->normal);

                    if (point_to_plane_dist < options_.max_dist_to_plane_icp)
                    {

                         num_residuals++;

                         candidates.push_back({keypoint.end_point,vector_neighbors[i],neighborhood->normal,weight});

                         if (num_residuals >= candidate_budget) break;

                    }
               }

               if (num_residuals >= candidate_budget)
                    break;
          }
          common::Timer::Record("knn",knn_ms);
          const auto selected=SelectGeometricCoverage(candidates,options_.max_num_residuals,sampling_coverage_);
          for(size_t i:selected) {
               const auto& c=candidates[i];final_correspondences_.push_back(c);
               surf.push_back(CT_ICP::PointToPlaneFunctor::Create(c.anchor_world,c.end_imu,c.normal_world,c.weight));
          }
     }

     ///  ===================  for search neighbor  ===================================================
     using pair_distance_t = std::tuple<double, Eigen::Vector3d, voxel>;

     struct comparator
     {
          bool operator()(const pair_distance_t &left, const pair_distance_t &right) const
          {
               return std::get<0>(left) < std::get<0>(right);
          }
     };

     using priority_queue_t = std::priority_queue<pair_distance_t, std::vector<pair_distance_t>, comparator>;

     std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d>>
     lidarodom_m::searchNeighbors(const voxelHashMap &map, const Eigen::Vector3d &point,
                                  int nb_voxels_visited, double size_voxel_map,
                                  int max_num_neighbors, int threshold_voxel_capacity,
                                  std::vector<voxel> *voxels, double max_sq_distance)
     {

          if (max_num_neighbors <= 0)
          {
               if (voxels != nullptr)
                    voxels->clear();
               return {};
          }

          const voxel center_voxel = voxel::coordinates(point, size_voxel_map);
          const int32_t kx = center_voxel.x;
          const int32_t ky = center_voxel.y;
          const int32_t kz = center_voxel.z;

          // Collect all valid candidates first, then select KNN with nth_element.
          // This avoids per-candidate heap maintenance while preserving exact KNN semantics.
          thread_local std::vector<pair_distance_t> candidates;
          candidates.clear();
          const size_t min_candidate_capacity = static_cast<size_t>(max_num_neighbors) * 2;
          if (candidates.capacity() < min_candidate_capacity)
          {
               candidates.reserve(min_candidate_capacity);
          }

          voxel voxel_temp(kx, ky, kz);
          for (int32_t kxx = kx - nb_voxels_visited; kxx < kx + nb_voxels_visited + 1; ++kxx)
          {
               for (int32_t kyy = ky - nb_voxels_visited; kyy < ky + nb_voxels_visited + 1; ++kyy)
               {
                    for (int32_t kzz = kz - nb_voxels_visited; kzz < kz + nb_voxels_visited + 1; ++kzz)
                    {
                         voxel_temp.x = kxx;
                         voxel_temp.y = kyy;
                         voxel_temp.z = kzz;

                         auto search = map.find(voxel_temp);
                         if (search == map.end())
                         {
                              continue;
                         }

                         const auto &voxel_block = search.value();
                         if (voxel_block.NumPoints() < threshold_voxel_capacity)
                         {
                              continue;
                         }

                         for (int i(0); i < voxel_block.NumPoints(); ++i)
                         {
                              const auto &neighbor = voxel_block.points[i];
                              const double distance = (neighbor - point).squaredNorm();
                              if (max_sq_distance > 0.0 && distance > max_sq_distance)
                              {
                                   continue;
                              }
                              candidates.emplace_back(distance, neighbor, voxel_temp);
                         }
                    }
               }
          }

          if (candidates.empty())
          {
               if (voxels != nullptr)
                    voxels->clear();
               return {};
          }

          const size_t keep_size = std::min<size_t>(candidates.size(), static_cast<size_t>(max_num_neighbors));
          auto by_distance = [](const pair_distance_t &a, const pair_distance_t &b)
          {
               return std::get<0>(a) < std::get<0>(b);
          };

          if (candidates.size() > keep_size)
          {
               std::nth_element(candidates.begin(), candidates.begin() + keep_size, candidates.end(), by_distance);
               candidates.resize(keep_size);
          }
          std::sort(candidates.begin(), candidates.end(), by_distance);

          std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d>> closest_neighbors;
          closest_neighbors.reserve(keep_size);
          if (voxels != nullptr)
          {
               voxels->clear();
               voxels->reserve(keep_size);
          }

          for (const auto &candidate : candidates)
          {
               closest_neighbors.push_back(std::get<1>(candidate));
               if (voxels != nullptr)
                    voxels->push_back(std::get<2>(candidate));
          }

          return closest_neighbors;
     }

     void lidarodom_m::addPointToMap(voxelHashMap &map, const Eigen::Vector3d &point,
                                     double voxel_size,
                                     int max_num_points_in_voxel, double min_distance_points,
                                     int min_num_points)
     {
          const voxel key = voxel::coordinates(point, voxel_size);
          const int cur_frame = index_frame.load();
          const double min_dist_sq = min_distance_points * min_distance_points;

          voxelHashMap::iterator search = map.find(key);

          if (search != map.end())
          {
               auto &voxel_block = (search.value());
               const int prev_touched = voxel_block.last_touched_frame;
               voxel_block.Touch(cur_frame);

               const bool can_add = !voxel_block.IsFull();
               const bool can_replace =
                   !can_add && options_.enable_voxel_rolling_replace &&
                   (cur_frame - prev_touched) >= options_.voxel_replace_min_age_frames;
               if (can_add || can_replace)
               {
                    double sq_dist_min_to_points = 10 * voxel_size * voxel_size;
                    for (int i(0); i < voxel_block.NumPoints(); ++i)
                    {
                         auto &_point = voxel_block.points[i];
                         double sq_dist = (_point - point).squaredNorm();
                         if (sq_dist < sq_dist_min_to_points)
                         {
                              sq_dist_min_to_points = sq_dist;
                         }
                    }
                    if (sq_dist_min_to_points > min_dist_sq)
                    {
                         if (can_add)
                         {
                              if (min_num_points <= 0 || voxel_block.NumPoints() >= min_num_points)
                              {
                                   voxel_block.AddPoint(point, cur_frame);
                              }
                         }
                         else
                         {
                              voxel_block.ReplaceOldest(point, cur_frame);
                         }
                    }
               }
          }
          else
          {
               if (min_num_points <= 0)
               {
                    voxelBlock block(max_num_points_in_voxel);
                    block.AddPoint(point, cur_frame);
                    map[key] = std::move(block);
               }
          }
     }

     void lidarodom_m::map_incremental(cloudFrame *p_frame, cloudFrame *p_frame_aux_publish_only,
                                       bool update_map, int min_num_points)
     {
          //   only surf
          const bool need_scantext = static_cast<bool>(pub_scantext_data);
          const bool need_async_scan =
              async_scan_publisher_ && (!has_scan_subscriber_ || has_scan_subscriber_());
          const bool need_legacy_scan = !async_scan_publisher_ && static_cast<bool>(pub_cloud_to_ros);
          const bool need_points_world = need_scantext || need_async_scan || need_legacy_scan;

          if (need_points_world)
          {
               const size_t aux_point_count = p_frame_aux_publish_only == nullptr
                                                  ? 0
                                                  : p_frame_aux_publish_only->point_surf.size();
               points_world->points.reserve(p_frame->point_surf.size() + aux_point_count);
          }

          for (auto &point : p_frame->point_surf)
          {
               if (update_map)
               {
                    addPointToMap(voxel_map, point.point,
                                  options_.size_voxel_map, options_.max_num_points_in_voxel,
                                  options_.min_distance_points, min_num_points);
               }
               if (need_points_world)
               {
                    auto &p = points_world->points.emplace_back();
                    p.x = point.point.x();
                    p.y = point.point.y();
                    p.z = point.point.z();
                    p.intensity = point.intensity;
               }
          }
          if (need_points_world)
          {
               common::Timer::Evaluate([&] {
                    publishFrameProducts(SafeSE3(current_state->rotation, current_state->translation),
                                         p_frame->time_frame_end, p_frame_aux_publish_only);
               }, "cloud_products");
               points_world->clear();
          }
     }

     void lidarodom_m::publishFrameProducts(const SE3 &pose_of_lo, double stamp,
                                            const cloudFrame *p_frame_aux_publish_only)
     {
          const bool need_scantext = static_cast<bool>(pub_scantext_data);
          const bool need_async_scan =
              async_scan_publisher_ && (!has_scan_subscriber_ || has_scan_subscriber_());
          const bool need_legacy_scan = !async_scan_publisher_ && static_cast<bool>(pub_cloud_to_ros);
          if (!need_scantext && !need_async_scan && !need_legacy_scan)
          {
               return;
          }

          // Keep ScanContext on the main LIO cloud in non-fusion mode. The
          // auxiliary frame is appended only after this callback, so disabling
          // bundle fusion means exactly "publish only" for the auxiliary points.
          bool main_cloud_already_filtered = false;
          if (need_scantext)
          {
               FilterOutputCloudInPlace(*points_world, pose_of_lo, T_aft_base_inv_, cloud_pub_options);
               main_cloud_already_filtered = true;
               pub_scantext_data(points_world, pose_of_lo, stamp);
          }

          if (!need_async_scan && !need_legacy_scan)
          {
               return;
          }

          const bool has_aux_publish_points =
              p_frame_aux_publish_only != nullptr && !p_frame_aux_publish_only->point_surf.empty();
          if (has_aux_publish_points)
          {
               for (const auto &point : p_frame_aux_publish_only->point_surf)
               {
                    auto &p = points_world->points.emplace_back();
                    p.x = point.point.x();
                    p.y = point.point.y();
                    p.z = point.point.z();
                    p.intensity = point.intensity;
               }
          }

          if (need_async_scan)
          {
               // Move raw world cloud off the LIO thread; background worker runs
               // z/body filtering, 64-bit hash voxel downsampling, and ROS2 publish.
               CloudPtr outgoing;
               outgoing.swap(points_world);
               points_world.reset(new pcl::PointCloud<pcl::PointXYZI>());
               points_world->points.reserve(20000);
               async_scan_publisher_(std::move(outgoing), pose_of_lo, stamp);
               return;
          }

          if (!main_cloud_already_filtered || has_aux_publish_points)
          {
               // If ScanContext already filtered the main cloud, applying these
               // filters again handles only the newly appended auxiliary points.
               FilterOutputCloudInPlace(*points_world, pose_of_lo, T_aft_base_inv_, cloud_pub_options);
          }

          CloudPtr down = DownsampleCloudHash64(*points_world, cloud_pub_options.space_down_sample);
          if (pub_cloud_to_ros)
          {
               std::string laser_topic = "laser";
               pub_cloud_to_ros(laser_topic, down, stamp);
          }
     }

     void lidarodom_m::lasermap_fov_segment()
     {
          //   use predict pose here
          const Eigen::Vector3d location = current_state->translation;
          const double max_distance_sq = options_.max_distance * options_.max_distance;
          const int cur_frame = index_frame.load();
          std::vector<voxel> voxels_to_erase;
          voxels_to_erase.reserve(voxel_map.size() / 8 + 1);
          for (const auto &pair : voxel_map)
          {
               if (pair.second.points.empty())
               {
                    voxels_to_erase.push_back(pair.first);
                    continue;
               }

               const Eigen::Vector3d &pt = pair.second.points.front();
               const int age = cur_frame - pair.second.last_touched_frame;
               const bool too_far = (pt - location).squaredNorm() > max_distance_sq;
               const bool stale_transient =
                   options_.transient_voxel_max_points > 0 &&
                   options_.transient_voxel_max_age_frames > 0 &&
                   pair.second.NumPoints() <= options_.transient_voxel_max_points &&
                   age > options_.transient_voxel_max_age_frames;
               const bool too_old =
                   options_.max_voxel_age_frames > 0 &&
                   age > options_.max_voxel_age_frames;
               if (too_far || stale_transient || too_old)
               {
                    voxels_to_erase.push_back(pair.first);
               }
          }

          for (const auto &vox : voxels_to_erase)
          {
               voxel_map.erase(vox);
          }
     }

     bool lidarodom_m::IsPointInBodyBox(const Eigen::Vector3d &p_aft) const
     {
          const Eigen::Vector3d p_ref = cloud_pub_options.body_filter_in_base_frame
                                            ? (T_aft_base_inv_ * p_aft)
                                            : p_aft;
          return IsPointInsideBodyBox(p_ref, cloud_pub_options);
     }

     cloudFrame *lidarodom_m::buildFrame(std::vector<point3D> &const_surf, state *cur_state,
                                         double timestamp_begin, double timestamp_end)
     {
          std::vector<point3D> frame_surf = std::move(const_surf);
          Undistort(frame_surf);
          if (cloud_pub_options.enable_body_filter && cloud_pub_options.enable_pre_registration_body_filter)
          {
               frame_surf.erase(
                   std::remove_if(frame_surf.begin(), frame_surf.end(),
                                  [&](const point3D &p) { return IsPointInBodyBox(p.end_point); }),
                   frame_surf.end());
          }
          for (auto& point : frame_surf)
               transformPoint(point, cur_state->rotation, cur_state->translation);

          std::vector<point3D> empty_const_surf;
          cloudFrame *p_frame = new cloudFrame(std::move(frame_surf), std::move(empty_const_surf), cur_state);

          p_frame->time_frame_begin = timestamp_begin;
          p_frame->time_frame_end = timestamp_end;

          p_frame->dt_offset = 0;

          p_frame->frame_id = index_frame;

          return p_frame;
     }

     void lidarodom_m::stateInitialization()
     {
          const auto& begin=imu_states_.front();
          current_state->rotation_begin=begin.R_.unit_quaternion();
          current_state->translation_begin=begin.p_;
          current_state->velocity_begin=begin.v_;
          current_state->ba_begin=begin.ba_;
          current_state->bg_begin=begin.bg_;
          CommitFrameState(eskf_.GetNominalState(),*current_state);
     }

     std::vector<MeasureGroup> lidarodom_m::getMeasureMents()
     {
          std::vector<MeasureGroup> measurements;
          // std::cout << "get measurements called." << std::endl;
          while (true)
          {
               if (imu_buffer_.empty())
                    return measurements;

               if (lidar_buffer_.empty())
                    return measurements;

               const double lidar_begin_time = time_buffer_.front().first;
               const double lidar_end_time = lidar_begin_time + time_buffer_.front().second;

               if (imu_buffer_.back()->timestamp_ < lidar_end_time + delay_time_)
                    return measurements;

               MeasureGroup meas;

               meas.lidar_ = std::move(lidar_buffer_.front());
               meas.ingress_time_ = ingress_time_buffer_.front();
               meas.lidar_begin_time_ = time_buffer_.front().first;
               meas.lidar_end_time_ = meas.lidar_begin_time_ + time_buffer_.front().second;
               lidar_buffer_.pop_front();
               ingress_time_buffer_.pop_front();
               time_buffer_.pop_front();

               // std::cout << "end lidar" << std::endl;
               meas.imu_.clear();
               while(!imu_buffer_.empty() && imu_buffer_.front()->timestamp_<=meas.lidar_end_time_) {
                    meas.imu_.push_back(imu_buffer_.front());imu_buffer_.pop_front();
               }
               {
                    const double crop_begin = meas.lidar_begin_time_;
                    const double crop_end = meas.lidar_end_time_;
                    const double sync_margin = std::max(0.0, options_.aux_lidar_sync_margin);
                    const double query_begin = crop_begin - sync_margin;
                    const double query_end = crop_end + sync_margin;
                    const double aux_offset = options_.aux_lidar_time_offset;

                    while (!aux_lidar_buffer_.empty())
                    {
                         auto &aux_time = aux_lidar_time_buffer_.front();
                         auto &aux = aux_lidar_buffer_.front();

                         if (aux.empty())
                         {
                              aux_lidar_buffer_.pop_front();
                              aux_lidar_time_buffer_.pop_front();
                              aux_point_cursor_ = 0;
                              continue;
                         }

                         const double start_time = aux_time.first + aux_offset;
                         const double end_time = aux_time.first + aux_time.second + aux_offset;

                         // 1. aux 整帧在查询窗口之前 → 丢弃整帧
                         if (end_time < query_begin)
                         {
                              aux_lidar_buffer_.pop_front();
                              aux_lidar_time_buffer_.pop_front();
                              aux_point_cursor_ = 0;
                              continue;
                         }

                         // 2. aux 整帧在查询窗口之后 → 等下次主雷达帧
                         if (start_time > query_end)
                         {
                              break;
                         }

                         CropAuxPoints(aux,aux_point_cursor_,crop_begin,crop_end,aux_offset,meas.aux_lidar_);

                         // 4. 当前 aux 帧已经消费完，继续尝试下一帧，避免一个主帧内
                         //    多个 aux 包被后一个覆盖。
                         if (aux_point_cursor_ >= aux.size())
                         {
                              aux_lidar_buffer_.pop_front();
                              aux_lidar_time_buffer_.pop_front();
                              aux_point_cursor_ = 0;
                              continue;
                         }

                         // 当前 aux 帧还有未来点，后面的 aux 帧时间只会更晚，等待下次。
                         break;
                    }

                    if (meas.aux_lidar_.size() < min_aux_points_)
                    {
                         meas.aux_lidar_.clear();
                    }
                    else
                    {
                         meas.aux_lidar_time_ = crop_begin;
                    }

                    if(!imu_buffer_.empty())meas.imu_.push_back(imu_buffer_.front()); // read-only right bracket; not consumed
               }

                measurements.emplace_back(std::move(meas));
                return measurements; // bound queue lock: one scan per transaction
          }
     }

     bool lidarodom_m::Predict()
     {
          if(prediction_fault_ || !last_imu_)return false;
          imu_states_.push_back(eskf_.GetNominalState());
          const double end=measures_.lidar_end_time_;
          for(const auto& imu:measures_.imu_) {
               if(!imu)return false;
               const double current=eskf_.GetNominalState().timestamp_;
               if(imu->timestamp_<=current)continue;
               const double to=std::min(end,imu->timestamp_);
               if(to<=current)break;
               if(!PropagateInterval(eskf_,*last_imu_,*imu,to))return false;
               imu_states_.push_back(eskf_.GetNominalState());
               if(to==imu->timestamp_)last_imu_=imu;
               // If to lies inside [last_imu_,imu], retain the RAW left endpoint;
               // next frame uses the same interpolation convention as replay.
               if(to==end)break;
          }
          return imu_states_.size()>=2 && std::abs(eskf_.GetNominalState().timestamp_-end)<1e-9;
     }

     void lidarodom_m::Undistort(std::vector<point3D> &points)
     {
          const size_t before=points.size();
          const SE3 end=eskf_.GetNominalSE3();
          points.erase(std::remove_if(points.begin(),points.end(),[&](point3D& p) {
               return !DeskewToEndImu(p.raw_point,p.timestamp,imu_states_,TIL_,end,p.end_point);
          }),points.end());
          if (before!=points.size()) LOG(WARNING)<<"deskew_uncovered_or_invalid="<<(before-points.size())
              <<" stamp="<<std::setprecision(16)<<measures_.lidar_end_time_;
     }

     void lidarodom_m::TryInitIMU()
     {
          for (const auto &imu : measures_.imu_)
          {
               if (!imu || imu->timestamp_ <= last_init_imu_stamp_ ||
                   imu->quality_.degraded || imu->quality_.held_mask)
                    continue;
               last_init_imu_stamp_ = imu->timestamp_;
               imu_init_.AddIMU(*imu);
          }

          if (imu_init_.InitSuccess())
          {
               // Pick the last IMU at or before lidar_end_time_ (not the unconsumed right-bracket IMU
               // after lidar_end_time_), and align ESKF initial time to lidar_end_time_ so the next
               // frame's leading LiDAR points are fully covered during deskew.
               IMUPtr last_in_window = nullptr;
               for (const auto &imu : measures_.imu_)
               {
                    if (imu && imu->timestamp_ <= measures_.lidar_end_time_)
                    {
                         last_in_window = imu;
                    }
               }
               if (!last_in_window)
               {
                    return;
               }

               zjloc::ESKFD::Options options = options_.eskf_options;
               options.max_imu_gap_ = options_.max_imu_gap_s;
               eskf_.SetInitialConditions(options, imu_init_.GetInitBg(), imu_init_.GetInitBa(),
                                          imu_init_.GetGravity(), imu_init_.GetInitR());
               eskf_.SetInitialTime(measures_.lidar_end_time_);
               last_imu_ = last_in_window;
               gyro_measurement_variance_ = imu_init_.GetCovGyro().cwiseMax(1e-12);
               last_accepted_lidar_stamp_ = measures_.lidar_end_time_;
               imu_need_init_ = false;

               std::cout << ANSI_COLOR_GREEN_BOLD << "IMU初始化成功" << ANSI_COLOR_RESET << std::endl;
          }
     }

}
