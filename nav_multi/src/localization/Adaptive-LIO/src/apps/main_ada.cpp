// c++ lib
#include <atomic>
#include <cmath>
#include <vector>
#include <mutex>
#include <queue>
#include <thread>
#include <chrono>
#include <functional>
#include <memory>
#include <deque>
#include <algorithm>
#include <limits>
#include <optional>
#include <stdexcept>

// ros2 lib
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"
#include <fstream>
#include <iomanip>
#include "nav_msgs/msg/path.hpp"
#include <tf2_ros/transform_broadcaster.h>
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2/transform_datatypes.h"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <gflags/gflags.h>
#include <glog/logging.h>
#include <yaml-cpp/yaml.h>
#include <pcl/common/transforms.h>

#include "common/utility.h"
#include "preprocess/cloud_convert/cloud_convert2.h"
#include "lio/lidarodom.h"
#include "apps/estimator_startup.h"
#include "apps/imu_diagnostics.h"
#include "apps/imu_odom_output.h"

#include "scantext_module/Mapping.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"

DEFINE_string(config_file, "", "Path to adaptive_lio config YAML.");
DEFINE_string(trajectory_file, "", "Optional committed LiDAR posterior TUM trajectory.");
DEFINE_double(startup_elapsed_seconds, 0.0, "Startup time already spent before this launch attempt.");

#define DEBUG_FILE_DIR(name) (std::string(std::string(ROOT_DIR) + "Log/" + name))

int main(int argc, char **argv)
{
    using Startup = zjloc::EstimatorStartup;
    const auto process_started = Startup::Clock::now();
    // 处理命令行参数，将gflags参数与ROS2参数分离
    // Debug: print initial argv for diagnosing flag parsing issues
    std::cout << "[adaptive_lio] argv before init:";
    for (int i = 0; i < argc; ++i)
    {
        std::cout << " '" << (argv[i] ? argv[i] : std::string("(null)")) << "'";
    }
    std::cout << std::endl;

    // Initialize logging and ROS2. Important: call rclcpp::init before
    // parsing Google gflags so ROS2's --ros-args (and -r) are handled by
    // rclcpp and not consumed (or rejected) by gflags.
    google::InitGoogleLogging(argv[0]);
    FLAGS_stderrthreshold = google::INFO;
    FLAGS_colorlogtostderr = true;

    rclcpp::init(argc, argv);

    // Build a filtered argv for gflags so ROS2 launch args are not seen by gflags.
    // Keep program name.
    std::vector<char *> gflags_argv;
    gflags_argv.push_back(argv[0]);
    for (int i = 1; i < argc; ++i)
    {
        std::string a(argv[i]);
        // Skip ROS2-specific markers and remappings
        if (a == "--ros-args")
        {
            continue;
        }
        if (a.rfind("--ros", 0) == 0)
        {
            continue;
        }
        if (a == "-r")
        {
            // remap flag, skip it (its argument is the remapping spec which
            // usually starts with __node:= or topic remap; skip that token too)
            continue;
        }
        if (a.rfind("__", 0) == 0)
        {
            // __node:=... or other remap specs
            continue;
        }
        if (a == "--params-file")
        {
            // skip params-file and its value (if present)
            ++i;
            continue;
        }
        // otherwise keep the arg for gflags
        gflags_argv.push_back(argv[i]);
    }

    int gflags_argc = static_cast<int>(gflags_argv.size());
    char **gflags_argv_ptr = gflags_argv.data();
    google::ParseCommandLineFlags(&gflags_argc, &gflags_argv_ptr, true);
    auto node = rclcpp::Node::make_shared("adaptive_lio_node");

    std::string config_file = FLAGS_config_file.empty()
                                  ? std::string(ROOT_DIR) + "config/mapping_m.yaml"
                                  : FLAGS_config_file;
    std::cout << ANSI_COLOR_GREEN << "config_file:" << config_file << ANSI_COLOR_RESET << std::endl;

    // Init Scantext Modules
    auto scantext_mapping = std::make_shared<scantext::MappingCore>();
    scantext::SCParams scantext_params;

    // Load configs
    try
    {
        auto yaml_mapping_ = YAML::LoadFile(config_file);
        if (yaml_mapping_["mapping_module"])
        {
            scantext::MappingCore::Config cfg;
            auto node = yaml_mapping_["mapping_module"];
            if (node["enable_mapping"])
                cfg.enable_mapping = node["enable_mapping"].as<bool>();
            if (node["keyframe_dist_thresh"])
                cfg.keyframe_dist_thresh = node["keyframe_dist_thresh"].as<double>();
            if (node["keyframe_angle_thresh"])
                cfg.keyframe_angle_thresh = node["keyframe_angle_thresh"].as<double>();
            if (node["map_save_path"])
                cfg.map_save_path = node["map_save_path"].as<std::string>();
            if (node["auto_save_interval"])
                cfg.auto_save_interval = node["auto_save_interval"].as<double>();
            scantext_mapping->setConfig(cfg);

            if (node["scantext"])
            {
                auto sc_node = node["scantext"];
                if (sc_node["num_ring"])
                    scantext_params.num_ring = sc_node["num_ring"].as<int>();
                if (sc_node["num_sector"])
                    scantext_params.num_sector = sc_node["num_sector"].as<int>();
                if (sc_node["max_radius"])
                    scantext_params.max_radius = sc_node["max_radius"].as<double>();
                if (sc_node["lidar_height"])
                    scantext_params.lidar_height = sc_node["lidar_height"].as<double>();
                if (sc_node["use_scpp"])
                    scantext_params.use_scpp = sc_node["use_scpp"].as<bool>();
                if (sc_node["scpp_search_ratio"])
                    scantext_params.scpp_search_ratio = sc_node["scpp_search_ratio"].as<double>();
                if (sc_node["cart_x_unit"])
                    scantext_params.cart_x_unit = sc_node["cart_x_unit"].as<double>();
                if (sc_node["cart_y_unit"])
                    scantext_params.cart_y_unit = sc_node["cart_y_unit"].as<double>();
                if (sc_node["cart_x_max"])
                    scantext_params.cart_x_max = sc_node["cart_x_max"].as<double>();
                if (sc_node["cart_y_max"])
                    scantext_params.cart_y_max = sc_node["cart_y_max"].as<double>();
            }
            scantext_mapping->setScanContextParams(scantext_params);
        }
    }
    catch (const std::exception &e)
    {
        std::cerr << "Error loading scantext configs: " << e.what() << std::endl;
    }

    auto lio = std::make_unique<zjloc::lidarodom_m>();
    if (!lio->init(config_file))
    {
        return -1;
    }

    auto yaml_cfg = YAML::LoadFile(config_file);
    const auto common = yaml_cfg["common"];
    const auto timeout_option = common["startup_timeout_seconds"];
    const auto stability_option = common["imu_startup_stable_seconds"];
    const double startup_timeout = timeout_option ? timeout_option.as<double>() : 10.0;
    const double startup_stable = stability_option ? stability_option.as<double>() : 0.25;
    if (!std::isfinite(startup_timeout) || startup_timeout <= 0.0 ||
        !std::isfinite(startup_stable) || startup_stable < 0.0 || startup_stable >= startup_timeout ||
        !std::isfinite(FLAGS_startup_elapsed_seconds) || FLAGS_startup_elapsed_seconds < 0.0)
    {
        throw std::invalid_argument("Invalid startup timeout or IMU stability window");
    }
    const double startup_remaining = startup_timeout - FLAGS_startup_elapsed_seconds;
    if (startup_remaining <= 0.0)
    {
        LOG(ERROR) << "Startup deadline elapsed before this attempt";
        return 1;
    }
    Startup startup(process_started + std::chrono::duration<double>(startup_remaining));

    auto pub_scan = node->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/livox/scan", rclcpp::SensorDataQoS().keep_last(1));

    const SE3 scan_T_aft_base_inv = lio->GetAftToBaseInv();
    const zjloc::cloud_pub_m scan_filter_options = lio->GetCloudPubOptions();

    struct ScanPublishTask
    {
        zjloc::CloudPtr cloud;
        SE3 pose;
        double time;
    };

    std::deque<ScanPublishTask> scan_publish_queue;
    std::mutex scan_publish_queue_mutex;
    std::condition_variable scan_publish_queue_cv;
    bool stop_scan_publish_thread = false;
    std::thread scan_publish_worker;
    auto scan_publish_run = [&]()
                                    {
        while (true)
        {
            ScanPublishTask task;
            {
                std::unique_lock<std::mutex> lock(scan_publish_queue_mutex);
                scan_publish_queue_cv.wait(lock, [&]() {
                    return stop_scan_publish_thread || !scan_publish_queue.empty();
                });

                if (stop_scan_publish_thread && scan_publish_queue.empty())
                {
                    break;
                }

                task = std::move(scan_publish_queue.front());
                scan_publish_queue.pop_front();
            }

            if (!task.cloud)
            {
                continue;
            }

            zjloc::FilterOutputCloudInPlace(
                *task.cloud, task.pose, scan_T_aft_base_inv, scan_filter_options);
            zjloc::CloudPtr down = zjloc::DownsampleCloudHash64(
                *task.cloud, scan_filter_options.space_down_sample);

            sensor_msgs::msg::PointCloud2 cloud_output;
            pcl::toROSMsg(*down, cloud_output);
            cloud_output.header.stamp = get_ros_time(task.time);
            cloud_output.header.frame_id = "odom";
            pub_scan->publish(cloud_output);
        } };

    auto async_scan_pub_func = std::function<bool(zjloc::CloudPtr && raw_cloud, const SE3 & pose, double time)>(
        [&](zjloc::CloudPtr &&raw_cloud, const SE3 &pose, double time)
        {
            if (!raw_cloud || pub_scan->get_subscription_count() == 0)
            {
                return true;
            }

            {
                std::lock_guard<std::mutex> lock(scan_publish_queue_mutex);
                if (scan_publish_queue.size() >= 2)
                {
                    scan_publish_queue.pop_front();
                }
                scan_publish_queue.push_back({std::move(raw_cloud), pose, time});
            }
            scan_publish_queue_cv.notify_one();
            return true;
        }

    );

    auto pubLaserOdometry = node->create_publisher<nav_msgs::msg::Odometry>("/odom", 100);
    auto pubLidarOdometry = node->create_publisher<nav_msgs::msg::Odometry>("/odom/lidar",100);
    auto pubOdomStatus = node->create_publisher<std_msgs::msg::String>(
        "/odom/status",rclcpp::QoS(1).reliable().transient_local());
    auto pubLaserOdometryPath = node->create_publisher<nav_msgs::msg::Path>("/odometry_path", 5);

    // 创建tf广播器
    auto tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(node);
    nav_msgs::msg::Path laser_odo_path;

    auto imu_odom_output = std::make_shared<ImuOdomOutput>(
        laser_odo_path,
        pubLaserOdometry,
        pubLaserOdometryPath,
        node->get_clock(),
        tf_broadcaster.get(),
        "odom",
        "aft_mapped");

    // User setup: IMU is colocated/aligned with aft_mapped frame
    imu_odom_output->SetAftToBaseTransform(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
    imu_odom_output->SetBaseLinkFrame("base_link");
    imu_odom_output->SetStatusPublisher(pubOdomStatus);

    if (yaml_cfg["common"])
    {
        const auto common = yaml_cfg["common"];
        if (common["fusion_base_link_frame"])
        {
            imu_odom_output->SetBaseLinkFrame(common["fusion_base_link_frame"].as<std::string>());
        }
        if (common["fusion_aft_to_base_xyzrpy"])
        {
            auto arr = common["fusion_aft_to_base_xyzrpy"].as<std::vector<double>>();
            if (arr.size() == 6)
            {
                imu_odom_output->SetAftToBaseTransform(
                    Eigen::Vector3d(arr[0], arr[1], arr[2]),
                    Eigen::Vector3d(arr[3], arr[4], arr[5]));
            }
        }
        if (common["fusion_max_path_poses"])
        {
            imu_odom_output->SetMaxPathPoses(common["fusion_max_path_poses"].as<size_t>());
        }
        if (common["fusion_history_seconds"])
        {
            imu_odom_output->SetHistorySeconds(common["fusion_history_seconds"].as<double>());
        }
        if (common["fusion_prediction_limit_s"])
        {
            imu_odom_output->SetPredictionLimit(common["fusion_prediction_limit_s"].as<double>());
        }
        if (common["fusion_tf_stale_limit_s"])
        {
            imu_odom_output->SetTfStaleLimit(common["fusion_tf_stale_limit_s"].as<double>());
        }
        if (common["fusion_fault_stale_limit_s"])
        {
            imu_odom_output->SetFaultStaleLimit(common["fusion_fault_stale_limit_s"].as<double>());
        }
    }

    const auto stop_estimators = [&] {
        imu_odom_output->Fail();
        lio->RequestStop();
    };
    const auto trigger_fault = [&](const char *source) {
        if (!startup.Fail(Startup::Clock::now())) return;
        const auto phase = startup.GetPhase();
        LOG(ERROR) << "Adaptive-LIO fault from " << source << ", "
                   << (phase == Startup::Phase::RuntimeFault ? "odometry origin already in use" :
                       phase == Startup::Phase::TimedOut ? "startup deadline elapsed" :
                       "before first odometry output");
        stop_estimators();
    };

    std::ofstream posterior_trajectory;
    if(!FLAGS_trajectory_file.empty()){
        posterior_trajectory.open(FLAGS_trajectory_file);
        if(!posterior_trajectory)throw std::runtime_error("cannot open trajectory_file");
        posterior_trajectory<<std::setprecision(17);
    }
    lio->SetFaultCallback([&] { trigger_fault("lio"); });
    imu_odom_output->SetFaultCallback([&] { trigger_fault("imu_odom_output"); });
    imu_odom_output->SetFirstPublishGuard([&] { return startup.BeginOutput(Startup::Clock::now()); });
    lio->SetStateCallback([&](const zjloc::LioStateUpdate& state) {
        if (state.has_lidar_correction) imu_odom_output->OnState(state);
        const auto projected=zjloc::ProjectOdometry(state.state,Vec3d::Zero(),Vec3d::Zero());
        const auto& p=projected.pose.translation();const auto q=projected.pose.unit_quaternion();
        nav_msgs::msg::Odometry odom;
        odom.header.stamp=get_ros_time(state.state.nav.timestamp_);
        odom.header.frame_id="odom";odom.child_frame_id="aft_mapped";
        odom.pose.pose.position.x=p.x();odom.pose.pose.position.y=p.y();odom.pose.pose.position.z=p.z();
        odom.pose.pose.orientation.x=q.x();odom.pose.pose.orientation.y=q.y();
        odom.pose.pose.orientation.z=q.z();odom.pose.pose.orientation.w=q.w();
        for(int r=0;r<6;++r)for(int c=0;c<6;++c)odom.pose.covariance[r*6+c]=projected.pose_cov(r,c);
        // Pose-only committed posterior. Twist is not an observation on this
        // topic; match rejection remains available in the LIO quality logs.
        pubLidarOdometry->publish(odom);
        if(posterior_trajectory.is_open())posterior_trajectory<<state.state.nav.timestamp_<<' '
            <<p.x()<<' '<<p.y()<<' '<<p.z()<<' '<<q.x()<<' '<<q.y()<<' '<<q.z()<<' '<<q.w()<<'\n';
    });
    // Scantext processing queue
    struct ScantextTask
    {
        scantext::ScanContext::SCDescriptor sc;
        scantext::ScanContext::RingKey rk;
        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_ds;
        Eigen::Isometry3d odom_pose;
        double time;
    };

    const bool scantext_enabled = scantext_mapping && scantext_mapping->getConfig().enable_mapping;

    std::queue<ScantextTask> scantext_queue;
    std::mutex scantext_queue_mutex;
    std::condition_variable scantext_queue_cv;
    bool stop_scantext_thread = false;
    std::thread scantext_worker;

    auto scantext_run = [&]() {
    while (true) {
        ScantextTask task;
        {
            std::unique_lock<std::mutex> lock(scantext_queue_mutex);
            // Wait for task or stop signal
            scantext_queue_cv.wait(lock, [&]() { return !scantext_queue.empty() || stop_scantext_thread; });

            if (stop_scantext_thread && scantext_queue.empty()) break;

            task = scantext_queue.front();
            scantext_queue.pop();
        }

        if (!scantext_mapping) continue;
        

        // 1) mapping：如果 enable_mapping，且满足内部 keyframe 条件，则入库
        std::shared_ptr<scantext::KeyFrame> new_kf;
        if (scantext_mapping->getConfig().enable_mapping) {
            bool added = scantext_mapping->addFrameWithSC(
                task.cloud_ds, task.odom_pose, task.time, task.sc, task.rk, &new_kf);

            // if (added && new_kf) {
            //     // 增量更新 relo 的 map（重要！否则 mapping 模式下 relo 永远空 map）
            //     scantext_relo->addKeyFrame(new_kf);
            // }
        }
    }
    };

    Eigen::Isometry3d last_sc_pose = Eigen::Isometry3d::Identity();
    double last_sc_time = 0.0;
    bool has_last_sc = false;

    scantext::ScanContext sc_extractor(scantext_params);

    auto scantext_cbk =
        std::function<bool(const zjloc::CloudPtr &, const SE3 &, double)>(
            [&](const zjloc::CloudPtr &points_world,
                const SE3 &pose,
                double time) -> bool
            {
                if (!scantext_mapping || !points_world || !scantext_mapping->getConfig().enable_mapping)
                    return true;

                // --- pose -> Eigen ---
                Eigen::Isometry3d eigen_pose = Eigen::Isometry3d::Identity();
                eigen_pose.linear() = pose.rotationMatrix();
                eigen_pose.translation() = pose.translation();

                // --- Step2: 只在关键帧/低频做 SC ---
                const double dist_th =
                    scantext_mapping->getConfig().keyframe_dist_thresh > 1e-6 ? scantext_mapping->getConfig().keyframe_dist_thresh : 1.0;

                const double ang_th =
                    scantext_mapping->getConfig().keyframe_angle_thresh > 1e-6 ? scantext_mapping->getConfig().keyframe_angle_thresh : 0.2;

                const double time_th = 1.0; // 1Hz 兜底（可放到 yaml）

                bool do_sc = false;
                if (!has_last_sc)
                {
                    do_sc = true;
                }
                else
                {
                    Eigen::Isometry3d delta = last_sc_pose.inverse() * eigen_pose;
                    double dist = delta.translation().norm();
                    double ang = Eigen::AngleAxisd(delta.rotation()).angle();
                    double dt = time - last_sc_time;

                    do_sc = (dist >= dist_th) || (ang >= ang_th) || (dt >= time_th);
                }

                if (!do_sc)
                {
                    return true; // 不做 SC，直接返回，不占用队列
                }

                has_last_sc = true;
                last_sc_pose = eigen_pose;
                last_sc_time = time;

                auto cloud_local = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
                if (!points_world->empty())
                {
                    const Eigen::Matrix4f t_imu_world = eigen_pose.matrix().cast<float>().inverse();
                    pcl::transformPointCloud(*points_world, *cloud_local, t_imu_world);
                }

                // Descriptor uses committed frame-end IMU coordinates; pose is T_WI.
                auto sc = sc_extractor.makeScanContext(*cloud_local);
                auto rk = sc_extractor.makeRingKey(sc);

                // --- 为 ICP / (可选)建图存储 构造一个小云（上限 2000 点）---
                constexpr size_t MAX_DS_PTS = 2000;
                auto cloud_ds = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
                if (!cloud_local->empty())
                {
                    cloud_ds->reserve(std::min(cloud_local->size(), MAX_DS_PTS));
                    size_t step = std::max<size_t>(1, cloud_local->size() / MAX_DS_PTS);

                    for (size_t i = 0; i < cloud_local->size(); i += step)
                    {
                        cloud_ds->push_back(cloud_local->points[i]);
                    }
                }

                // --- push 轻量任务到队列 ---
                {
                    std::lock_guard<std::mutex> lock(scantext_queue_mutex);
                    if (scantext_queue.size() < 5)
                    {
                        scantext_queue.push({sc, rk, cloud_ds, eigen_pose, time});
                    }
                }
                scantext_queue_cv.notify_one();

                return true;
            });

    auto vel_pub = node->create_publisher<std_msgs::msg::Float32>("/velocity", 1);
    auto dist_pub = node->create_publisher<std_msgs::msg::Float32>("/move_dist", 1);

    auto save_map_srv =
        node->create_service<std_srvs::srv::Trigger>(
            "save_map_service",
            [&](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                std::shared_ptr<std_srvs::srv::Trigger::Response> res)
            {
                std::string path = scantext_mapping->getConfig().map_save_path;
                std::string db_path = std::string(ROOT_DIR) + "map_db";

                scantext_mapping->saveMapAsync(path);

                res->success = true;
                res->message = "Map saving started asynchronously";
            });

    auto data_pub_func = std::function<bool(std::string & topic_name, double time1, double time2)>(
        [&](std::string &topic_name, double time1, double time2)
        {
            std_msgs::msg::Float32 time_rviz;

            time_rviz.data = time1;
            if (topic_name == "velocity")
                vel_pub->publish(time_rviz);
            else
                dist_pub->publish(time_rviz);

            return true;
        }

    );

    lio->SetHasScanSubscriber([&]() { return pub_scan->get_subscription_count() > 0; });
    lio->SetAsyncScanPublisher(std::move(async_scan_pub_func));
    lio->setFunc(std::move(data_pub_func));
    if (scantext_enabled)
    {
        lio->setFunc(std::move(scantext_cbk));
    }

    auto convert = std::make_unique<zjloc::CloudConvert2>();
    convert->LoadFromYAML(config_file);
    auto aux_convert = std::make_unique<zjloc::CloudConvert2>();
    aux_convert->LoadFromYAML(config_file);

    std::cout << ANSI_COLOR_GREEN_BOLD << "init successful" << ANSI_COLOR_RESET << std::endl;

    std::string laser_topic = yaml_cfg["common"]["lid_topic"].as<std::string>();
    const auto aux_topic_cfg = yaml_cfg["common"]["aux_lidar_topic"];
    const std::string aux_laser_topic = aux_topic_cfg ? aux_topic_cfg.as<std::string>() : "";
    std::string imu_topic = yaml_cfg["common"]["imu_topic"].as<std::string>();
    const double gnorm = yaml_cfg["common"]["gnorm"].as<double>();
    if(!std::isfinite(gnorm) || gnorm<=0)throw std::runtime_error("gnorm must be finite and positive");
    zjloc::ImuQualityOptions imu_quality_options;
    const auto iq=yaml_cfg["imu_quality"];
    if(iq) {
        auto vector_option=[&](const char* key,Vec3d& out){
            if(!iq[key])return;
            const auto values=iq[key].as<std::vector<double>>();
            if(values.size()!=3)throw std::runtime_error(std::string(key)+" must have three SI values");
            out=Vec3d(values[0],values[1],values[2]);
        };
        vector_option("gyro_limit_rad_s",imu_quality_options.gyro_limit);
        vector_option("accel_limit_m_s2",imu_quality_options.accel_limit);
        if(iq["saturation_ratio"])imu_quality_options.saturation_ratio=iq["saturation_ratio"].as<double>();
        if(iq["max_gap_seconds"])imu_quality_options.max_gap_seconds=iq["max_gap_seconds"].as<double>();
        if(iq["hold_seconds"])imu_quality_options.hold_seconds=iq["hold_seconds"].as<double>();
        if(iq["noise_multiplier"])imu_quality_options.noise_multiplier=iq["noise_multiplier"].as<double>();
        if(iq["recovery_samples"])imu_quality_options.recovery_samples=iq["recovery_samples"].as<int>();
    }
    zjloc::ImuQualityGate imu_quality_gate(imu_quality_options);
    zjloc::StartupImuWindow startup_imu(startup_stable, imu_quality_options.max_gap_seconds);
    std::atomic<double> first_forwarded_imu_stamp{std::numeric_limits<double>::infinity()};
    const auto timestamp_recovery_wait = std::chrono::ceil<Startup::Clock::duration>(
        std::chrono::duration<double>(std::min(0.05, imu_quality_options.max_gap_seconds)));
    // All access to the outlier deadline is serialized by the IMU callback group.
    std::optional<Startup::Clock::time_point> timestamp_recovery_deadline;
    rclcpp::TimerBase::SharedPtr timestamp_recovery_timer;
    // Diagnostic history is also confined to the IMU callback group.
    double last_raw_imu_stamp = std::numeric_limits<double>::quiet_NaN();
    std::optional<Startup::Clock::time_point> last_raw_imu_receive_time;
    std::uint64_t consecutive_imu_drops = 0;
    zjloc::ImuDiagnosticSample isolated_imu;
    const auto imu_diagnostic_phase = [&](Startup::Phase phase) {
        switch (phase) {
            case Startup::Phase::Starting:
                return std::isfinite(first_forwarded_imu_stamp.load()) ? "STARTUP_ESTIMATOR" : "STARTUP_IMU_WINDOW";
            case Startup::Phase::Running: return "RUNNING";
            case Startup::Phase::StartupFault: return "STARTUP_FAULT";
            case Startup::Phase::RuntimeFault: return "RUNTIME_FAULT";
            case Startup::Phase::TimedOut: return "STARTUP_TIMEOUT";
        }
        return "UNKNOWN";
    };
    const auto format_imu_diagnostic = [&](const zjloc::ImuDiagnosticSample& sample, Startup::Phase phase) {
        return std::string(" phase=") + imu_diagnostic_phase(phase) + ' ' +
               sample.Format(imu_quality_options.max_gap_seconds);
    };
    const auto recovery_wait_ms = std::chrono::duration<double, std::milli>(timestamp_recovery_wait).count();
    const auto clear_timestamp_recovery = [&] {
        timestamp_recovery_deadline.reset();
        timestamp_recovery_timer->cancel();
    };
    const auto expire_timestamp_recovery = [&](std::optional<double> late_stamp) {
        clear_timestamp_recovery();
        auto diagnostic = isolated_imu;
        diagnostic.consecutive_drops = consecutive_imu_drops;
        LOG(ERROR) << "IMU time outlier was not followed by a continuous sample before the deadline"
                   << " [IMU_TIME_FAULT]" << format_imu_diagnostic(diagnostic, startup.GetPhase())
                   << " action=FAULT trigger=RECOVERY_TIMEOUT recovery_wait_ms=" << recovery_wait_ms
                   << " deadline_source=" << (late_stamp ? "IMU_CALLBACK" : "TIMER")
                   << std::fixed << std::setprecision(9)
                   << " last_seen_raw_stamp=" << late_stamp.value_or(last_raw_imu_stamp);
        lio->Fail();
    };
    const auto lidar_input_ready = [&](const auto &header) {
        const double stamp = header.stamp.sec + header.stamp.nanosec * 1e-9;
        return !startup.Failed() && stamp >= first_forwarded_imu_stamp.load();
    };
    if(imu_quality_options.gyro_limit.isZero() || imu_quality_options.accel_limit.isZero())
        LOG(WARNING)<<"IMU saturation limits unspecified for at least one sensor; configure actual SI ranges";

    std::ofstream imu_trace;
    if (const char *trace_path = std::getenv("ADAPTIVE_LIO_IMU_TRACE"))
    {
        if (*trace_path != '\0')
        {
            imu_trace.open(trace_path);
        }
    }

    auto livox_pcl_cbk = [&](const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg)
    {
        if (!lidar_input_ready(msg->header)) return;
        const auto ingress_time = std::chrono::steady_clock::now();
        std::vector<std::vector<point3D>> cloud_vec;
        std::vector<double> t_out;

        zjloc::common::Timer::Evaluate([&]()
                                       { convert->Process(msg, cloud_vec, t_out, false); },
                                       "laser convert");

        if (cloud_vec.empty() || t_out.empty())
        {
            return;
        }

        const size_t segment_count = std::min(cloud_vec.size(), t_out.size());
        for (size_t i = 0; i < segment_count; i++)
        {
            auto &cloud_out = cloud_vec[i];
            const double sample_size = 0.01;
            zjloc::common::Timer::Evaluate(
                [&] { random_voxel_sampling(cloud_out, sample_size); }, "laser ds");
            lio->pushData(std::move(cloud_out),
                          std::make_pair(msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9 + t_out[i] - t_out[0], t_out[0]),
                          false, ingress_time);
        }
    };

    auto aux_livox_pcl_cbk = [&](const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg)
    {
        if (!lidar_input_ready(msg->header)) return;
        std::vector<std::vector<point3D>> cloud_vec;
        std::vector<double> t_out;

        zjloc::common::Timer::Evaluate([&]()
                                       { aux_convert->Process(msg, cloud_vec, t_out, true); },
                                       "aux laser convert");

        if (cloud_vec.empty() || t_out.empty())
        {
            return;
        }

        auto &cloud_out = cloud_vec[0];
        const double sample_size = 0.01;
        zjloc::common::Timer::Evaluate(
            [&] { random_voxel_sampling(cloud_out, sample_size); }, "laser ds");

        lio->pushData(std::move(cloud_out),
                      std::make_pair(msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9, t_out[0]),
                      true);
    };

    auto standard_pcl_cbk = [&](const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        if (!lidar_input_ready(msg->header)) return;
        const auto ingress_time = std::chrono::steady_clock::now();
        std::vector<std::vector<point3D>> cloud_vec;
        std::vector<double> t_out;
        zjloc::common::Timer::Evaluate([&]()
                                       { convert->Process(msg, cloud_vec, t_out); },
                                       "laser convert");

        if (cloud_vec.empty() || t_out.empty())
        {
            return;
        }

        const size_t segment_count = std::min(cloud_vec.size(), t_out.size());
        for (size_t i = 0; i < segment_count; i++)
        {
            auto &cloud_out = cloud_vec[i];
            const double sample_size = 0.01;
            zjloc::common::Timer::Evaluate(
                [&] { random_voxel_sampling(cloud_out, sample_size); }, "laser ds");

            lio->pushData(std::move(cloud_out),
                          std::make_pair(msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9 + t_out[i] - t_out[0], t_out[0]),
                          false, ingress_time);
        }
    };

    auto aux_standard_pcl_cbk = [&](const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        if (!lidar_input_ready(msg->header)) return;
        std::vector<std::vector<point3D>> cloud_vec;
        std::vector<double> t_out;
        zjloc::common::Timer::Evaluate([&]()
                                       { aux_convert->Process(msg, cloud_vec, t_out); },
                                       "aux laser convert");

        if (cloud_vec.empty() || t_out.empty())
        {
            return;
        }

        auto &cloud_out = cloud_vec[0];
        const double sample_size = 0.01;
        zjloc::common::Timer::Evaluate(
            [&] { random_voxel_sampling(cloud_out, sample_size); }, "laser ds");

        lio->pushData(std::move(cloud_out),
                      std::make_pair(msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9, t_out[0]),
                      true);
    };

    auto imuHandler = [&](const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        if (startup.Failed()) return;
        const auto received = Startup::Clock::now();
        const double stamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        if (timestamp_recovery_deadline && received >= *timestamp_recovery_deadline)
        {
            expire_timestamp_recovery(stamp);
            return;
        }
        zjloc::ImuDiagnosticSample diagnostic;
        diagnostic.raw_stamp = stamp;
        diagnostic.last_raw_stamp = last_raw_imu_stamp;
        diagnostic.last_accepted_stamp = imu_quality_gate.LastAcceptedStamp();
        if (last_raw_imu_receive_time)
            diagnostic.receive_dt_ms = std::chrono::duration<double, std::milli>(received - *last_raw_imu_receive_time).count();
        last_raw_imu_stamp = stamp;
        last_raw_imu_receive_time = received;
        if (imu_odom_output)
        {
            imu_odom_output->TraceIngress(stamp);
        }

        IMUPtr imu = std::make_shared<zjloc::IMU>(
            stamp,
            Vec3d(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z),
            Vec3d(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z) * gnorm);
        // Once, after SI conversion: share processed values AND immutable quality with both chains.
        const auto phase_at_check = startup.GetPhase();
        const bool probe_time_outlier =
            phase_at_check == Startup::Phase::Running && !timestamp_recovery_deadline;
        const auto decision = imu_quality_gate.Process(*imu, probe_time_outlier);
        const bool waiting_for_imu = !std::isfinite(first_forwarded_imu_stamp.load());
        if (decision == zjloc::ImuQualityGate::Decision::Forward) {
            diagnostic.consecutive_drops = consecutive_imu_drops;
            consecutive_imu_drops = 0;
        } else {
            diagnostic.consecutive_drops = ++consecutive_imu_drops;
        }
        diagnostic.RecordQuality(imu->quality_);
        const auto diagnostic_fields = [&] { return format_imu_diagnostic(diagnostic, phase_at_check); };
        if (imu_trace.is_open())
        {
            imu_trace << std::setprecision(17) << imu->timestamp_ << ' '
                      << int(decision) << ' ' << imu->quality_.reasons << ' '
                      << std::chrono::duration<double>(received.time_since_epoch()).count() << '\n';
        }
        if (decision == zjloc::ImuQualityGate::Decision::Fault)
        {
            const bool recovering = timestamp_recovery_deadline.has_value();
            if (timestamp_recovery_deadline) clear_timestamp_recovery();
            const char* event = diagnostic.IsTimeFault() ? " [IMU_TIME_FAULT]" : " [IMU_QUALITY_FAULT]";
            if (waiting_for_imu)
            {
                LOG_EVERY_N(WARNING, 50) << "Restarting startup IMU stability window." << event
                                         << diagnostic_fields() << " action=RESET_STARTUP_WINDOW";
                imu_quality_gate = zjloc::ImuQualityGate(imu_quality_options);
                startup_imu.Reset();
                return;
            }
            LOG_FIRST_N(ERROR, 1) << "IMU quality/time fault; stopped both chains." << event
                                  << diagnostic_fields() << " action=FAULT"
                                  << " recovery_pending=" << (recovering ? "true" : "false");
            lio->Fail();
            return;
        }
        if (decision == zjloc::ImuQualityGate::Decision::Drop)
        {
            if (probe_time_outlier && (imu->quality_.reasons & zjloc::ImuQuality::TimeFault))
            {
                timestamp_recovery_deadline = received + timestamp_recovery_wait;
                timestamp_recovery_timer->reset();
                isolated_imu = diagnostic;
                LOG_EVERY_N(WARNING, 50) << "Discarded IMU time outlier; checking continuity of the next sample"
                                         << " [IMU_TIME_FAULT]" << diagnostic_fields()
                                         << " action=DROP recovery_wait_ms=" << recovery_wait_ms;
                return;
            }
            if (waiting_for_imu) startup_imu.Reset();
            LOG_EVERY_N(WARNING, 200) << "drop invalid/stale IMU [IMU_DROP]"
                                      << diagnostic_fields() << " action=DROP";
            return;
        }
        if (timestamp_recovery_deadline)
        {
            clear_timestamp_recovery();
            LOG_EVERY_N(WARNING, 50) << "IMU timestamp continuity recovered on the existing odometry origin"
                                     << " [IMU_TIME_RECOVERY]" << diagnostic_fields()
                                     << " action=RECOVERED outlier_type=" << isolated_imu.Type()
                                     << std::fixed << std::setprecision(9) << " outlier_stamp=" << isolated_imu.raw_stamp;
        }
        if (imu->quality_.degraded)
        {
            if (waiting_for_imu)
            {
                startup_imu.Reset();
                return;
            }
            LOG_EVERY_N(WARNING, 20) << "IMU degraded held_mask=" << int(imu->quality_.held_mask)
                                     << " saturation_mask=" << int(imu->quality_.saturation_mask)
                                     << " accumulated_s=" << imu->quality_.degraded_total_seconds;
        }
        if (waiting_for_imu && !startup_imu.Observe(stamp, received)) return;
        if (imu_odom_output)
        {
            imu_odom_output->OnImu(imu);
        }
        lio->pushData(imu);
        if (waiting_for_imu)
        {
            first_forwarded_imu_stamp.store(stamp);
            LOG(INFO) << "Startup IMU stream stable; waiting for static initialization and LiDAR correction";
        }
    };


    auto sensor_callback_group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions sensor_sub_options;
    sensor_sub_options.callback_group = sensor_callback_group;

    // 创建订阅者
    std::shared_ptr<void> subLaserCloud =
        (convert->lidar_type_ == zjloc::CloudConvert2::LidarType::AVIA)
            ? std::static_pointer_cast<void>(node->create_subscription<livox_ros_driver2::msg::CustomMsg>(laser_topic, 100, livox_pcl_cbk, sensor_sub_options))
            : std::static_pointer_cast<void>(node->create_subscription<sensor_msgs::msg::PointCloud2>(laser_topic, 100, standard_pcl_cbk, sensor_sub_options));

    std::shared_ptr<void> subAuxLaserCloud;
    auto aux_sensor_callback_group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions aux_sensor_sub_options;
    aux_sensor_sub_options.callback_group = aux_sensor_callback_group;
    if (!aux_laser_topic.empty()) {
        subAuxLaserCloud =
            (aux_convert->lidar_type_ == zjloc::CloudConvert2::LidarType::AVIA)
                ? std::static_pointer_cast<void>(node->create_subscription<livox_ros_driver2::msg::CustomMsg>(
                      aux_laser_topic, 100, aux_livox_pcl_cbk, aux_sensor_sub_options))
                : std::static_pointer_cast<void>(node->create_subscription<sensor_msgs::msg::PointCloud2>(
                      aux_laser_topic, 100, aux_standard_pcl_cbk, aux_sensor_sub_options));
    }

    // Do not let point-cloud processing monopolize the IMU callback executor.
    auto imu_callback_group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    timestamp_recovery_timer = node->create_wall_timer(timestamp_recovery_wait, [&] {
        if (timestamp_recovery_deadline && Startup::Clock::now() >= *timestamp_recovery_deadline)
        {
            expire_timestamp_recovery(std::nullopt);
        }
    }, imu_callback_group);
    timestamp_recovery_timer->cancel();
    rclcpp::SubscriptionOptions imu_sub_options;
    imu_sub_options.callback_group = imu_callback_group;
    size_t imu_qos_depth = 2000;
    std::string imu_qos_reliability = "reliable";
    if (yaml_cfg["common"])
    {
        const auto common = yaml_cfg["common"];
        if (common["imu_qos_depth"])
        {
            imu_qos_depth = common["imu_qos_depth"].as<size_t>();
        }
        if (common["imu_qos_reliability"])
        {
            imu_qos_reliability = common["imu_qos_reliability"].as<std::string>();
        }
    }
    if (imu_qos_depth < 1)
    {
        throw std::runtime_error("common.imu_qos_depth must be >= 1");
    }
    rclcpp::QoS imu_qos{rclcpp::KeepLast{imu_qos_depth}};
    if (imu_qos_reliability == "best_effort")
    {
        imu_qos.best_effort();
    }
    else if (imu_qos_reliability == "reliable")
    {
        imu_qos.reliable();
    }
    else
    {
        throw std::runtime_error("common.imu_qos_reliability must be 'reliable' or 'best_effort'");
    }
    auto sub_imu_ori = node->create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, imu_qos, imuHandler, imu_sub_options);

    const size_t executor_threads = std::max<size_t>(2, std::min<size_t>(4, std::thread::hardware_concurrency()));
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), executor_threads);
    executor.add_node(node);
    rclcpp::executors::SingleThreadedExecutor imu_executor;
    imu_executor.add_callback_group(imu_callback_group,node->get_node_base_interface());
    // Cancel the main executor only from a callback it is already spinning.
    // Keep the context alive until the output worker has reported a fault.
    const auto startup_timer = node->create_wall_timer(std::chrono::milliseconds(20), [&] {
        if (startup.Expire(Startup::Clock::now()))
        {
            LOG(ERROR) << "Adaptive-LIO startup timed out waiting for "
                       << (std::isfinite(first_forwarded_imu_stamp.load()) ?
                           "static IMU initialization and the first fresh LiDAR-corrected odometry" :
                           "a stable IMU stream");
            stop_estimators();
        }
        if (startup.Failed()) executor.cancel();
    });

    imu_odom_output->Start();
    scan_publish_worker = std::thread(scan_publish_run);
    if (scantext_enabled) scantext_worker = std::thread(scantext_run);
    std::thread measurement_process([&] {
        try { lio->run(); }
        catch(const std::exception& e) { LOG(ERROR)<<"LIO worker failed: "<<e.what(); lio->Fail(); }
    });
    std::thread imu_spin([&]{
        try { imu_executor.spin(); }
        catch(const std::exception& e){LOG(ERROR)<<"IMU executor failed: "<<e.what();trigger_fault("imu_executor");}
    });
    executor.spin();
    startup_timer->cancel();

    // Stop the estimators before draining publication workers. The IMU
    // executor wakes on context shutdown even if it started spinning late.
    if (startup.Failed()) stop_estimators();
    lio->RequestStop();
    if (measurement_process.joinable()) measurement_process.join();
    imu_odom_output->Stop();

    // Cleanup Scantext thread
    {
        std::lock_guard<std::mutex> lock(scantext_queue_mutex);
        stop_scantext_thread = true;
    }
    scantext_queue_cv.notify_all();
    if (scantext_worker.joinable())
        scantext_worker.join();

    {
        std::lock_guard<std::mutex> lock(scan_publish_queue_mutex);
        stop_scan_publish_thread = true;
    }
    scan_publish_queue_cv.notify_all();
    if (scan_publish_worker.joinable())
        scan_publish_worker.join();

    if (rclcpp::ok())
    {
        rclcpp::shutdown();
    }
    imu_spin.join();

    zjloc::common::Timer::PrintAll();
    zjloc::common::Timer::DumpIntoFile(DEBUG_FILE_DIR("log_time.txt"));

    std::cout << ANSI_COLOR_GREEN_BOLD << " out done. " << ANSI_COLOR_RESET << std::endl;

    // Release estimator and ROS owners deterministically while local node/context
    // bookkeeping is still alive. All producers/consumers have already joined above.
    if (imu_trace.is_open())
    {
        imu_trace.flush();
    }
    if (posterior_trajectory.is_open())
    {
        posterior_trajectory.flush();
    }
    lio->SetStateCallback({});
    lio->SetFaultCallback({});
    imu_odom_output->SetFaultCallback({});
    imu_odom_output->SetFirstPublishGuard({});
    imu_odom_output.reset();
    tf_broadcaster.reset();
    scantext_mapping.reset();
    lio.reset();
    convert.reset();
    LOG(INFO)<<"All estimator and ROS owners released";
    if (startup.GetPhase() == Startup::Phase::StartupFault) return Startup::kRetryStartupExitCode;
    return startup.Failed() ? 1 : 0;
}
