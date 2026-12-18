#include "cloud_convert2.h"

#include <glog/logging.h>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <stdexcept>
// #include <execution>

namespace zjloc
{

    void CloudConvert2::Process(
        const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg,
        std::vector<std::vector<point3D>> &pcl_out,
        std::vector<double> &v_t,
        bool is_aux_lidar )
    {
        reset();
        if (is_aux_lidar)
        {
            AuxAviaHandler(msg);
        }
        else
        {
            AviaHandler(msg);
        }
        pcl_out = std::move(v_cloud);
        v_t = std::move(v_timestamp);
    }

    void CloudConvert2::Process(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg,
                                std::vector<std::vector<point3D>> &pcl_out,
                                std::vector<double> &v_t)
    {
        reset();

        switch (lidar_type_)
        {
        case LidarType::OUST64:
            Oust64Handler(msg);
            break;

        case LidarType::VELO32:
            VelodyneHandler(msg);
            break;

        case LidarType::ROBOSENSE16:
            RobosenseHandler(msg);
            break;

        case LidarType::PANDAR:
            PandarHandler(msg);
            break;

        default:
            LOG(ERROR) << "Error LiDAR Type: " << int(lidar_type_);
            break;
        }
        pcl_out = std::move(v_cloud);
        v_t = std::move(v_timestamp);
    }

    void CloudConvert2::AviaHandler(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg)
    {
        const int plsize = std::min<int>(msg->point_num, msg->points.size());
        if (plsize <= 0 || sweep_cut_num <= 0)
        {
            return;
        }

        static double tm_scale = 1e9;

        double headertime = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        timespan_ = msg->points[plsize - 1].offset_time / tm_scale;
        if (timespan_ <= 0.0)
        {
            return;
        }

        if (sweep_cut_num == 1)
        {
            v_cloud[0].reserve(1 + (plsize - 1) / point_filter_num_);
        }

        delta_time = timespan_ / sweep_cut_num;
        // 每一个小片段结束时的相对时间
        v_timestamp.resize(sweep_cut_num);
        for (int i = 0; i < sweep_cut_num; i++)
            v_timestamp[i] = /*msg->header.stamp.toSec() +*/ (i + 1) * delta_time; //  delta time

        for (int i = 0; i < plsize; i++)
        {
            const auto &pt = msg->points[i];
            if (!(std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z)))
                continue;

            const double relative_time = pt.offset_time / tm_scale;
            if (relative_time > timespan_)
            {
                std::cout << "------" << __FUNCTION__ << ", " << __LINE__ << ", error timespan:" << timespan_ << " < " << pt.offset_time << std::endl;
                continue;
            }
            if (i % point_filter_num_ != 0)
                continue;

            const double range = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
            if (range > 250 * 250 || range < blind * blind)
                continue;

            if ((pt.tag & 0x30) == 0x10 || (pt.tag & 0x30) == 0x00)
            {
                const int id = std::clamp(static_cast<int>(relative_time / delta_time), 0, sweep_cut_num - 1);
                auto &point = v_cloud[id].emplace_back();
                point.raw_point = Eigen::Vector3d(pt.x, pt.y, pt.z);
                point.point = point.raw_point;
                point.relative_time = relative_time;
                point.intensity = pt.reflectivity;
                point.timestamp = headertime + relative_time;
                point.alpha_time = relative_time / delta_time - id;
                point.timespan = delta_time;
                point.ring = pt.line;
            }
        }
    }

    void CloudConvert2::AuxAviaHandler(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg)
    {
        const int plsize = std::min<int>(msg->point_num, msg->points.size());
        if (plsize <= 0)
        {
            return;
        }

        static double tm_scale = 1e9;

        double headertime = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        timespan_ = msg->points[plsize - 1].offset_time / tm_scale;
        if (timespan_ <= 0.0)
        {
            return;
        }

        v_cloud[0].reserve(1 + (plsize - 1) / point_filter_num_);
        v_timestamp.resize(1);
        v_timestamp[0] = timespan_;

        for (int i = 0; i < plsize; i++)
        {
            const auto &pt = msg->points[i];

            if (i % point_filter_num_ != 0)
                continue;
            if (!(std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z)))
                continue;

            double range = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
            if (range > 250 * 250 || range < blind * blind)
                continue;

            if ((pt.tag & 0x30) == 0x10 || (pt.tag & 0x30) == 0x00)
            {
                auto &point = v_cloud[0].emplace_back();
                point.raw_point = Eigen::Vector3d(pt.x, pt.y, pt.z);
                point.point = point.raw_point;
                point.intensity = pt.reflectivity;
                point.ring = pt.line;
                point.relative_time = pt.offset_time / tm_scale;
                point.timestamp = headertime + point.relative_time;
                point.timespan = timespan_;
                point.alpha_time = point.relative_time / timespan_;
            }
        }
    }

    void CloudConvert2::Oust64Handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
    {
        pcl::PointCloud<ouster_ros::Point> pl_orig;
        pcl::fromROSMsg(*msg, pl_orig);
        int plsize = pl_orig.size();

        static double tm_scale = 1e9;

        double headertime = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        timespan_ = pl_orig.points.back().t / tm_scale;
        delta_time = timespan_ / sweep_cut_num;

        v_timestamp.resize(sweep_cut_num);
        for (int i = 0; i < sweep_cut_num; i++)
            v_timestamp[i] = /*msg->header.stamp.toSec() +*/ (i + 1) * delta_time; //  delta time

        // std::cout << "span:" << timespan_ << ",0: " << pl_orig.points[0].t / tm_scale
        //           << " , 100: " << pl_orig.points[100].t / tm_scale
        //           << std::endl;

        for (int i = 0; i < pl_orig.points.size(); i++)
        {
            if (!(std::isfinite(pl_orig.points[i].x) &&
                  std::isfinite(pl_orig.points[i].y) &&
                  std::isfinite(pl_orig.points[i].z)))
                continue;

            if (i % point_filter_num_ != 0)
                continue;

            double range = pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y +
                           pl_orig.points[i].z * pl_orig.points[i].z;
            if (range > 150 * 150 || range < blind * blind)
                continue;

            point3D point_temp;
            point_temp.raw_point = Eigen::Vector3d(pl_orig.points[i].x, pl_orig.points[i].y, pl_orig.points[i].z);
            point_temp.point = point_temp.raw_point;
            point_temp.relative_time = pl_orig.points[i].t / tm_scale; // seconds after conversion by tm_scale
            point_temp.intensity = pl_orig.points[i].intensity;

            point_temp.timestamp = headertime + point_temp.relative_time;

            int id = (pl_orig.points[i].t / tm_scale) / delta_time; //  get id
            if (id < 0 || id >= sweep_cut_num)
            {
                // std::cout << "ERROR, id = " << id << std::endl;
                id = id - 1;
            }

            point_temp.alpha_time = point_temp.relative_time / delta_time - id;
            point_temp.timespan = delta_time;
            point_temp.ring = pl_orig.points[i].ring;

            v_cloud[id].push_back(point_temp);
            // cloud_out_.push_back(point_temp);
        }
    }

    void CloudConvert2::RobosenseHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
    {
        pcl::PointCloud<robosense_ros::Point> pl_orig;
        pcl::fromROSMsg(*msg, pl_orig);
        int plsize = pl_orig.size();

        double headertime = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        //  FIXME:  时间戳大于0.1
        auto time_list_robosense = [&](robosense_ros::Point &point_1, robosense_ros::Point &point_2)
        {
            return (point_1.timestamp < point_2.timestamp);
        };
        sort(pl_orig.points.begin(), pl_orig.points.end(), time_list_robosense);
        while (pl_orig.points[plsize - 1].timestamp - pl_orig.points[0].timestamp >= 0.1)
        {
            plsize--;
            pl_orig.points.pop_back();
        }

        timespan_ = pl_orig.points.back().timestamp - pl_orig.points[0].timestamp;
        delta_time = timespan_ / sweep_cut_num;

        v_timestamp.resize(sweep_cut_num);
        for (int i = 0; i < sweep_cut_num; i++)
            v_timestamp[i] = /*msg->header.stamp.toSec() +*/ (i + 1) * delta_time; //  delta time

        // std::cout << timespan_ << std::endl;

        // std::cout << pl_orig.points[1].timestamp - pl_orig.points[0].timestamp << ", "
        //           << msg->header.stamp.toSec() - pl_orig.points[0].timestamp << ", "
        //           << msg->header.stamp.toSec() - pl_orig.points.back().timestamp << std::endl;

        for (int i = 0; i < pl_orig.points.size(); i++)
        {
            // if (i % point_filter_num_ != 0)
            //     continue;
            if (!(std::isfinite(pl_orig.points[i].x) &&
                  std::isfinite(pl_orig.points[i].y) &&
                  std::isfinite(pl_orig.points[i].z)))
                continue;

            double range = pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y +
                           pl_orig.points[i].z * pl_orig.points[i].z;
            if (range > 150 * 150 || range < blind * blind)
                continue;

            point3D point_temp;
            point_temp.raw_point = Eigen::Vector3d(pl_orig.points[i].x, pl_orig.points[i].y, pl_orig.points[i].z);
            point_temp.point = point_temp.raw_point;
            point_temp.relative_time = pl_orig.points[i].timestamp - pl_orig.points[0].timestamp; // curvature unit: s
            point_temp.intensity = pl_orig.points[i].intensity;

            point_temp.timestamp = pl_orig.points[i].timestamp;

            int id = point_temp.relative_time / delta_time; //  get id
            if (id < 0 || id >= sweep_cut_num)
            {
                // std::cout << "ERROR, id = " << id << std::endl;
                id = id - 1;
            }

            point_temp.alpha_time = point_temp.relative_time / delta_time - id;
            point_temp.timespan = delta_time;
            point_temp.ring = pl_orig.points[i].ring;
            if (point_temp.alpha_time > 1 || point_temp.alpha_time < 0)
                std::cout << point_temp.alpha_time << ", this may error." << std::endl;

            v_cloud[id].push_back(point_temp);
        }
    }

    void CloudConvert2::VelodyneHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
    {
        pcl::PointCloud<velodyne_ros::Point> pl_orig;
        pcl::fromROSMsg(*msg, pl_orig);
        int plsize = pl_orig.points.size();
        if (plsize <= 0 || sweep_cut_num <= 0)
        {
            return;
        }

        double headertime = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;

        static double tm_scale = 1; //   1e6 - nclt  or 1

        //  FIXME:  nclt 及kaist时间戳大于0.1
        auto time_list_velodyne = [&](velodyne_ros::Point &point_1, velodyne_ros::Point &point_2)
        {
            return (point_1.time < point_2.time);
        };
        sort(pl_orig.points.begin(), pl_orig.points.end(), time_list_velodyne);
        while (plsize > 0 && pl_orig.points[plsize - 1].time / tm_scale >= 0.1)
        {
            plsize--;
            pl_orig.points.pop_back();
        }
        if (plsize <= 0)
        {
            return;
        }
        timespan_ = pl_orig.points.back().time / tm_scale;
        if (timespan_ <= 0.0)
        {
            return;
        }
        delta_time = timespan_ / sweep_cut_num;

        v_timestamp.resize(sweep_cut_num);
        for (int i = 0; i < sweep_cut_num; i++)
            v_timestamp[i] = /*msg->header.stamp.toSec() +*/ (i + 1) * delta_time; //  delta time

        // std::cout << "span:" << timespan_ << ",0: " << pl_orig.points[0].time / tm_scale
        //           << " , 300: " << pl_orig.points[300].time / tm_scale
        //           << ", 1300: " << pl_orig.points[1300].time / tm_scale << std::endl;

        for (int i = 0; i < plsize; i++)
        {
            if (!(std::isfinite(pl_orig.points[i].x) &&
                  std::isfinite(pl_orig.points[i].y) &&
                  std::isfinite(pl_orig.points[i].z)))
                continue;

            if (i % point_filter_num_ != 0)
                continue;

            double range = pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y +
                           pl_orig.points[i].z * pl_orig.points[i].z;
            if (range > 150 * 150 || range < blind * blind)
                continue;

            point3D point_temp;
            point_temp.raw_point = Eigen::Vector3d(pl_orig.points[i].x, pl_orig.points[i].y, pl_orig.points[i].z);
            point_temp.point = point_temp.raw_point;
            point_temp.relative_time = pl_orig.points[i].time / tm_scale; // curvature unit: s
            point_temp.intensity = pl_orig.points[i].intensity;

            point_temp.timestamp = headertime + point_temp.relative_time;

            int id = point_temp.relative_time / delta_time; //  get id
            if (id < 0 || id >= sweep_cut_num)
            {
                // std::cout << "ERROR, id = " << id << std::endl;
                id = id - 1;
            }

            point_temp.alpha_time = point_temp.relative_time / delta_time - id;
            point_temp.timespan = delta_time;
            point_temp.ring = pl_orig.points[i].ring;

            v_cloud[id].push_back(point_temp);
        }
    }

    void CloudConvert2::PandarHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
    {
        pcl::PointCloud<pandar_ros::Point> pl_orig;
        pcl::fromROSMsg(*msg, pl_orig);
        int plsize = pl_orig.points.size();

        double headertime = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;

        static double tm_scale = 1; //   1e6

        auto time_list_pandar = [&](pandar_ros::Point &point_1, pandar_ros::Point &point_2)
        {
            return (point_1.timestamp < point_2.timestamp);
        };
        sort(pl_orig.points.begin(), pl_orig.points.end(), time_list_pandar);
        while (pl_orig.points[plsize - 1].timestamp - pl_orig.points[0].timestamp >= 0.1)
        {
            plsize--;
            pl_orig.points.pop_back();
        }
        timespan_ = pl_orig.points.back().timestamp - pl_orig.points[0].timestamp;
        delta_time = timespan_ / sweep_cut_num;

        v_timestamp.resize(sweep_cut_num);
        for (int i = 0; i < sweep_cut_num; i++)
            v_timestamp[i] = /*msg->header.stamp.toSec() +*/ (i + 1) * delta_time; //  delta time

        // std::cout << "span:" << timespan_ << ",0: " << pl_orig.points[1].timestamp - pl_orig.points[0].timestamp
        //           << " , 100: " << pl_orig.points[100].timestamp - pl_orig.points[0].timestamp
        //           << msg->header.stamp.toSec() - pl_orig.points[0].timestamp << ", "
        //           << msg->header.stamp.toSec() - pl_orig.points.back().timestamp << std::endl;

        for (int i = 0; i < plsize; i++)
        {
            if (!(std::isfinite(pl_orig.points[i].x) &&
                  std::isfinite(pl_orig.points[i].y) &&
                  std::isfinite(pl_orig.points[i].z)))
                continue;

            if (i % point_filter_num_ != 0)
                continue;

            double range = pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y +
                           pl_orig.points[i].z * pl_orig.points[i].z;
            if (range > 150 * 150 || range < blind * blind)
                continue;

            point3D point_temp;
            point_temp.raw_point = Eigen::Vector3d(pl_orig.points[i].x, pl_orig.points[i].y, pl_orig.points[i].z);
            point_temp.point = point_temp.raw_point;
            point_temp.relative_time = pl_orig.points[i].timestamp - pl_orig.points[0].timestamp;
            point_temp.intensity = pl_orig.points[i].intensity;

            point_temp.timestamp = headertime + point_temp.relative_time;

            int id = point_temp.relative_time / delta_time; //  get id
            if (id < 0 || id >= sweep_cut_num)
            {
                // std::cout << "ERROR, id = " << id << std::endl;
                id = id - 1;
            }

            point_temp.alpha_time = point_temp.relative_time / delta_time - id;
            point_temp.timespan = delta_time;
            point_temp.ring = pl_orig.points[i].ring;

            v_cloud[id].push_back(point_temp);
        }
    }

    void CloudConvert2::reset()
    {
        if (sweep_cut_num <= 0)
        {
            sweep_cut_num = 1;
        }

        if (v_cloud.size() != static_cast<size_t>(sweep_cut_num))
        {
            v_cloud.clear();
            v_cloud.resize(sweep_cut_num);
        }
        else
        {
            for (auto &cloud : v_cloud)
            {
                cloud.clear(); // keep capacity to avoid per-frame reallocation
            }
        }
        v_timestamp.clear();
    }

    void CloudConvert2::LoadFromYAML(const std::string &yaml_file)
    {
        auto yaml = YAML::LoadFile(yaml_file);
        int lidar_type = yaml["preprocess"]["lidar_type"].as<int>();

        const int point_filter_num = yaml["preprocess"]["point_filter_num"].as<int>();
        if (point_filter_num <= 0)
        {
            throw std::runtime_error("preprocess.point_filter_num must be positive");
        }
        point_filter_num_ = point_filter_num;
        sweep_cut_num = yaml["preprocess"]["sweep_cut_num"].as<int>();
        blind = yaml["preprocess"]["blind"].as<double>();
        if(yaml["preprocess"]["degenerate_window_num"])
            throw std::runtime_error("Retired preprocess.degenerate_window_num; geometry diagnostic is frame-local");


        if (lidar_type == 1)
        {
            lidar_type_ = LidarType::AVIA;
            LOG(INFO) << "Using AVIA Lidar";
        }
        else if (lidar_type == 2)
        {
            lidar_type_ = LidarType::VELO32;
            LOG(INFO) << "Using Velodyne 32 Lidar";
        }
        else if (lidar_type == 3)
        {
            lidar_type_ = LidarType::OUST64;
            LOG(INFO) << "Using OUST 64 Lidar";
        }
        else if (lidar_type == 4)
        {
            lidar_type_ = LidarType::ROBOSENSE16;
            LOG(INFO) << "Using Robosense 16 LIdar";
        }
        else if (lidar_type == 5)
        {
            lidar_type_ = LidarType::PANDAR;
            LOG(INFO) << "Using Pandar LIdar";
        }
        else
        {
            LOG(WARNING) << "unknown lidar_type";
        }
    }

} // namespace zjloc
