//
// Created by xiang on 2021/11/11.
//

#include "static_imu_init.h"
#include "common/math_utils.h"

#include <cmath>
#include <stdexcept>
#include <glog/logging.h>

namespace zjloc
{
    StaticIMUInit::StaticIMUInit(Options options) : options_(options)
    {
        const auto nonnegative = [](double value) { return std::isfinite(value) && value >= 0.0; };
        if (!nonnegative(options_.init_time_seconds_) || options_.init_time_seconds_ == 0.0 ||
            options_.init_imu_queue_max_size_ < 10 ||
            !nonnegative(options_.max_static_gyro_var) || !nonnegative(options_.max_static_acce_var) ||
            !nonnegative(options_.max_static_gyro_mean) || !nonnegative(options_.max_static_acce_norm_err) ||
            !nonnegative(options_.gravity_norm_) || options_.gravity_norm_ == 0.0)
        {
            throw std::invalid_argument("imu_init requires positive duration and gravity, nonnegative finite thresholds, and max_samples >= 10");
        }
    }

    bool StaticIMUInit::AddIMU(const IMU &imu)
    {
        if (init_success_)
        {
            return true;
        }

        if (options_.use_speed_for_static_checking_ && !is_static_)
        {
            LOG(WARNING) << "等待车辆静止";
            init_imu_deque_.clear();
            return false;
        }

        // 记入初始化队列
        init_imu_deque_.push_back(imu);

        // 滑动窗口保留最近 init_time_seconds_ 的数据，避免启动初期运动数据长期污染静止检测
        while (init_imu_deque_.size() > 2 &&
               imu.timestamp_ - init_imu_deque_[1].timestamp_ > options_.init_time_seconds_)
        {
            init_imu_deque_.pop_front();
        }
        // 维持初始化队列最大长度
        while (init_imu_deque_.size() > static_cast<size_t>(options_.init_imu_queue_max_size_))
        {
            init_imu_deque_.pop_front();
            if (imu.timestamp_ - init_imu_deque_.front().timestamp_ < options_.init_time_seconds_)
            {
                throw std::runtime_error("imu_init.max_samples cannot cover init_time_seconds at the observed IMU rate");
            }
        }

        const double window_span = init_imu_deque_.back().timestamp_ - init_imu_deque_.front().timestamp_;
        if (window_span >= options_.init_time_seconds_)
        {
            // 尝试初始化逻辑
            if (TryInit())
            {
                return true;
            }
        }

        return false;
    }

    bool StaticIMUInit::TryInit()
    {
        if (init_imu_deque_.size() < 10)
        {
            return false;
        }

        // 计算均值和方差
        Vec3d mean_gyro, mean_acce;
        math::ComputeMeanAndCovDiag(init_imu_deque_, mean_gyro, cov_gyro_, [](const IMU &imu)
                                    { return imu.gyro_; });
        math::ComputeMeanAndCovDiag(init_imu_deque_, mean_acce, cov_acce_, [](const IMU &imu)
                                    { return imu.acce_; });

        const double acc_norm = mean_acce.norm();
        if (!mean_gyro.allFinite() || !mean_acce.allFinite() || !std::isfinite(acc_norm) || acc_norm < 1e-3)
        {
            LOG_EVERY_N(WARNING, 50) << "IMU初始化等待中：加速度或陀螺均值异常";
            return false;
        }

        // 检查是否存在明显角速度或线加速度（防止缓慢运动时误通过静止初始化）
        if (mean_gyro.norm() > options_.max_static_gyro_mean)
        {
            LOG_EVERY_N(WARNING, 50) << "IMU初始化等待静止：陀螺均值过大 " << mean_gyro.norm()
                                     << " > " << options_.max_static_gyro_mean;
            return false;
        }
        if (std::abs(acc_norm - options_.gravity_norm_) > options_.max_static_acce_norm_err)
        {
            LOG_EVERY_N(WARNING, 50) << "IMU初始化等待静止：加计模长偏离重力 " << acc_norm
                                     << " vs " << options_.gravity_norm_;
            return false;
        }

        // 检查IMU噪声
        if (cov_gyro_.norm() > options_.max_static_gyro_var)
        {
            LOG_EVERY_N(WARNING, 50) << "陀螺仪测量噪声太大 " << cov_gyro_.norm()
                                     << " > " << options_.max_static_gyro_var;
            return false;
        }

        if (cov_acce_.norm() > options_.max_static_acce_var)
        {
            LOG_EVERY_N(WARNING, 50) << "加计测量噪声太大 " << cov_acce_.norm()
                                     << " > " << options_.max_static_acce_var;
            return false;
        }

        // 重力对齐世界系：求最小倾角旋转 init_R_（零偏航）将机体系比力方向对齐至世界系 +Z，
        // 从而世界系重力严格为 (0, 0, -gravity_norm_)，避免倾角安装或坡面启动导致 odom Z 轴倾斜。
        const Vec3d acc_dir = mean_acce / acc_norm;
        const Vec3d world_up(0.0, 0.0, 1.0);
        Eigen::Quaterniond q_wi;
        if (acc_dir.z() < -0.999999)
        {
            q_wi = Eigen::Quaterniond(Eigen::AngleAxisd(M_PI, Vec3d::UnitX()));
        }
        else
        {
            q_wi = Eigen::Quaterniond::FromTwoVectors(acc_dir, world_up);
        }
        q_wi.normalize();
        init_R_ = SO3(q_wi);
        gravity_ = Vec3d(0.0, 0.0, -options_.gravity_norm_);

        // 静止条件：init_R_ * (mean_acce - init_ba_) + gravity_ = 0
        // => init_ba_ = mean_acce + init_R_.inverse() * gravity_
        const Vec3d gravity_in_body = init_R_.inverse() * gravity_;
        math::ComputeMeanAndCovDiag(init_imu_deque_, init_ba_, cov_acce_,
                                    [&gravity_in_body](const IMU &imu)
                                    { return imu.acce_ + gravity_in_body; });

        init_bg_ = mean_gyro;
        mean_acc_ = mean_acce;

        LOG(INFO) << "IMU 初始化成功（重力已对齐），窗口= "
                  << (init_imu_deque_.back().timestamp_ - init_imu_deque_.front().timestamp_)
                  << "s, bg = " << init_bg_.transpose()
                  << ", ba = " << init_ba_.transpose();
        LOG(INFO) << "gyro sq = " << cov_gyro_.transpose()
                  << ", acce sq = " << cov_acce_.transpose()
                  << ", grav = " << gravity_.transpose()
                  << ", init_q(w,x,y,z) = " << q_wi.w() << " " << q_wi.x() << " " << q_wi.y() << " " << q_wi.z();
        init_success_ = true;
        return true;
    }

} // namespace zjloc
