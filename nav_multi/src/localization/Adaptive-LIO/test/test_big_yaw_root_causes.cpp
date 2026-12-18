#include "algo/cloud_filter.h"
#include "algo/imu_odom_predictor.h"
#include "algo/lidar_geometry_quality.h"
#include "algo/point_time.h"
#include "lio/lidarFactor.h"
#include "lio/lidarodom.h"

#include <ceres/ceres.h>
#include <ceres/manifold.h>
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>

namespace zjloc {

namespace {

void Require(bool ok, const char* msg) {
    if (!ok) {
        throw std::runtime_error(msg);
    }
}

void TestOffAxisBigYawMidpointIntegration() {
    // Sentry MID360 mounted at r = 0.185m off big-yaw axis, spinning at 10 rad/s for 1.0s at 200Hz.
    const double r = 0.185;
    const double omega = 10.0;
    const double g = 9.81;
    const double dt = 0.005;
    const int steps = 400;  // 2.0s: legacy Euler DC drift ~ 0.5*omega^2*r*dt*T = 0.0925m

    auto true_p = [&](double t) { return Vec3d(r * std::cos(omega * t), r * std::sin(omega * t), 0.0); };
    auto true_v = [&](double t) { return Vec3d(-omega * r * std::sin(omega * t), omega * r * std::cos(omega * t), 0.0); };
    auto true_R = [&](double t) { return SO3::exp(Vec3d(0.0, 0.0, omega * t)); };
    auto imu_sample = [&](double t) {
        // Centripetal acceleration in body frame is (-omega^2 * r, 0, 0); gravity reaction is (0, 0, g).
        return IMU(t, Vec3d(0.0, 0.0, omega), Vec3d(-omega * omega * r, 0.0, g));
    };

    ESKFD midpoint_filter, euler_filter;
    auto init = midpoint_filter.ExportSnapshot();
    init.nav.timestamp_ = 0.0;
    init.nav.p_ = true_p(0.0);
    init.nav.v_ = true_v(0.0);
    init.nav.R_ = true_R(0.0);
    init.gravity = Vec3d(0.0, 0.0, -g);
    Require(midpoint_filter.RestoreSnapshot(init), "restore midpoint");
    Require(euler_filter.RestoreSnapshot(init), "restore euler");

    IMU prev = imu_sample(0.0);
    for (int i = 1; i <= steps; ++i) {
        const IMU curr = imu_sample(i * dt);
        Require(PropagateInterval(midpoint_filter, prev, curr, curr.timestamp_), "midpoint step");
        Require(euler_filter.Predict(curr), "legacy euler step");
        prev = curr;
    }

    const double t_end = steps * dt;
    const double euler_p_err = (euler_filter.GetNominalState().p_ - true_p(t_end)).norm();
    const double euler_v_err = (euler_filter.GetNominalState().v_ - true_v(t_end)).norm();
    const double mid_p_err = (midpoint_filter.GetNominalState().p_ - true_p(t_end)).norm();
    const double mid_v_err = (midpoint_filter.GetNominalState().v_ - true_v(t_end)).norm();
    const double mid_r_err = (midpoint_filter.GetNominalState().R_.inverse() * true_R(t_end)).log().norm();

    Require(euler_p_err > 0.08, "expected legacy Euler off-axis centripetal drift");
    Require(mid_p_err < 0.002 && mid_v_err < 0.005 && mid_r_err < 1e-12 && euler_p_err > 50.0 * mid_p_err,
            "midpoint integration failed off-axis big-yaw accuracy bound");

    // Verify finite-difference exactness of PredictInterval error-state transition Jacobian F.
    ESKFD base;
    auto s0 = base.ExportSnapshot();
    s0.nav.timestamp_ = 1.0;
    s0.nav.R_ = SO3::exp(Vec3d(0.2, -0.3, 0.7));
    s0.nav.p_ = Vec3d(1.0, -2.0, 0.5);
    s0.nav.v_ = Vec3d(0.4, 1.2, -0.3);
    s0.nav.bg_ = Vec3d(0.01, -0.02, 0.03);
    s0.nav.ba_ = Vec3d(-0.05, 0.04, 0.02);
    s0.gravity = Vec3d(0.0, 0.0, -9.81);
    s0.covariance = Mat18d::Identity() * 1e-4;
    s0.process_noise.setZero();  // Isolate F * P * F^T propagation.
    const IMU a(1.0, Vec3d(0.3, -0.5, 9.5), Vec3d(-16.0, 1.5, 9.8));
    const IMU b(1.005, Vec3d(0.5, -0.2, 10.5), Vec3d(-19.0, -1.2, 10.2));
    Require(base.RestoreSnapshot(s0) && base.PredictInterval(a, b), "jacobian nominal predict");
    const auto nominal = base.ExportSnapshot();

    auto state_diff = [](const ESKFD::Snapshot& x_plus, const ESKFD::Snapshot& x_minus) {
        Vec18d d = Vec18d::Zero();
        d.segment<3>(0) = x_plus.nav.p_ - x_minus.nav.p_;
        d.segment<3>(3) = x_plus.nav.v_ - x_minus.nav.v_;
        d.segment<3>(6) = (x_minus.nav.R_.inverse() * x_plus.nav.R_).log();
        d.segment<3>(9) = x_plus.nav.bg_ - x_minus.nav.bg_;
        d.segment<3>(12) = x_plus.nav.ba_ - x_minus.nav.ba_;
        d.segment<3>(15) = x_plus.gravity - x_minus.gravity;
        return d;
    };

    const double eps = 1e-6;
    Mat18d F_num = Mat18d::Zero();
    for (int col = 0; col < 18; ++col) {
        auto sp = s0, sm = s0;
        Vec3d d = Vec3d::Zero();
        d[col % 3] = eps;
        if (col < 3) { sp.nav.p_ += d; sm.nav.p_ -= d; }
        else if (col < 6) { sp.nav.v_ += d; sm.nav.v_ -= d; }
        else if (col < 9) { sp.nav.R_ = s0.nav.R_ * SO3::exp(d); sm.nav.R_ = s0.nav.R_ * SO3::exp(-d); }
        else if (col < 12) { sp.nav.bg_ += d; sm.nav.bg_ -= d; }
        else if (col < 15) { sp.nav.ba_ += d; sm.nav.ba_ -= d; }
        else { sp.gravity += d; sm.gravity -= d; }
        ESKFD fp, fm;
        Require(fp.RestoreSnapshot(sp) && fp.PredictInterval(a, b), "fd plus");
        Require(fm.RestoreSnapshot(sm) && fm.PredictInterval(a, b), "fd minus");
        F_num.col(col) = state_diff(fp.ExportSnapshot(), fm.ExportSnapshot()) / (2.0 * eps);
    }
    const Mat18d expected_cov = F_num * s0.covariance * F_num.transpose();
    const double cov_err = (nominal.covariance - expected_cov).norm();
    Require(cov_err < 1e-8, "PredictInterval Jacobian F mismatch vs finite difference");

    // Verify off-grid inner/outer replay equivalence under high-rate circular motion.
    ImuOdomPredictor timely(2.0, 2.0), late(2.0, 2.0);
    LioStateUpdate u0{init, 1, 0.0, Vec3d::Constant(1e-5)};
    timely.Submit(u0);
    late.Submit(u0);
    auto u_mid = u0;
    u_mid.sequence = 2;
    u_mid.state.nav.timestamp_ = 0.202;
    u_mid.last_accepted_lidar_stamp = 0.202;
    u_mid.state.nav.p_ = true_p(0.202);
    u_mid.state.nav.v_ = true_v(0.202);
    u_mid.state.nav.R_ = true_R(0.202);
    for (int i = 0; i <= 100; ++i) {
        const IMU s = imu_sample(i * dt);
        if (i == 41) timely.Submit(u_mid);
        if (i == 80) late.Submit(u_mid);
        timely.Append(s);
        late.Append(s);
        timely.Advance();
        late.Advance();
    }
    Require((timely.Snapshot().nav.p_ - late.Snapshot().nav.p_).norm() < 1e-12, "high-rate replay p mismatch");
    Require((timely.Snapshot().covariance - late.Snapshot().covariance).norm() < 1e-12, "high-rate replay P mismatch");

    std::cout << "PASS off-axis big-yaw midpoint: euler_err=(" << euler_p_err << "m," << euler_v_err
              << "m/s) -> midpoint_err=(" << mid_p_err << "m," << mid_v_err
              << "m/s), F_cov_fd_err=" << cov_err << '\n';
}

void TestCalibratedKalmanGain() {
    ESKFD old_r_filter, new_r_filter;
    ESKFD::Options opt;
    old_r_filter.SetInitialConditions(opt, Vec3d::Zero(), Vec3d::Zero());
    new_r_filter.SetInitialConditions(opt, Vec3d::Zero(), Vec3d::Zero());
    old_r_filter.SetInitialTime(0.0);
    new_r_filter.SetInitialTime(0.0);
    IMU prev(0.0, Vec3d::Zero(), Vec3d(0.0, 0.0, 9.8));
    for (int i = 1; i <= 20; ++i) {
        IMU curr(i * 0.005, Vec3d::Zero(), Vec3d(0.0, 0.0, 9.8));
        Require(PropagateInterval(old_r_filter, prev, curr, curr.timestamp_), "old gain predict");
        Require(PropagateInterval(new_r_filter, prev, curr, curr.timestamp_), "new gain predict");
        prev = curr;
    }
    const double dtheta = 0.035;  // ~2 degrees
    const SE3 obs(SO3::exp(Vec3d(0.0, 0.0, dtheta)), Vec3d(0.05, 0.0, 0.0));
    Mat6d R_old = Mat6d::Identity() * 0.01;
    Mat6d R_new = Mat6d::Zero();
    R_new.topLeftCorner<3, 3>() = Mat3d::Identity() * 0.001;
    R_new.bottomRightCorner<3, 3>() = Mat3d::Identity() * 0.00025;

    Require(old_r_filter.ObserveSE3(obs, R_old), "observe old R");
    Require(new_r_filter.ObserveSE3(obs, R_new), "observe new R");
    const double old_gain = old_r_filter.GetNominalState().R_.log().z() / dtheta;
    const double new_gain = new_r_filter.GetNominalState().R_.log().z() / dtheta;
    Require(old_gain < 0.05, "expected legacy R=0.01 to suppress >95% of rotation update");
    Require(new_gain > 0.35 && new_gain < 0.85, "calibrated R=2.5e-4 rotation gain out of healthy range");
    std::cout << "PASS calibrated rotation Kalman gain: legacy(R=0.01)=" << old_gain
              << " -> calibrated(R=2.5e-4)=" << new_gain << '\n';
}

void TestSE3PriorFactorAndDegenerateSolve() {
    // 1. AutoDiff Jacobian check at exact zero angle (singularity guard) and large angle.
    Mat6d sqrt_info = Mat6d::Identity();
    sqrt_info.topLeftCorner<3, 3>() *= 2.0;
    sqrt_info.bottomRightCorner<3, 3>() *= 5.0;
    sqrt_info(0, 4) = 0.7;
    sqrt_info(2, 3) = -0.4;

    const Vec3d prior_p(0.3, -0.5, 0.8);
    const Eigen::Quaterniond prior_q = SO3::exp(Vec3d(0.2, -0.4, 0.6)).unit_quaternion();
    std::unique_ptr<ceres::CostFunction> prior_fn(
        CT_ICP::SE3PriorFunctor::Create(prior_p, prior_q, sqrt_info));

    for (const Vec3d& rot_err : {Vec3d(0.0, 0.0, 0.0), Vec3d(0.5, -0.3, 0.7)}) {
        Vec3d p = prior_p + (rot_err.isZero() ? Vec3d::Zero() : Vec3d(0.15, -0.2, 0.05));
        Eigen::Quaterniond q = (SO3(prior_q) * SO3::exp(rot_err)).unit_quaternion();
        const double* params[] = {p.data(), q.coeffs().data()};
        Eigen::Matrix<double, 6, 1> res;
        Eigen::Matrix<double, 6, 3, Eigen::RowMajor> jp;
        Eigen::Matrix<double, 6, 4, Eigen::RowMajor> jq;
        double* jac[] = {jp.data(), jq.data()};
        Require(prior_fn->Evaluate(params, res.data(), jac), "SE3PriorFunctor evaluate");
        Require(res.allFinite() && jp.allFinite() && jq.allFinite(), "SE3PriorFunctor NaN/Inf");

        ceres::EigenQuaternionManifold manifold;
        Eigen::Matrix<double, 4, 3, Eigen::RowMajor> plus;
        manifold.PlusJacobian(q.coeffs().data(), plus.data());
        Eigen::Matrix<double, 6, 6> analytic;
        analytic.leftCols<3>() = jp;
        analytic.rightCols<3>() = jq * plus * q.toRotationMatrix() * 0.5;

        const double h = 1e-6;
        Eigen::Matrix<double, 6, 6> numeric;
        for (int k = 0; k < 6; ++k) {
            Vec3d d = Vec3d::Zero();
            d[k % 3] = h;
            Vec3d pa = p, pb = p;
            Eigen::Quaterniond qa = q, qb = q;
            if (k < 3) { pa += d; pb -= d; }
            else { qa = q * SO3::exp(d).unit_quaternion(); qb = q * SO3::exp(-d).unit_quaternion(); }
            const double* params_a[] = {pa.data(), qa.coeffs().data()};
            const double* params_b[] = {pb.data(), qb.coeffs().data()};
            Eigen::Matrix<double, 6, 1> ra, rb;
            prior_fn->Evaluate(params_a, ra.data(), nullptr);
            prior_fn->Evaluate(params_b, rb.data(), nullptr);
            numeric.col(k) = (ra - rb) / (2.0 * h);
        }
        Require((analytic - numeric).norm() < 1e-7, "SE3PriorFunctor Jacobian mismatch");
    }

    // 2. Degenerate single-wall problem (x=2 wall only, nullspace along y, z, roll-about-x).
    // With ESKF prior, x converges to true offset 0.12m while y, z stay pinned near prior.
    const double true_x = 0.12;
    Vec3d t_prior(0.0, 0.0, 0.0);
    Eigen::Quaterniond q_prior = Eigen::Quaterniond::Identity();
    Vec3d t_est = t_prior;
    Eigen::Quaterniond q_est = q_prior;
    ceres::Problem problem;
    problem.AddParameterBlock(q_est.coeffs().data(), 4, new ceres::EigenQuaternionManifold);
    problem.AddParameterBlock(t_est.data(), 3);
    auto* loss = new ceres::HuberLoss(0.08);
    std::vector<LidarCorrespondence> corrs;
    for (int iy = -4; iy <= 4; ++iy) {
        for (int iz = -4; iz <= 4; ++iz) {
            const Vec3d anchor(2.0, iy * 0.3, iz * 0.3);
            const Vec3d body(2.0 - true_x, iy * 0.3, iz * 0.3);
            const Vec3d n(1.0, 0.0, 0.0);
            problem.AddResidualBlock(CT_ICP::PointToPlaneFunctor::Create(anchor, body, n, 1.0),
                                     loss, t_est.data(), q_est.coeffs().data());
            corrs.push_back({body, anchor, n, 1.0});
        }
    }
    // Add one dynamic-obstacle outlier trying to drag y/z via a slight normal tilt.
    problem.AddResidualBlock(
        CT_ICP::PointToPlaneFunctor::Create(Vec3d(2.0, 0.0, 0.0), Vec3d(2.0, 1.0, 0.0),
                                            Vec3d(0.999, 0.0447, 0.0).normalized(), 1.0),
        loss, t_est.data(), q_est.coeffs().data());
    Mat6d prior_si = Mat6d::Zero();
    prior_si.topLeftCorner<3, 3>() = Mat3d::Identity() * (0.02 / std::sqrt(1e-3));
    prior_si.bottomRightCorner<3, 3>() = Mat3d::Identity() * (0.02 / std::sqrt(2.5e-4));
    problem.AddResidualBlock(CT_ICP::SE3PriorFunctor::Create(t_prior, q_prior, prior_si),
                             nullptr, t_est.data(), q_est.coeffs().data());
    ceres::Solver::Options sopts;
    sopts.trust_region_strategy_type = ceres::LEVENBERG_MARQUARDT;
    ceres::Solver::Summary summary;
    ceres::Solve(sopts, &problem, &summary);
    Require(summary.IsSolutionUsable(), "degenerate solve with prior unusable");
    Require(std::abs(t_est.x() - true_x) < 0.005, "constrained wall axis failed to converge");
    Require(std::abs(t_est.y()) < 0.02 && std::abs(t_est.z()) < 0.02,
            "degenerate nullspace axes drifted despite SE3PriorFunctor");

    // Verify EvaluateLidarGeometry respects custom huber_delta = 0.08 and excludes prior.
    const auto geom = EvaluateLidarGeometry(corrs, q_est.toRotationMatrix(), t_est, 1.0, 0.08);
    Require(geom.valid && geom.rank == 3, "single wall geometry rank must remain 3");
    std::vector<LidarCorrespondence> outlier_one = {{Vec3d(0.24, 0, 0), Vec3d::Zero(), Vec3d::UnitX(), 1.0}};
    const auto g_huber = EvaluateLidarGeometry(outlier_one, Mat3d::Identity(), Vec3d::Zero(), 1.0, 0.08);
    const auto J1 = PointPlaneJacobian(outlier_one[0].end_imu, outlier_one[0].normal_world, Mat3d::Identity());
    // residual = 0.24 > 0.08 => robust weight = 0.08 / 0.24 = 1/3.
    Require((g_huber.information - (1.0 / 3.0) * J1.transpose() * J1).norm() < 1e-12,
            "EvaluateLidarGeometry custom huber_delta=0.08 IRLS scaling mismatch");

    std::cout << "PASS SE3PriorFunctor Jacobian (zero & large angle), degenerate wall stabilization t="
              << t_est.transpose() << ", active Huber delta=0.08\n";
}

void TestHash64DownsamplerOverflowImmunity() {
    pcl::PointCloud<pcl::PointXYZI> cloud;
    // Span 1000m across all 3 axes at 1cm leaf => 10^15 grid cells (overflows int32 pcl::VoxelGrid!).
    const std::vector<Vec3d> centers = {
        Vec3d(-500.002, -500.002, -500.002),
        Vec3d(500.003, 500.003, 500.003),
        Vec3d(12.342, -45.672, 1.232),
        Vec3d(0.002, 0.002, 0.002),
    };
    for (const auto& c : centers) {
        for (int k = 0; k < 2; ++k) {
            pcl::PointXYZI pt;
            pt.x = static_cast<float>(c.x() + (k == 0 ? -0.001 : 0.001));
            pt.y = static_cast<float>(c.y() + (k == 0 ? -0.001 : 0.001));
            pt.z = static_cast<float>(c.z() + (k == 0 ? -0.001 : 0.001));
            pt.intensity = 10.0f + k * 2.0f;
            cloud.points.push_back(pt);
        }
    }
    const auto down = DownsampleCloudHash64(cloud, 0.01);
    Require(down && down->points.size() == centers.size(),
            "64-bit hash downsampler failed to deduplicate 1cm cells over 1000m span");
    for (const auto& pt : down->points) {
        Require(std::abs(pt.intensity - 11.0f) < 1e-4f, "centroid intensity mismatch");
    }
    std::cout << "PASS DownsampleCloudHash64: 1cm leaf over 1000m span (" << cloud.points.size()
              << " -> " << down->points.size() << " points, zero overflow)\n";
}

}  // namespace

struct LidarOdomTestAccess {
    static void RunPipelineRootCauseTests(const std::string& config) {
        // 1. Pre-registration base_link body filter test with real Sentry aft->base offset.
        {
            lidarodom_m l;
            Require(l.init(config), "init for body filter test");
            l.imu_need_init_ = false;
            ESKFD::Options noise;
            l.eskf_.SetInitialConditions(noise, Vec3d::Zero(), Vec3d::Zero());
            l.eskf_.SetInitialTime(1.0);
            l.last_imu_ = std::make_shared<IMU>(1.0, Vec3d::Zero(), Vec3d(0.0, 0.0, 9.8));
            l.TIL_ = SE3();
            l.options_.surf_res = 0.08;
            l.options_.sampling_rate = 1.0;
            l.options_.min_number_neighbors = 8;
            l.options_.max_number_neighbors = 12;
            l.options_.min_num_residuals = 30;
            l.options_.max_num_residuals = 150;
            l.options_.size_voxel_map = 0.5;
            l.options_.min_distance_points = 0.04;
            l.options_.sparse_min_planarity = 0.05;
            l.options_.map_update_translation_trigger = 0.0;
            l.options_.enable_aux_bundle_fusion = false;
            l.cloud_pub_options.enable_body_filter = true;
            l.cloud_pub_options.enable_pre_registration_body_filter = true;
            l.cloud_pub_options.body_filter_in_base_frame = true;

            // Build 3-wall arena + chassis points around base_link that the old aft_mapped box missed!
            std::vector<Vec3d> arena;
            for (int axis = 0; axis < 3; ++axis)
                for (int a = -6; a <= 6; ++a)
                    for (int b = -6; b <= 6; ++b) {
                        Vec3d q;
                        q[axis] = 2.5;
                        q[(axis + 1) % 3] = a * 0.1;
                        q[(axis + 2) % 3] = b * 0.1;
                        arena.push_back(q);
                    }
            std::vector<Vec3d> chassis_in_base = {
                Vec3d(0.0, 0.0, 0.0),
                Vec3d(0.0, -0.30, -0.18),  // p_aft.y = -0.485, p_aft.z = -0.401 (missed by old +-0.3/+-0.2 aft box!)
                Vec3d(0.35, -0.35, -0.20),
                Vec3d(-0.35, 0.35, 0.35),
            };

            MeasureGroup m;
            m.lidar_begin_time_ = 1.0;
            m.lidar_end_time_ = 1.04;
            for (int i = 1; i <= 8; ++i)
                m.imu_.push_back(std::make_shared<IMU>(1.0 + i * 0.005, Vec3d::Zero(), Vec3d(0.0, 0.0, 9.8)));
            for (const auto& w : arena) {
                point3D pt;
                pt.raw_point = w;
                pt.timestamp = m.lidar_end_time_;
                m.lidar_.push_back(pt);
            }
            for (const auto& pb : chassis_in_base) {
                point3D pt;
                pt.raw_point = l.T_aft_base_ * pb;
                pt.timestamp = m.lidar_end_time_;
                m.lidar_.push_back(pt);
            }
            l.ProcessMeasurements(m);
            Require(!l.voxel_map.empty(), "seed map empty after body filter");
            for (const auto& kv : l.voxel_map) {
                for (const auto& pt : kv.second.points) {
                    const Vec3d p_base = l.T_aft_base_inv_ * pt;
                    Require(!IsPointInsideBodyBox(p_base, l.cloud_pub_options),
                            "chassis point around base_link leaked into voxel_map");
                }
            }
            std::cout << "PASS pre-registration base_link body filter excluded all chassis points from voxel_map\n";
        }

        // 2. Iterative re-deskew under fast yaw rotation (8 rad/s) with initial gyro bias error.
        {
            auto run_fast_yaw = [&](bool enable_re_deskew, double& out_yaw_err, double& out_cloud_plane_rms) {
                lidarodom_m l;
                Require(l.init(config), "init for re-deskew test");
                l.imu_need_init_ = false;
                ESKFD::Options noise;
                l.eskf_.SetInitialConditions(noise, Vec3d::Zero(), Vec3d::Zero());
                l.eskf_.SetInitialTime(1.0);
                l.last_imu_ = std::make_shared<IMU>(1.0, Vec3d::Zero(), Vec3d(0.0, 0.0, 9.8));
                l.TIL_ = SE3();
                l.options_.surf_res = 0.08;
                l.options_.sampling_rate = 1.0;
                l.options_.min_number_neighbors = 8;
                l.options_.max_number_neighbors = 16;
                l.options_.min_num_residuals = 30;
                l.options_.max_num_residuals = 300;
                l.options_.max_num_iteration = 5;
                l.options_.size_voxel_map = 0.5;
                l.options_.min_distance_points = 0.04;
                l.options_.sparse_min_planarity = 0.05;
                l.options_.map_update_translation_trigger = 0.0;
                l.options_.enable_aux_bundle_fusion = false;
                l.options_.enable_iterative_re_deskew = enable_re_deskew;
                l.cloud_pub_options.enable_body_filter = false;
                l.cloud_pub_options.min_z_filter = -100.0f;
                l.cloud_pub_options.max_z_filter = 100.0f;
                l.cloud_pub_options.space_down_sample = 0.01f;

                CloudPtr committed_cloud;
                LioStateUpdate last_update;
                l.SetStateCallback([&](const LioStateUpdate& u) { last_update = u; });
                std::function<bool(const CloudPtr&, const SE3&, double)> kf_cb =
                    [&](const CloudPtr& c, const SE3&, double) {
                        committed_cloud.reset(new pcl::PointCloud<pcl::PointXYZI>(*c));
                        return true;
                    };
                l.setFunc(kf_cb);

                // 3 orthogonal walls at x=3, y=3, z=2.
                std::vector<Vec3d> world;
                for (int axis = 0; axis < 3; ++axis)
                    for (int a = -8; a <= 8; ++a)
                        for (int b = -8; b <= 8; ++b) {
                            Vec3d q;
                            q[axis] = (axis == 2 ? 2.0 : 3.0);
                            q[(axis + 1) % 3] = a * 0.12;
                            q[(axis + 2) % 3] = b * 0.12;
                            world.push_back(q);
                        }

                // Frame 1: static seed.
                MeasureGroup seed;
                seed.lidar_begin_time_ = 1.0;
                seed.lidar_end_time_ = 1.1;
                for (int i = 1; i <= 20; ++i)
                    seed.imu_.push_back(std::make_shared<IMU>(1.0 + i * 0.005, Vec3d::Zero(), Vec3d(0.0, 0.0, 9.8)));
                for (const auto& w : world) {
                    point3D pt;
                    pt.raw_point = w;
                    pt.timestamp = seed.lidar_end_time_;
                    seed.lidar_.push_back(pt);
                }
                l.ProcessMeasurements(seed);

                // Frame 2: true rotation at 8.0 rad/s over 0.1s (45.8 deg!), while IMU has -0.6 rad/s gyro bias error.
                const double true_omega = 8.0;
                const double meas_omega = 7.4;  // 0.6 rad/s error => 3.44 deg intra-scan smear!
                MeasureGroup spin;
                spin.lidar_begin_time_ = 1.1;
                spin.lidar_end_time_ = 1.2;
                for (int i = 1; i <= 20; ++i) {
                    spin.imu_.push_back(
                        std::make_shared<IMU>(1.1 + i * 0.005, Vec3d(0.0, 0.0, meas_omega), Vec3d(0.0, 0.0, 9.8)));
                }
                for (size_t i = 0; i < world.size(); ++i) {
                    // Interleave scan times across all 3 walls (matching MID360 continuous sweep).
                    const size_t perm = (i * 37) % world.size();
                    const double frac = static_cast<double>(perm) / static_cast<double>(world.size() - 1);
                    const double t = (perm + 1 == world.size())
                                         ? spin.lidar_end_time_
                                         : spin.lidar_begin_time_ + frac * (spin.lidar_end_time_ - spin.lidar_begin_time_);
                    const SO3 R_true = SO3::exp(Vec3d(0.0, 0.0, true_omega * (t - spin.lidar_begin_time_)));
                    point3D pt;
                    pt.raw_point = R_true.inverse() * world[i];
                    pt.timestamp = t;
                    spin.lidar_.push_back(pt);
                }
                l.ProcessMeasurements(spin);
                const SO3 R_true_end = SO3::exp(Vec3d(0.0, 0.0, true_omega * 0.1));
                out_yaw_err = (last_update.state.nav.R_.inverse() * R_true_end).log().norm();
                double sum_sq = 0.0;
                Require(committed_cloud && committed_cloud->points.size() == world.size(),
                        "re-deskew committed cloud missing");
                for (size_t i = 0; i < world.size(); ++i) {
                    const auto& p = committed_cloud->points[i];
                    const double d = std::min({std::abs(p.x - 3.0), std::abs(p.y - 3.0), std::abs(p.z - 2.0)});
                    sum_sq += d * d;
                }
                out_cloud_plane_rms = std::sqrt(sum_sq / static_cast<double>(world.size()));
            };

            double yaw_no = 0.0, rms_no = 0.0, yaw_yes = 0.0, rms_yes = 0.0;
            run_fast_yaw(false, yaw_no, rms_no);
            run_fast_yaw(true, yaw_yes, rms_yes);
            std::cout << "INFO iterative re-deskew (8 rad/s, 0.6 rad/s bias err): plane_rms "
                      << rms_no << "m -> " << rms_yes << "m, yaw_err " << yaw_no << " -> " << yaw_yes << " rad\n";
            Require(rms_yes < rms_no * 0.85, "iterative re-deskew did not sharpen fast-yaw world cloud");
            Require(yaw_yes < yaw_no * 0.85, "iterative re-deskew did not reduce fast-yaw end-pose error");
            std::cout << "PASS iterative re-deskew sharpened cloud and reduced fast-yaw error\n";
        }

        // 3. Voxel map transient eviction and full-voxel FIFO rolling replacement.
        {
            lidarodom_m l;
            Require(l.init(config), "init for voxel aging test");
            l.options_.size_voxel_map = 0.5;
            l.options_.max_num_points_in_voxel = 4;
            l.options_.min_distance_points = 0.05;
            l.options_.max_distance = 40.0;
            l.options_.enable_voxel_rolling_replace = true;
            l.options_.voxel_replace_min_age_frames = 5;
            l.options_.transient_voxel_max_points = 3;
            l.options_.transient_voxel_max_age_frames = 10;
            l.options_.max_voxel_age_frames = 50;
            l.current_state->translation = Vec3d::Zero();

            // Frame 1: insert transient dynamic obstacle (2 pts), persistent wall (4 pts), and ghost full voxel (4 pts).
            l.index_frame = 1;
            l.addPointToMap(l.voxel_map, Vec3d(2.1, 0.1, 0.1), 0.5, 4, 0.05, 0);
            l.addPointToMap(l.voxel_map, Vec3d(2.2, 0.1, 0.1), 0.5, 4, 0.05, 0);
            for (int k = 0; k < 4; ++k) {
                l.addPointToMap(l.voxel_map, Vec3d(4.05 + k * 0.1, 0.1, 0.1), 0.5, 4, 0.05, 0);
                l.addPointToMap(l.voxel_map, Vec3d(6.05 + k * 0.1, 0.1, 0.1), 0.5, 4, 0.05, 0);
            }
            const voxel transient_key = voxel::coordinates(Vec3d(2.1, 0.1, 0.1), 0.5);
            const voxel wall_key = voxel::coordinates(Vec3d(4.1, 0.1, 0.1), 0.5);
            const voxel ghost_key = voxel::coordinates(Vec3d(6.1, 0.1, 0.1), 0.5);
            Require(l.voxel_map.count(transient_key) == 1 && l.voxel_map.count(wall_key) == 1 &&
                    l.voxel_map.count(ghost_key) == 1, "initial voxels not inserted");

            // Frame 15: touch wall, revisit full ghost voxel with fresh true wall point, run FOV/age segment.
            l.index_frame = 15;
            l.addPointToMap(l.voxel_map, Vec3d(4.05, 0.1, 0.1), 0.5, 4, 0.05, 0);  // touches wall_key
            const Vec3d fresh_wall_pt(6.2, 0.4, 0.4);
            l.addPointToMap(l.voxel_map, fresh_wall_pt, 0.5, 4, 0.05, 0);         // replaces oldest slot in ghost_key
            l.lasermap_fov_segment();

            Require(l.voxel_map.count(transient_key) == 0, "transient dynamic voxel was not evicted");
            Require(l.voxel_map.count(wall_key) == 1, "recently touched solid wall voxel was evicted");
            Require(l.voxel_map.count(ghost_key) == 1, "refreshed voxel was evicted");
            Require((l.voxel_map.at(ghost_key).points[0] - fresh_wall_pt).norm() < 1e-12,
                    "full voxel failed to replace oldest ghost point via FIFO rolling replacement");
            std::cout << "PASS voxel map aging: transient dynamic voxel evicted, aged full voxel refreshed via FIFO\n";
        }

        // 4. Dual-MID360 bundle fusion (173 + 160) complements single-side walls while
        // excluding 160's mounting origin (0.092, -0.333, 0) and chassis reflections in base_link.
        {
            lidarodom_m l;
            Require(l.init(config), "init for dual-LiDAR bundle fusion test");
            Require(l.options_.enable_aux_bundle_fusion, "mapping_m.yaml should enable dual-LiDAR bundle fusion");
            l.imu_need_init_ = false;
            ESKFD::Options noise;
            l.eskf_.SetInitialConditions(noise, Vec3d::Zero(), Vec3d::Zero());
            l.eskf_.SetInitialTime(1.0);
            l.last_imu_ = std::make_shared<IMU>(1.0, Vec3d::Zero(), Vec3d(0.0, 0.0, 9.8));
            l.TIL_ = SE3();
            l.R_main_aux_ = Mat3d::Identity();
            l.t_main_aux_ = Vec3d::Zero();
            l.options_.surf_res = 0.08;
            l.options_.sampling_rate = 1.0;
            l.options_.min_number_neighbors = 8;
            l.options_.max_number_neighbors = 12;
            l.options_.min_num_residuals = 30;
            l.options_.max_num_residuals = 200;
            l.options_.size_voxel_map = 0.5;
            l.options_.min_distance_points = 0.04;
            l.options_.sparse_min_planarity = 0.05;
            l.options_.map_update_translation_trigger = 0.0;
            l.cloud_pub_options.enable_body_filter = true;
            l.cloud_pub_options.enable_pre_registration_body_filter = true;
            l.cloud_pub_options.body_filter_in_base_frame = true;

            // Main LiDAR (173, -45deg) sees +x and +z walls; Aux LiDAR (160, +45deg) sees +y wall
            // plus phantom points near 160's mounting origin (0.092, -0.333, 0).
            std::vector<Vec3d> main_walls, aux_wall;
            for (int a = -6; a <= 6; ++a) {
                for (int b = -6; b <= 6; ++b) {
                    main_walls.emplace_back(2.5, a * 0.1, b * 0.1);
                    main_walls.emplace_back(a * 0.1, b * 0.1, 2.0);
                    aux_wall.emplace_back(a * 0.1, 2.5, b * 0.1);
                }
            }

            auto make_dual = [&](double begin, const Vec3d& disp) {
                MeasureGroup m;
                m.lidar_begin_time_ = begin;
                m.lidar_end_time_ = begin + 0.04;
                for (int i = 1; i <= 8; ++i)
                    m.imu_.push_back(std::make_shared<IMU>(begin + i * 0.005, Vec3d::Zero(), Vec3d(0.0, 0.0, 9.8)));
                for (const auto& w : main_walls) {
                    point3D pt;
                    pt.raw_point = w - disp;
                    pt.timestamp = m.lidar_end_time_;
                    m.lidar_.push_back(pt);
                }
                for (const auto& w : aux_wall) {
                    point3D pt;
                    pt.raw_point = w - disp;
                    pt.timestamp = m.lidar_end_time_;
                    m.aux_lidar_.push_back(pt);
                }
                // Aux near-origin points around 160's mount (0.092, -0.333, 0) in aft_mapped.
                for (const Vec3d& p_aft : {Vec3d(0.092, -0.333, 0.0), Vec3d(0.12, -0.35, -0.10)}) {
                    point3D pt;
                    pt.raw_point = p_aft;
                    pt.timestamp = m.lidar_end_time_;
                    m.aux_lidar_.push_back(pt);
                }
                return m;
            };

            auto seed = make_dual(1.0, Vec3d::Zero());
            l.ProcessMeasurements(seed);
            for (const auto& kv : l.voxel_map) {
                for (const auto& pt : kv.second.points) {
                    const Vec3d p_base = l.T_aft_base_inv_ * pt;
                    Require(!IsPointInsideBodyBox(p_base, l.cloud_pub_options),
                            "aux 160 mount/chassis point leaked into voxel_map");
                }
            }
            auto next = make_dual(1.04, Vec3d(0.03, -0.04, 0.02));
            l.ProcessMeasurements(next);
            // Without aux +y wall, geometry rank would be 5; fused dual-LiDAR achieves full rank 6.
            Require(l.geometry_quality_.valid && l.geometry_quality_.rank == 6,
                    "dual-LiDAR bundle fusion failed to achieve full rank-6 geometry");
            std::cout << "PASS dual-MID360 bundle fusion: rank=6 full geometry achieved and 160 mount/chassis points filtered\n";
        }
    }
};

}  // namespace zjloc

int main(int argc, char** argv) {
    try {
        if (argc != 2) {
            std::cerr << "Usage: " << argv[0] << " <mapping_m.yaml>\n";
            return 2;
        }
        zjloc::TestOffAxisBigYawMidpointIntegration();
        zjloc::TestCalibratedKalmanGain();
        zjloc::TestSE3PriorFactorAndDegenerateSolve();
        zjloc::TestHash64DownsamplerOverflowImmunity();
        zjloc::LidarOdomTestAccess::RunPipelineRootCauseTests(argv[1]);
        std::cout << "ALL BIG-YAW ROOT-CAUSE TESTS PASSED\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
