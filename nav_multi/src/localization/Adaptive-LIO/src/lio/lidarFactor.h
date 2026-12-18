#pragma once
#include <Eigen/Geometry>
#include <ceres/ceres.h>

namespace CT_ICP {
     struct PointToPlaneFunctor
     {

          static constexpr int NumResiduals() { return 1; }

          PointToPlaneFunctor(const Eigen::Vector3d &reference,
                              const Eigen::Vector3d &target,
                              const Eigen::Vector3d &reference_normal,
                              double weight = 1.0) : reference_(reference),
                                                     target_(target),
                                                     reference_normal_(reference_normal),
                                                     weight_(weight) {}

          template <typename T>
          bool operator()(const T *const trans_params, const T *const rot_params, T *residual) const
          {
               Eigen::Map<Eigen::Quaternion<T>> quat(const_cast<T *>(rot_params));
               Eigen::Matrix<T, 3, 1> target_temp(T(target_(0, 0)), T(target_(1, 0)), T(target_(2, 0)));
               Eigen::Matrix<T, 3, 1> transformed = quat * target_temp;
               transformed(0, 0) += trans_params[0];
               transformed(1, 0) += trans_params[1];
               transformed(2, 0) += trans_params[2];

               Eigen::Matrix<T, 3, 1> reference_temp(T(reference_(0, 0)), T(reference_(1, 0)), T(reference_(2, 0)));
               Eigen::Matrix<T, 3, 1> reference_normal_temp(T(reference_normal_(0, 0)), T(reference_normal_(1, 0)), T(reference_normal_(2, 0)));

               residual[0] = T(weight_) * (transformed - reference_temp).transpose() * reference_normal_temp;
               return true;
          }

          static ceres::CostFunction *Create(const Eigen::Vector3d &point_world_,
                                             const Eigen::Vector3d &point_body_,
                                             const Eigen::Vector3d &norm_vector_,
                                             double weight_ = 1.0)
          {
               return (new ceres::AutoDiffCostFunction<PointToPlaneFunctor, 1, 3, 4>(
                   new PointToPlaneFunctor(point_world_, point_body_, norm_vector_, weight_)));
          }

          EIGEN_MAKE_ALIGNED_OPERATOR_NEW

          Eigen::Vector3d reference_;
          Eigen::Vector3d target_;
          Eigen::Vector3d reference_normal_;
          double weight_ = 1.0;
     };

     // Mahalanobis SE(3) prior factor: r = sqrt_info * [p - p_prior; Log(R_prior^{-1} * R)].
     // Uses a 2nd-order Taylor expansion near zero angle so Ceres AutoDiff Jets never
     // divide by zero or produce NaN derivatives at q == q_prior.
     struct SE3PriorFunctor
     {
          static constexpr int NumResiduals() { return 6; }

          SE3PriorFunctor(const Eigen::Vector3d &prior_p,
                          const Eigen::Quaterniond &prior_q,
                          const Eigen::Matrix<double, 6, 6> &sqrt_info)
              : prior_p_(prior_p),
                prior_q_(prior_q.normalized()),
                sqrt_info_(sqrt_info) {}

          template <typename T>
          bool operator()(const T *const trans_params, const T *const rot_params, T *residual) const
          {
               Eigen::Matrix<T, 6, 1> delta;
               delta[0] = trans_params[0] - T(prior_p_.x());
               delta[1] = trans_params[1] - T(prior_p_.y());
               delta[2] = trans_params[2] - T(prior_p_.z());

               const Eigen::Quaternion<T> q(rot_params[3], rot_params[0], rot_params[1], rot_params[2]);
               const Eigen::Quaternion<T> prior_q(
                   T(prior_q_.w()), T(prior_q_.x()), T(prior_q_.y()), T(prior_q_.z()));
               Eigen::Quaternion<T> dq = prior_q.conjugate() * q;
               if (dq.w() < T(0.0))
               {
                    dq.coeffs() = -dq.coeffs();
               }

               const Eigen::Matrix<T, 3, 1> v(dq.x(), dq.y(), dq.z());
               const T w = dq.w();
               const T s2 = v.squaredNorm();
               Eigen::Matrix<T, 3, 1> theta;
               if (s2 < T(1e-10))
               {
                    const T w2 = w * w;
                    const T scale = (T(2.0) / w) * (T(1.0) - s2 / (T(3.0) * w2));
                    theta = scale * v;
               }
               else
               {
                    const T norm = ceres::sqrt(s2);
                    const T scale = T(2.0) * ceres::atan2(norm, w) / norm;
                    theta = scale * v;
               }
               delta[3] = theta[0];
               delta[4] = theta[1];
               delta[5] = theta[2];

               Eigen::Map<Eigen::Matrix<T, 6, 1>> out(residual);
               out = sqrt_info_.template cast<T>() * delta;
               return true;
          }

          static ceres::CostFunction *Create(const Eigen::Vector3d &prior_p,
                                             const Eigen::Quaterniond &prior_q,
                                             const Eigen::Matrix<double, 6, 6> &sqrt_info)
          {
               return (new ceres::AutoDiffCostFunction<SE3PriorFunctor, 6, 3, 4>(
                   new SE3PriorFunctor(prior_p, prior_q, sqrt_info)));
          }

          EIGEN_MAKE_ALIGNED_OPERATOR_NEW

          Eigen::Vector3d prior_p_;
          Eigen::Quaterniond prior_q_;
          Eigen::Matrix<double, 6, 6> sqrt_info_;
     };

} // namespace CT_ICP
