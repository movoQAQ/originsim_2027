#include "utility.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <random>
#include <utility>

#include <tsl/robin_map.h>

double AngularDistance(const Eigen::Matrix3d &rota, const Eigen::Matrix3d &rotb)
{
     double cos_angle = ((rota * rotb.transpose()).trace() - 1) / 2;
     cos_angle = std::clamp(cos_angle, -1.0, 1.0);
     return std::acos(cos_angle) * 180 / M_PI;
}

double AngularDistance(const Eigen::Vector3d &qa, const Eigen::Vector3d &qb)
{
     Eigen::Quaterniond q_a = Eigen::Quaterniond(Sophus::SO3d::exp(qa).matrix());
     Eigen::Quaterniond q_b = Eigen::Quaterniond(Sophus::SO3d::exp(qb).matrix());
     q_a.normalize(), q_b.normalize();

     Eigen::Matrix3d rota = q_a.toRotationMatrix();
     Eigen::Matrix3d rotb = q_b.toRotationMatrix();

     double cos_angle = ((rota * rotb.transpose()).trace() - 1) / 2;
     cos_angle = std::clamp(cos_angle, -1.0, 1.0);
     return std::acos(cos_angle) * 180 / M_PI;
}

double AngularDistance(const Eigen::Quaterniond &q_a, const Eigen::Quaterniond &q_b)
{
     Eigen::Quaterniond qa = q_a;
     Eigen::Quaterniond qb = q_b;
     if (qa.norm() < 1e-12 || qb.norm() < 1e-12)
     {
          return 0.0;
     }
     qa.normalize();
     qb.normalize();

     Eigen::Matrix3d rota = qa.toRotationMatrix();
     Eigen::Matrix3d rotb = qb.toRotationMatrix();

     double cos_angle = ((rota * rotb.transpose()).trace() - 1) / 2;
     cos_angle = std::clamp(cos_angle, -1.0, 1.0);
     return std::acos(cos_angle) * 180 / M_PI;
}

namespace
{
using VoxelIndices = tsl::robin_map<voxel, size_t>;

void copy_voxel_representatives(const std::vector<point3D> &frame, const VoxelIndices &selected,
                                std::vector<point3D> &sampled)
{
     sampled.reserve(selected.size());
     for (const auto &[_, idx] : selected)
     {
          sampled.push_back(frame[idx]);
     }
}
} // namespace

void sub_sample_frame(std::vector<point3D> &frame, double size_voxel)
{
     std::vector<point3D> sampled;
     grid_sampling(frame, sampled, size_voxel);
     frame.swap(sampled);
}

void random_voxel_sampling(std::vector<point3D> &frame, double size_voxel)
{
     if (frame.size() < 2)
     {
          sub_sample_frame(frame, size_voxel);
          return;
     }

     VoxelIndices selected;
     // Match the original bucket count to preserve representative order.
     selected.reserve(frame.size() / 4);
     {
          // Build keys in scan order so shuffled lookups touch a compact array.
          std::vector<voxel> keys;
          keys.reserve(frame.size());
          for (const auto &point : frame)
          {
               keys.push_back(voxel::coordinates(point.point, size_voxel));
          }

          std::vector<size_t> indices(frame.size());
          std::iota(indices.begin(), indices.end(), size_t{0});
          std::mt19937_64 rng(0);
          std::shuffle(indices.begin(), indices.end(), rng);

          for (const size_t idx : indices)
          {
               selected.try_emplace(keys[idx], idx);
          }
     }

     std::vector<point3D> sampled;
     copy_voxel_representatives(frame, selected, sampled);
     frame.swap(sampled);
}

void grid_sampling(const std::vector<point3D> &frame, std::vector<point3D> &keypoints, double size_voxel_subsampling)
{
     keypoints.clear();
     if (frame.empty())
     {
          return;
     }

     VoxelIndices selected;
     selected.reserve(frame.size() / 4);
     for (size_t i = 0; i < frame.size(); ++i)
     {
          const voxel vox = voxel::coordinates(frame[i].point, size_voxel_subsampling);
          selected.try_emplace(vox, i);
     }
     copy_voxel_representatives(frame, selected, keypoints);
}

void subSampleFrame(std::vector<point3D> &frame, double size_voxel)
{
     std::tr1::unordered_map<voxel, std::vector<point3D>, std::hash<voxel>> grid;
     grid.rehash(frame.size());
     for (int i = 0; i < (int)frame.size(); i++)
     {
          grid[voxel::coordinates(frame[i].point, size_voxel)].push_back(frame[i]);
     }
     frame.clear();
     frame.reserve(grid.size());
     int step = 0;
     for (const auto &n : grid)
     {
          if (n.second.size() > 0)
          {
               frame.push_back(n.second[0]);
               step++;
          }
     }
}

void gridSampling(const std::vector<point3D> &frame, std::vector<point3D> &keypoints, double size_voxel_subsampling)
{
     keypoints.clear();
     std::vector<point3D> frame_sub(frame);
     subSampleFrame(frame_sub, size_voxel_subsampling);
     keypoints = std::move(frame_sub);
}

void transformPoint(point3D& point, const Eigen::Quaterniond& rotation,
                    const Eigen::Vector3d& translation)
{
     point.point = rotation * point.end_point + translation;
}
