#ifndef CLOUD_MAP_HPP_
#define CLOUD_MAP_HPP_
// c++
#include <cmath>
#include <cstdint>
#include <iostream>
#include <math.h>
#include <thread>
#include <fstream>
#include <vector>
#include <queue>

// eigen
#include <Eigen/Core>
#include <limits>

// robin_map
#include <tsl/robin_map.h>

struct point3D
{
     EIGEN_MAKE_ALIGNED_OPERATOR_NEW

     Eigen::Vector3d raw_point = Eigen::Vector3d::Zero(); // metres, main LiDAR frame at sampling time (aux extrinsic applied once).
     Eigen::Vector3d end_point = Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
     // end_point: metres, IMU frame at frame end; computed once from frozen predicted trajectory.
     Eigen::Vector3d point = Eigen::Vector3d::Zero(); // metres, world; scratch before commit, posterior registration after commit.

     double intensity = 0.0;
     double alpha_time = 0.0; // dimensionless sampling metadata only, NEVER used by registration.
     double relative_time = 0.0; // seconds from packet/frame start
     double timespan = 0.0; // seconds
     double timestamp = 0.0; // sensor clock seconds; preserved through deskew
     int ring = 0;                   //   ring
     int lid = 0;                //  for different lidar

     point3D() = default;
};

struct voxel
{

     voxel() = default;

     voxel(int32_t x, int32_t y, int32_t z) : x(x), y(y), z(z) {}

     bool operator==(const voxel &vox) const { return x == vox.x && y == vox.y && z == vox.z; }

     inline bool operator<(const voxel &vox) const
     {
          return x < vox.x || (x == vox.x && y < vox.y) || (x == vox.x && y == vox.y && z < vox.z);
     }

     inline static voxel coordinates(const Eigen::Vector3d &point, double voxel_size)
     {
          return {static_cast<int32_t>(std::floor(point.x() / voxel_size)),
                  static_cast<int32_t>(std::floor(point.y() / voxel_size)),
                  static_cast<int32_t>(std::floor(point.z() / voxel_size))};
     }

     int32_t x = 0;
     int32_t y = 0;
     int32_t z = 0;
};

struct voxelBlock
{

     explicit voxelBlock(int num_points_ = 20) : num_points(num_points_) { points.reserve(num_points_); }

     std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d>> points;
     int last_touched_frame = 0;
     size_t replace_cursor = 0;

     bool IsFull() const { return static_cast<size_t>(num_points) <= points.size(); }

     void AddPoint(const Eigen::Vector3d &point, int frame_id = 0)
     {
          assert(static_cast<size_t>(num_points) > points.size());
          points.push_back(point);
          last_touched_frame = frame_id;
     }

     void ReplaceOldest(const Eigen::Vector3d &point, int frame_id)
     {
          if (points.empty())
          {
               return;
          }
          const size_t idx = replace_cursor % points.size();
          points[idx] = point;
          replace_cursor = (idx + 1) % points.size();
          last_touched_frame = frame_id;
     }

     void Touch(int frame_id) { last_touched_frame = frame_id; }

     inline int NumPoints() const { return static_cast<int>(points.size()); }

     inline int Capacity() const { return num_points; }

private:
     int num_points;
};
typedef std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d>> NeighborPoints;
typedef tsl::robin_map<voxel, voxelBlock> voxelHashMap;

namespace std
{

     template <>
     struct hash<voxel>
     {
          std::size_t operator()(const voxel &vox) const
          {
               const size_t kP1 = 73856093;
               const size_t kP2 = 19349669;
               const size_t kP3 = 83492791;
               return (static_cast<std::size_t>(vox.x) * kP1) ^
                      (static_cast<std::size_t>(vox.y) * kP2) ^
                      (static_cast<std::size_t>(vox.z) * kP3);
          }
     };
}

#endif