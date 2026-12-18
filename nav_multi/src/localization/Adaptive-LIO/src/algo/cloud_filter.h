#pragma once

#include "common/eigen_types.h"
#include "tools/point_types.h"

#include <cmath>
#include <cstdint>
#include <tsl/robin_map.h>

namespace zjloc {

struct OutputCloudFilterOptions {
    float max_z_filter = 1.5f;
    float min_z_filter = -1.0f;
    float space_down_sample = 0.05f;
    bool enable_body_filter = false;
    bool enable_pre_registration_body_filter = true;
    bool body_filter_in_base_frame = true;
    float body_filter_x_min = -0.42f;
    float body_filter_x_max = 0.42f;
    float body_filter_y_min = -0.42f;
    float body_filter_y_max = 0.42f;
    float body_filter_z_min = -0.25f;
    float body_filter_z_max = 0.45f;
};

inline bool IsPointInsideBodyBox(const Vec3d& p_ref, const OutputCloudFilterOptions& opt) {
    return p_ref.x() >= opt.body_filter_x_min && p_ref.x() <= opt.body_filter_x_max &&
           p_ref.y() >= opt.body_filter_y_min && p_ref.y() <= opt.body_filter_y_max &&
           p_ref.z() >= opt.body_filter_z_min && p_ref.z() <= opt.body_filter_z_max;
}

inline void FilterOutputCloudInPlace(
    pcl::PointCloud<pcl::PointXYZI>& cloud,
    const SE3& pose_aft_world,
    const SE3& T_aft_base_inv,
    const OutputCloudFilterOptions& opt) {
    const SE3 world_to_ref = opt.body_filter_in_base_frame
        ? (T_aft_base_inv * pose_aft_world.inverse())
        : pose_aft_world.inverse();
    const Mat3d R = world_to_ref.rotationMatrix();
    const Vec3d t = world_to_ref.translation();
    size_t write_idx = 0;
    for (size_t i = 0; i < cloud.points.size(); ++i) {
        const auto& pt = cloud.points[i];
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
            continue;
        }
        if (pt.z < opt.min_z_filter || pt.z > opt.max_z_filter) {
            continue;
        }
        if (opt.enable_body_filter) {
            const Vec3d p_ref = R * Vec3d(pt.x, pt.y, pt.z) + t;
            if (IsPointInsideBodyBox(p_ref, opt)) {
                continue;
            }
        }
        if (write_idx != i) {
            cloud.points[write_idx] = pt;
        }
        ++write_idx;
    }
    cloud.points.resize(write_idx);
    cloud.width = static_cast<uint32_t>(write_idx);
    cloud.height = 1;
    cloud.is_dense = true;
}

// 64-bit integer-keyed hash voxel centroid downsampler.
// Immune to pcl::VoxelGrid's 32-bit bounding-box index overflow at small leaf
// sizes (e.g. 1-5cm over >40m spans) and uses O(occupied voxels) memory.
inline CloudPtr DownsampleCloudHash64(const pcl::PointCloud<pcl::PointXYZI>& input, double leaf_size) {
    CloudPtr output(new pcl::PointCloud<pcl::PointXYZI>());
    if (input.points.empty()) {
        output->width = 0;
        output->height = 1;
        output->is_dense = true;
        return output;
    }

    if (!std::isfinite(leaf_size) || leaf_size <= 0.0) {
        output->points.reserve(input.points.size());
        for (const auto& pt : input.points) {
            if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z)) {
                output->points.push_back(pt);
            }
        }
        output->width = static_cast<uint32_t>(output->points.size());
        output->height = 1;
        output->is_dense = true;
        return output;
    }

    struct VoxelKey64 {
        int64_t x = 0;
        int64_t y = 0;
        int64_t z = 0;
        bool operator==(const VoxelKey64& o) const { return x == o.x && y == o.y && z == o.z; }
    };

    struct VoxelKey64Hash {
        static uint64_t Mix(uint64_t v) {
            v += 0x9e3779b97f4a7c15ULL;
            v = (v ^ (v >> 30)) * 0xbf58476d1ce4e5b9ULL;
            v = (v ^ (v >> 27)) * 0x94d049bb133111ebULL;
            return v ^ (v >> 31);
        }
        size_t operator()(const VoxelKey64& k) const {
            const uint64_t hx = Mix(static_cast<uint64_t>(k.x));
            const uint64_t hy = Mix(static_cast<uint64_t>(k.y) ^ 0x517cc1b727220a95ULL);
            const uint64_t hz = Mix(static_cast<uint64_t>(k.z) ^ 0x94d049bb133111ebULL);
            return static_cast<size_t>(hx ^ (hy + 0x9e3779b97f4a7c15ULL + (hx << 6) + (hx >> 2)) ^ hz);
        }
    };

    struct Accum {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        double intensity = 0.0;
        uint32_t count = 0;
    };

    tsl::robin_map<VoxelKey64, Accum, VoxelKey64Hash> grid;
    grid.reserve(input.points.size() / 2 + 16);

    const double inv_leaf = 1.0 / leaf_size;
    constexpr double kMaxCoord = 1e15;
    for (const auto& pt : input.points) {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
            continue;
        }
        const double sx = static_cast<double>(pt.x) * inv_leaf;
        const double sy = static_cast<double>(pt.y) * inv_leaf;
        const double sz = static_cast<double>(pt.z) * inv_leaf;
        if (std::abs(sx) > kMaxCoord || std::abs(sy) > kMaxCoord || std::abs(sz) > kMaxCoord) {
            continue;
        }
        const VoxelKey64 key{
            static_cast<int64_t>(std::floor(sx)),
            static_cast<int64_t>(std::floor(sy)),
            static_cast<int64_t>(std::floor(sz))};
        auto& acc = grid[key];
        acc.x += static_cast<double>(pt.x);
        acc.y += static_cast<double>(pt.y);
        acc.z += static_cast<double>(pt.z);
        acc.intensity += std::isfinite(pt.intensity) ? static_cast<double>(pt.intensity) : 0.0;
        ++acc.count;
    }

    output->points.reserve(grid.size());
    for (const auto& entry : grid) {
        const auto& acc = entry.second;
        const double inv_n = 1.0 / static_cast<double>(acc.count);
        pcl::PointXYZI out_pt;
        out_pt.x = static_cast<float>(acc.x * inv_n);
        out_pt.y = static_cast<float>(acc.y * inv_n);
        out_pt.z = static_cast<float>(acc.z * inv_n);
        out_pt.intensity = static_cast<float>(acc.intensity * inv_n);
        output->points.push_back(out_pt);
    }
    output->width = static_cast<uint32_t>(output->points.size());
    output->height = 1;
    output->is_dense = true;
    return output;
}

}  // namespace zjloc
