#include "common/utility.h"

#include <algorithm>
#include <iostream>
#include <random>
#include <stdexcept>

namespace {

void Check(bool ok, const char* message) {
    if (!ok) {
        throw std::runtime_error(message);
    }
}

std::vector<point3D> MakeFrame(size_t count) {
    std::vector<point3D> frame(count);
    for (size_t i = 0; i < count; ++i) {
        // Give adjacent points some shared voxels and vary insertion order.
        const size_t cell_index = i - (i % 4 == 1);
        const int cell = static_cast<int>((cell_index * 281) % 701) - 350;
        auto& point = frame[i];
        point.point = Eigen::Vector3d(cell + 0.253 + (i % 4) * 0.001, cell % 13, cell % 5);
        point.raw_point = Eigen::Vector3d(i, 1.0, -2.0);
        point.end_point = point.raw_point / 2.0;
        point.relative_time = i * 1e-5;
        point.alpha_time = point.relative_time / 0.1;
        point.timestamp = 10.0 + point.relative_time;
        point.timespan = 0.1;
        point.intensity = i % 256;
        point.ring = static_cast<int>(i % 4);
        point.lid = static_cast<int>(i % 2);
    }
    return frame;
}

// Baseline used full points as hash-table values and emitted them in bucket order.
std::vector<point3D> LegacySample(const std::vector<point3D>& frame, double voxel_size) {
    tsl::robin_map<voxel, point3D> grid;
    grid.reserve(frame.size() / 4);
    for (const auto& point : frame) {
        const voxel key = voxel::coordinates(point.point, voxel_size);
        if (grid.find(key) == grid.end()) {
            grid[key] = point;
        }
    }
    std::vector<point3D> result;
    result.reserve(grid.size());
    for (const auto& entry : grid) {
        result.push_back(entry.second);
    }
    return result;
}

void CheckSameFrame(const std::vector<point3D>& actual, const std::vector<point3D>& expected) {
    Check(actual.size() == expected.size(), "unexpected number of occupied voxels");
    for (size_t i = 0; i < expected.size(); ++i) {
        const auto& a = actual[i];
        const auto& b = expected[i];
        Check(a.point == b.point && a.raw_point == b.raw_point && a.end_point == b.end_point,
              "wrong voxel representative or output order");
        Check(a.timestamp == b.timestamp && a.relative_time == b.relative_time &&
              a.alpha_time == b.alpha_time && a.timespan == b.timespan &&
              a.intensity == b.intensity && a.ring == b.ring && a.lid == b.lid,
              "representative metadata changed");
    }
}

}  // namespace

int main() {
    try {
        // Larger frames exercise hash collisions and growth after the initial reserve.
        for (size_t count : {0, 1, 2, 3, 8, 997, 4097}) {
            const auto input = MakeFrame(count);
            for (double voxel_size : {0.01, 0.02, 0.1, 1.0}) {
                const auto expected = LegacySample(input, voxel_size);
                auto actual = input;
                sub_sample_frame(actual, voxel_size);
                CheckSameFrame(actual, expected);

                auto shuffled = input;
                std::mt19937_64 rng(0);
                std::shuffle(shuffled.begin(), shuffled.end(), rng);
                const auto expected_random = LegacySample(shuffled, voxel_size);
                actual = input;
                random_voxel_sampling(actual, voxel_size);
                CheckSameFrame(actual, expected_random);
            }
        }

        std::cout << "PASS indexed voxel sampling: ordered and seeded shuffled results match legacy\n";
    } catch (const std::exception& e) {
        std::cerr << "FAIL " << e.what() << '\n';
        return 1;
    }
}
