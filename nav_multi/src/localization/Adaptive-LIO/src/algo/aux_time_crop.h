#pragma once
#include <algorithm>
#include <cmath>
#include <vector>
namespace zjloc {
template<class Point>
void RemoveNonFinitePoints(std::vector<Point>& points) {
    points.erase(std::remove_if(points.begin(), points.end(), [](const Point& point) {
        return !std::isfinite(point.timestamp) || !point.raw_point.allFinite();
    }), points.end());
}

template<class Point>
void SortFinitePoints(std::vector<Point>& points) {
    RemoveNonFinitePoints(points);
    std::stable_sort(points.begin(), points.end(), [](const Point& a, const Point& b) {
        return a.timestamp < b.timestamp;
    });
}
// The packet is sorted by timestamp. In [begin, end), expired points are
// consumed and future points remain. The earlier window owns any overlap.
template<class Point>
void CropAuxPoints(const std::vector<Point>& points, size_t& cursor,
                   double begin, double end, double offset, std::vector<Point>& out) {
    if (cursor >= points.size()) {
        return;
    }

    const auto before = [offset](const Point& point, double boundary) {
        return !(point.timestamp + offset >= boundary);
    };
    const auto first_unread = points.begin() + cursor;
    const auto first_future = std::lower_bound(first_unread, points.end(), end, before);
    const auto first_in_window = std::lower_bound(first_unread, first_future, begin, before);
    if (first_in_window != first_future) {
        const auto previous_size = out.size();
        out.insert(out.end(), first_in_window, first_future);
        for (auto point = out.begin() + previous_size; point != out.end(); ++point) {
            point->timestamp += offset;
        }
    }
    cursor = first_future - points.begin();
}
} // namespace zjloc
