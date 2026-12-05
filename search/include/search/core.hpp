#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <utility>
#include <vector>
#include <cstring>
#include <functional>
#include <queue>

namespace search_core {

constexpr double PI = 3.14159265358979323846;

struct Waypoint {
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
};

struct Grid {
    int width = 0;
    int height = 0;
    double resolution = 0.0;
    double origin_x = 0.0;
    double origin_y = 0.0;
    double origin_yaw = 0.0;
    std::vector<std::int8_t> cells;
};

struct Person {
    int id = 0;
    int hits = 0;
    double x = 0.0;
    double y = 0.0;
    double last_stamp = 0.0;
    double last_bearing = 0.0;
    double sum_squared_error = 0.0;
};

struct DepthSummary {
    double median_m = 0.0;
    double mad_m = 0.0;
};

inline double distanceSquared(double x1, double y1, double x2, double y2) {
    const double dx = x1 - x2;
    const double dy = y1 - y2;
    return dx * dx + dy * dy;
}

inline double distance(double ax, double ay, double bx, double by) {
    return std::hypot(ax - bx, ay - by);
}

inline double wrap(double angle) {
    const double wrapped = std::atan2(std::sin(angle), std::cos(angle));
    return wrapped <= -PI ? PI : wrapped;
}

inline bool isCellFree(const Grid &grid, int x, int y) {
    if (x < 0 || y < 0 || x >= grid.width || y >= grid.height) return false;
    const auto index = static_cast<std::size_t>(y) * static_cast<std::size_t>(grid.width) +
                       static_cast<std::size_t>(x);
    return index < grid.cells.size() && grid.cells[index] == 0;
}

inline bool cellToWorld(const Grid & grid, int x, int y, double &world_x, double &world_y) {
    if (grid.width <= 0 || grid.height <= 0 || x < 0 || y < 0 || x >= grid.width ||
        y >= grid.height || !std::isfinite(grid.resolution) || grid.resolution <= 0.0 ||
        !std::isfinite(grid.origin_x) || !std::isfinite(grid.origin_y) ||
        !std::isfinite(grid.origin_yaw)) {
        return false;
    }
    const double local_x = (static_cast<double>(x) + 0.5) * grid.resolution;
    const double local_y = (static_cast<double>(y) + 0.5) * grid.resolution;
    const double cos_yaw = std::cos(grid.origin_yaw);
    const double sin_yaw = std::sin(grid.origin_yaw);
    world_x = grid.origin_x + local_x * cos_yaw - local_y * sin_yaw;
    world_y = grid.origin_y + local_x * sin_yaw + local_y * cos_yaw;
    return std::isfinite(world_x) && std::isfinite(world_y);
}

inline std::optional<DepthSummary> summarizeDepth(
    std::vector<double> depths,
    std::size_t minimum_samples,
    double minimum_consensus,
    double maximum_mad) {
    depths.erase(std::remove_if(depths.begin(), depths.end(), [](double value) {
        return !std::isfinite(value) || value <= 0.0;
    }), depths.end());
    if (depths.empty() || depths.size() < minimum_samples ||
        !std::isfinite(minimum_consensus) || minimum_consensus <= 0.0 ||
        minimum_consensus > 1.0 || !std::isfinite(maximum_mad) || maximum_mad < 0.0) {
        return std::nullopt;
    }

    const auto median = [](std::vector<double> values) {
        const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
        std::nth_element(values.begin(), middle, values.end());
        if (values.size() % 2 != 0) return *middle;
        const double upper = *middle;
        const double lower = *std::max_element(values.begin(), middle);
        return (lower + upper) * 0.5;
    };

    const double center = median(depths);
    std::vector<double> deviations;
    deviations.reserve(depths.size());
    for (const double value : depths) deviations.push_back(std::abs(value - center));
    const double mad = median(std::move(deviations));
    if (mad > maximum_mad) return std::nullopt;

    const double inlier_radius = std::max(0.10, 3.0 * mad);
    const auto inliers = std::count_if(depths.begin(), depths.end(), [center, inlier_radius](double value) {
        return std::abs(value - center) <= inlier_radius;
    });
    if (static_cast<double>(inliers) / static_cast<double>(depths.size()) < minimum_consensus) {
        return std::nullopt;
    }
    return DepthSummary{center, mad};
}

inline void projectPixel(
    double u, double v, double depth, double fx, double fy, double cx, double cy,
    double &x, double &y, double &z) {
    x = (u - cx) * depth / fx;
    y = (v - cy) * depth / fy;
    z = depth;
}

inline double positionScatter(const Person &person) {
    if (person.hits <= 1) return 0.0;
    return std::sqrt(std::max(
        0.0, person.sum_squared_error / static_cast<double>(person.hits)));
}

inline bool addObservation(
    std::vector<Person> &people,
    double x, double y, double stamp, double bearing,
    double merge_radius, double frame_separation,
    int &next_id, int &updated_id) {
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(stamp) ||
        !std::isfinite(bearing) || !std::isfinite(merge_radius) || merge_radius <= 0.0 ||
        !std::isfinite(frame_separation) || frame_separation < 0.0) {
        return false;
    }

    const double merge_radius_squared = merge_radius * merge_radius;
    auto nearest = people.end();
    double nearest_distance = merge_radius_squared;
    for (auto it = people.begin(); it != people.end(); ++it) {
        const double distance = distanceSquared(x, y, it->x, it->y);
        if (distance <= nearest_distance) {
            nearest_distance = distance;
            nearest = it;
        }
    }

    if (nearest == people.end()) {
        Person person;
        person.id = next_id++;
        person.hits = 1;
        person.x = x;
        person.y = y;
        person.last_stamp = stamp;
        person.last_bearing = bearing;
        updated_id = person.id;
        people.push_back(person);
        return true;
    }

    if (stamp <= nearest->last_stamp ||
        stamp - nearest->last_stamp < frame_separation) {
        return false;
    }

    ++nearest->hits;
    const double count = static_cast<double>(nearest->hits);
    const double delta_x = x - nearest->x;
    const double delta_y = y - nearest->y;
    nearest->x += delta_x / count;
    nearest->y += delta_y / count;
    nearest->sum_squared_error += delta_x * (x - nearest->x) +
                                  delta_y * (y - nearest->y);
    nearest->last_stamp = stamp;
    nearest->last_bearing = bearing;
    updated_id = nearest->id;
    return true;
}

}  // namespace search_core