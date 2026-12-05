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

/**
 * Geometry, depth statistics and track association for the warehouse search.
 * Nothing here depends on ROS, so test/test_core.cpp builds against this
 * header alone; the nodes convert ROS messages into these structs.
 */
namespace search_core {

constexpr double PI = 3.14159265358979323846;

/**
 * A goal in the map frame. The yaw only sets the heading on arrival: the
 * search spins a full turn at every waypoint, so it decides where the scan
 * starts, not what it covers.
 */
struct Waypoint {
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
};

/**
 * A ROS-free copy of nav_msgs/OccupancyGrid. data is row-major, width cells
 * per row, holding occupancy 0-100 or -1 for unknown. The origin is the
 * map-frame pose of the corner of cell (0, 0), not its center.
 */
struct Grid {
    int width = 0;
    int height = 0;
    double resolution = 0.0;
    double origin_x = 0.0;
    double origin_y = 0.0;
    double origin_yaw = 0.0;
    std::vector<std::int8_t> cells;
};

/**
 * One tracked person, assumed to be standing still. x and y are the running
 * mean of every accepted map-frame observation, and sum_squared_error is the
 * matching Welford accumulator behind positionScatter(). last_stamp is an
 * image stamp in seconds, not wall-clock time. last_bearing is the map-frame
 * direction from the camera at the last hit; nothing reads it yet.
 */
struct Person {
    int id = 0;
    int hits = 0;
    double x = 0.0;
    double y = 0.0;
    double last_stamp = 0.0;
    double last_bearing = 0.0;
    double sum_squared_error = 0.0;
};

/** Median depth and its median absolute deviation (MAD), both in meters. */
struct DepthSummary {
    double median_m = 0.0;
    double mad_m = 0.0;
};

inline double distanceSquared(double x1, double y1, double x2, double y2) {
    const double dx = x1 - x2;
    const double dy = y1 - y2;
    return dx * dx + dy * dy;
}

/**
 * Only cells marked exactly 0 count as free. Unknown (-1), any nonzero
 * occupancy, off-grid indices and cells past the end of a short data array
 * are all treated as blocked, so suggestions never land in space the map
 * knows nothing about.
 */
inline bool isCellFree(const Grid &grid, int x, int y) {
    if (x < 0 || y < 0 || x >= grid.width || y >= grid.height) return false;
    const auto index = static_cast<std::size_t>(y) * static_cast<std::size_t>(grid.width) +
                       static_cast<std::size_t>(x);
    return index < grid.cells.size() && grid.cells[index] == 0;
}

/**
 * Converts a cell to the map-frame position of its center, applying the
 * grid's origin yaw. Returns false for an off-grid cell, malformed grid
 * metadata or a non-finite result; the outputs are then meaningless.
 */
inline bool cellToWorld(const Grid &grid, int x, int y, double &world_x, double &world_y) {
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

/**
 * Reduces the depth samples from one image patch to a single robust value,
 * or nullopt when the patch is not trustworthy. Missing depth (zero, NaN,
 * inf) is dropped first. The patch is then rejected if too few samples are
 * left, if their MAD exceeds maximum_mad (the patch mixes the person with the
 * background behind them), or if fewer than minimum_consensus of them lie
 * near the median. Bad thresholds also give nullopt rather than throwing, so
 * callers have a single failure path.
 */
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
        // nth_element leaves every smaller value before middle, unsorted, so
        // the lower of the two middle values is the largest of those.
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

    // The 10 cm floor keeps a very tight distribution (noise-free simulated
    // depth, for example) from failing consensus over millimeter differences.
    const double inlier_radius = std::max(0.10, 3.0 * mad);
    const auto inliers = std::count_if(depths.begin(), depths.end(), [center, inlier_radius](double value) {
        return std::abs(value - center) <= inlier_radius;
    });
    if (static_cast<double>(inliers) / static_cast<double>(depths.size()) < minimum_consensus) {
        return std::nullopt;
    }
    return DepthSummary{center, mad};
}

/**
 * Back-projects pixel (u, v) through a pinhole camera into the optical frame
 * (x right, y down, z forward). depth is distance along the optical axis, as
 * ROS depth images store it, not along the ray. Lens distortion is ignored,
 * so the intrinsics must come from a rectified image.
 */
inline void projectPixel(
    double u, double v, double depth, double fx, double fy, double cx, double cy,
    double &x, double &y, double &z) {
    x = (u - cx) * depth / fx;
    y = (v - cy) * depth / fy;
    z = depth;
}

/**
 * Root-mean-square distance of a track's observations from its mean, in
 * meters. A large value points to a moving person, noisy depth, or two people
 * merged into one track. Zero until the second hit.
 */
inline double positionScatter(const Person &person) {
    if (person.hits <= 1) return 0.0;
    return std::sqrt(std::max(
        0.0, person.sum_squared_error / static_cast<double>(person.hits)));
}

/**
 * Associates a map-frame observation with the nearest track within
 * merge_radius, or starts a new track. Returns false when nothing was
 * recorded: invalid input, or a stamp that is not at least frame_separation
 * newer than that track's last hit. That rule makes hits count separate
 * moments, so one burst of frames cannot confirm a person on its own.
 *
 * There is no motion model and tracks never expire. Two people closer than
 * merge_radius become one track, and the second of them in the same image is
 * dropped by the stamp check.
 */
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

    // Welford's update: running mean plus sum of squared deviations, so the
    // scatter needs no stored history.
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