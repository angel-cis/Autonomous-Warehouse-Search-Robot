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
 * Grid geometry, depth reading and statistics, coverage planning and person
 * tracking for the warehouse search. Nothing here depends on ROS, so
 * test/test_core.cpp builds against this header alone; the nodes convert ROS
 * messages into these structs.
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
 * A ROS-free copy of nav_msgs/OccupancyGrid. cells is row-major, width cells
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
 * mean of every accepted map-frame observation, and m2_x and m2_y are the
 * matching per-axis Welford sums of squared deviations behind
 * positionScatter(). last_stamp is an image stamp in seconds, not wall-clock
 * time, and is -1 until the first hit.
 */
struct Person {
    int id = 0;
    double x = 0.0;
    double y = 0.0;
    int hits = 0;
    double last_stamp = -1.0;
    double m2_x = 0.0;
    double m2_y = 0.0;
};

/**
 * Median depth and its median absolute deviation (MAD), both in meters, plus
 * inlier_fraction: the share of samples (0 to 1) that summarizeDepth()
 * counted as near the median.
 */
struct DepthConsensus {
    double median_m = 0.0;
    double mad_m = 0.0;
    double inlier_fraction = 0.0;
};

/**
 * Squared Euclidean distance, for comparing against a squared radius without
 * taking a square root.
 */
inline double distanceSquared(double x1, double y1, double x2, double y2) {
    const double dx = x1 - x2;
    const double dy = y1 - y2;
    return dx * dx + dy * dy;
}

inline double distance(double ax, double ay, double bx, double by) {
    return std::hypot(ax - bx, ay - by);
}

/**
 * Wraps an angle into (-PI, PI]. atan2 alone can return either -PI or PI for
 * the same heading, so -PI is folded onto PI
 */
inline double wrap(double angle) {
    const double wrapped = std::atan2(std::sin(angle), std::cos(angle));
    return wrapped <= -PI ? PI : wrapped;
}

/**
 * Only cells marked exactly 0 count as free. Unknown (-1), any nonzero
 * occupancy, off-grid indices and cells past the end of a short data array
 * are all treated as blocked, so suggestions never land in space the map
 * knows nothing about.
 */
inline bool isCellFree(const Grid &grid, int x, int y) {
    if (x < 0 || y < 0 || x >= grid.width || y >= grid.height) return false;
    const auto index = static_cast<std::size_t>(y) * static_cast<std::size_t>(grid.width) + static_cast<std::size_t>(x);
    return index < grid.cells.size() && grid.cells[index] == 0;
}

/**
 * The inverse of cellToWorld(): finds the cell containing a map-frame point,
 * undoing the grid's origin yaw. Returns false, leaving cx and cy untouched,
 * for a point off the grid or bad metadata. The bounds test is written as a
 * negation so that a NaN from a non-finite origin fails it too.
 */
inline bool worldToCell(const Grid &grid, double x, double y, int &cx, int &cy) {
    if (!std::isfinite(grid.resolution) || grid.resolution <= 0.0 || grid.width <= 0 || grid.height <= 0 || !std::isfinite(x) || !std::isfinite(y)) {
        return false;
    }
    const double dx = x - grid.origin_x;
    const double dy = y - grid.origin_y;
    const double c = std::cos(grid.origin_yaw);
    const double s = std::sin(grid.origin_yaw);

    const double fx = (c * dx + s * dy) / grid.resolution;
    const double fy = (-s * dx + c * dy) / grid.resolution;

    if (!(fx >= 0.0 && fy >= 0.0 && fx < grid.width && fy < grid.height)) {
        return false;
    }
    cx = static_cast<int>(fx);
    cy = static_cast<int>(fy);
    return true;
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
 * Whether a map-frame point lies in a known cell below occupied_threshold.
 * This is looser than isCellFree(), which accepts only cells marked exactly
 * 0: here a cell at 30, say, counts as free. Unknown (-1) cells and points
 * off the grid never do.
 */
inline bool knownFree(const Grid &grid, double x, double y, int occupied_threshold = 50) {
    int cx = 0;
    int cy = 0;
    if (!worldToCell(grid, x, y, cx, cy)) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(cy) * grid.width + cx;
    return index < grid.cells.size() && grid.cells[index] >= 0 && grid.cells[index] < occupied_threshold;
}

/**
 * Whether a robot of the given radius fits at (x, y): the center and 16
 * points on the rim must all be knownFree(). Only those 17 points are tested,
 * so an obstacle lying wholly inside the disc, or narrower than the gap
 * between rim points (about 9 cm at a 0.22 m radius), is missed.
 */
inline bool clearRobot(const Grid &grid, double x, double y, double radius) {
    if (!knownFree(grid, x, y)) {
        return false;
    }
    constexpr int kRimSamples = 16;
    for (int i = 0; i < kRimSamples; ++i) {
        const double a = 2 * PI * i / kRimSamples;
        if (!knownFree(grid, x + radius * std::cos(a), y + radius * std::sin(a))) {
            return false;
        }
    }
    return true;
}

/**
 * Whether every point along the segment, sampled each half cell, is
 * knownFree(). Unknown space blocks sight just as obstacles do, and both
 * ends must be free. Sampling rather than walking cells exactly means a line
 * that only clips the corner of an occupied cell can pass.
 */
inline bool lineOfSight(const Grid &grid, double x0, double y0, double x1, double y1) {
    if (grid.resolution <= 0.0 || !std::isfinite(x0) || !std::isfinite(y0) || !std::isfinite(x1) || !std::isfinite(y1)) {
        return false;
    }
    const double length = distance(x0, y0, x1, y1);
    const int steps = std::max(1, static_cast<int>(std::ceil(length / (0.5 * grid.resolution))));
    for (int i = 0; i <= steps; ++i) {
        const double t = static_cast<double>(i) / steps;
        if (!knownFree(grid, x0 + t * (x1 - x0), y0 + t * (y1 - y0))) {
            return false;
        }
    }
    return true;
}

/**
 * Whether the target's bearing falls within half_fov_radians of any of
 * `views` camera headings taken step_radians apart, starting at the
 * waypoint's yaw. Range and occlusion are not checked here.
 */
inline bool inScanningFov(const Waypoint &waypoint, double target_x, double target_y, int views, double step_radians, double half_fov_radians) {
    const double direction = std::atan2(target_y - waypoint.y, target_x - waypoint.x);
    for (int i = 0; i < views; ++i) {
        if (std::abs(wrap(direction - (waypoint.yaw + i * step_radians))) <= half_fov_radians) {
            return true;
        }
    }
    return false;
}

/**
 * Marks which known-free cells (below 50) some stop can see: within range_m,
 * inside one of its scan headings (see inScanningFov()) and in line of
 * sight. The result is in occupancy-grid values: 100 for seen, 0 for free but
 * unseen, -1 for everything else. fraction receives the seen share of free
 * cells, or 0 for a map with none.
 */
inline std::vector<int8_t> coverage(const Grid &grid, const std::vector<Waypoint> &stops, double range_m, int views, double step_radians, double half_fov_radians, double & fraction) {
    std::vector<int8_t> result(grid.cells.size(), -1);
    std::size_t seen = 0;
    std::size_t free_count = 0;
    for (int cy = 0; cy < grid.height; ++cy) {
        for (int cx = 0; cx < grid.width; ++cx) {
            const std::size_t index = static_cast<std::size_t>(cy) * grid.width + cx;
            if (index >= grid.cells.size() || grid.cells[index] < 0 || grid.cells[index] >= 50) {
                continue;
            }
            ++free_count;
            double x = 0.0;
            double y = 0.0;
            cellToWorld(grid, cx, cy, x, y);
            bool visible = false;
            for (const auto & w : stops) {
                if (distance(x, y, w.x, w.y) > range_m) {
                    continue;
                }
                if (!inScanningFov(w, x, y, views, step_radians, half_fov_radians)) {
                    continue;
                }
                if (lineOfSight(grid, w.x, w.y, x, y)) {
                    visible = true;
                    break;
                }
            }
            result[index] = visible ? 100 : 0;
            if (visible) {
                ++seen;
            }
        }
    }
    fraction = free_count ? static_cast<double>(seen) / static_cast<double>(free_count) : 0.0;
    return result;
}

/**
 * A non-owning, ROS-free view of a depth image; data must outlive it.
 * float32 selects 32FC1 (meters) over 16UC1 (millimeters), and big_endian is
 * the image's byte order, not the host's.
 */
struct DepthImageView {
    const uint8_t *data = nullptr;
    std::size_t size = 0;
    int width = 0;
    int height = 0;
    std::size_t step = 0;
    bool float32 = true;
    bool big_endian = false;
};

/**
 * Detects the host's byte order at run time from the first byte of a known
 * 16-bit value. C++17 has no std::endian; that arrived in C++20.
 */
inline bool hostIsBigEndian() {
    const uint16_t probe = 0x0102;
    uint8_t first = 0;
    std::memcpy(&first, &probe, 1);
    return first == 0x01;
}

/**
 * Reads one depth pixel in meters, converting 16-bit millimeters and fixing
 * byte order. Returns false for a pixel off the image, a view whose step or
 * size cannot hold it, or missing depth (zero, NaN, inf).
 */
inline bool readDepthMeters(const DepthImageView &view, int u, int v, double &depth_m) {
    if (!view.data || view.size == 0 || view.width <= 0 || view.height <= 0 || view.step < static_cast<std::size_t>(view.width) * (view.float32 ? 4 : 2)) {
        return false;
    }
    if (u < 0 || v < 0 || u >= view.width || v >= view.height) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(v) * view.step + static_cast<std::size_t>(u) * (view.float32 ? 4 : 2);
    if (index + (view.float32 ? 4 : 2) > view.size) {
        return false;
    }
    if (view.float32) {
        float value = 0.0f;
        std::memcpy(&value, view.data + index, sizeof(float));
        if (view.big_endian != hostIsBigEndian()) {
            uint8_t *bytes = reinterpret_cast<uint8_t *>(&value);
            std::reverse(bytes, bytes + sizeof(float));
        }
        depth_m = static_cast<double>(value);
    } else {
        uint16_t value = 0;
        std::memcpy(&value, view.data + index, sizeof(uint16_t));
        if (view.big_endian != hostIsBigEndian()) {
            uint8_t *bytes = reinterpret_cast<uint8_t *>(&value);
            std::reverse(bytes, bytes + sizeof(uint16_t));
        }
        depth_m = static_cast<double>(value) / 1000.0;
    }
    return std::isfinite(depth_m) && depth_m > 0.0;
}

/**
 * Reduces the depth samples from one image patch to a single robust value,
 * or nullopt when the patch is not trustworthy. Missing depth (zero, NaN,
 * inf) is dropped first. The patch is then rejected if too few samples are
 * left, if their MAD exceeds maximum_mad_m (the patch mixes the person with
 * the background behind them), or if fewer than minimum_consensus of them lie
 * near the median. Bad thresholds also give nullopt rather than throwing, so
 * callers have a single failure path.
 */
inline std::optional<DepthConsensus> summarizeDepth(
    std::vector<double> depths,
    std::size_t minimum_samples = 15,
    double absolute_tolerance = 0.22,
    double relative_tolerance = 0.10,
    double minimum_consensus = 0.60,
    double maximum_mad_m = 0.35) {
    depths.erase(std::remove_if(depths.begin(), depths.end(), [](double value) {
        return !std::isfinite(value) || value <= 0.0;
    }), depths.end());
    if (depths.empty() || depths.size() < minimum_samples || minimum_samples == 0 ||
        !std::isfinite(absolute_tolerance) || absolute_tolerance < 0.0 ||
        !std::isfinite(relative_tolerance) || relative_tolerance < 0.0 ||
        !std::isfinite(minimum_consensus) || minimum_consensus <= 0.0 ||
        minimum_consensus > 1.0 || !std::isfinite(maximum_mad_m) || maximum_mad_m < 0.0) {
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
    if (mad > maximum_mad_m) return std::nullopt;

    // "Near" means within max(absolute_tolerance, relative_tolerance x median).
    // The absolute floor sets the band up close; past 2.2 m with the default
    // values the relative term takes over, widening the band as depth noise
    // grows with range.
    const double inlier_radius = std::max(absolute_tolerance, relative_tolerance * center);
    const auto inliers = std::count_if(depths.begin(), depths.end(), [center, inlier_radius](double value) {
        return std::abs(value - center) <= inlier_radius;
    });

    const double fraction = static_cast<double>(inliers) / static_cast<double>(depths.size());
    if (fraction < minimum_consensus) return std::nullopt;

    return DepthConsensus{center, mad, fraction};
}

/** A detector bounding box in pixels: its center and full width and height. */
struct PixelBox {
    double cx;
    double cy;
    double w;
    double h;
};

/**
 * Settings for torsoDepth(). half_width and half_height are fractions of the
 * box on each side of its center, so 0.23 and 0.17 sample its central
 * 46% x 34%. min_samples, min_consensus and max_mad_m pass through to
 * summarizeDepth(); its inlier tolerances are fixed at 0.22 m and 10% inside
 * torsoDepth().
 */
struct TorsoDepthOptions
{
    double min_depth_m = 0.35;
    double max_depth_m = 8.0;
    double half_width = 0.23;
    double half_height = 0.17;
    int samples_per_side = 22;
    std::size_t min_samples = 15;
    double min_valid_fraction = 0.25;
    double min_consensus = 0.60;
    double max_mad_m = 0.35;
};

/**
 * Robust depth of the person in a detection box, or nullopt. Samples only the
 * middle of the box, so the readings land on the body rather than the
 * background around it, on a grid of roughly samples_per_side points a side
 * whatever the box size. Readings outside [min_depth_m, max_depth_m] count as
 * missing. Boxes under 8 px a side, too few readings, or too small a share of
 * valid ones give nullopt before summarizeDepth() is asked.
 */
inline std::optional<double> torsoDepth(const DepthImageView & im, const PixelBox & box, const TorsoDepthOptions & o) {
    if(!std::isfinite(box.cx) || !std::isfinite(box.cy) || !std::isfinite(box.w) || !std::isfinite(box.h) || box.w < 8 || box.h < 8 || im.width <= 0 || im.height <= 0){
        return std::nullopt;
    }
    const double max_u = im.width - 1;
    const double max_v = im.height - 1;
    const int u0 = static_cast<int>(std::clamp(std::floor(box.cx - o.half_width * box.w), 0.0, max_u));
    const int u1 = static_cast<int>(std::clamp(std::ceil(box.cx + o.half_width * box.w), 0.0, max_u));
    const int v0 = static_cast<int>(std::clamp(std::floor(box.cy - o.half_height * box.h), 0.0, max_v));
    const int v1 = static_cast<int>(std::clamp(std::ceil(box.cy + o.half_height * box.h), 0.0, max_v));
    if (u1 <= u0 || v1 <= v0) {
        return std::nullopt;
    }
    const int per_side = std::max(1, o.samples_per_side);
    const int step_u = std::max(1, (u1 - u0) / per_side);
    const int step_v = std::max(1, (v1 - v0) / per_side);
    std::vector<double> depths;
    int checked = 0;
    for (int v = v0; v <= v1; v += step_v) {
        for (int u = u0; u <= u1; u += step_u) {
            ++checked;
            double d = 0;
            if (readDepthMeters(im, u, v, d) && d >= o.min_depth_m && d <= o.max_depth_m) {
                depths.push_back(d);
            }
        }
    }
    if (depths.size() < o.min_samples || static_cast<double>(depths.size()) / std::max(1, checked) < o.min_valid_fraction) {
        return std::nullopt;
    }
    const auto summary = summarizeDepth(std::move(depths), o.min_samples, 0.22, 0.1, o.min_consensus, o.max_mad_m);
    if (!summary) {
        return std::nullopt;
    }
    return summary->median_m;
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
 * Spread of a track's observations around its mean, in meters: the root of
 * the x and y sample variances added together. Dividing by hits - 1 rather
 * than hits makes it read a little larger than the plain RMS distance from
 * the mean when there are few hits. A large value points to a moving person,
 * noisy depth, or two people merged into one track. Zero until the second
 * hit.
 */
inline double positionScatter(const Person &person) {
    if (person.hits < 2) return 0.0;
    return std::sqrt(std::max(
        0.0, (person.m2_x + person.m2_y) / (person.hits - 1)));
}

/**
 * 1 for each cell where a robot of radius_m fits at the cell's center (see
 * clearRobot()), 0 elsewhere, in the same order as grid.cells.
 */
inline std::vector<char> traversableMask(const Grid & grid, double radius_m){
    std::vector<char>mask(grid.cells.size(), 0);
    for (int cy = 0; cy < grid.height; ++cy) {
        for (int cx = 0; cx < grid.width; ++cx) {
            double x = 0;
            double y = 0;
            const std::size_t index = static_cast<std::size_t>(cy) * grid.width + cx;
            if (index >= mask.size() || !cellToWorld(grid, cx, cy, x, y)) {
                continue;
            }
            mask[index] = clearRobot(grid, x, y, radius_m) ? 1 : 0;
        }
    }
    return mask;
}

/**
 * Shortest driving distance in meters from (x, y) to every cell, by Dijkstra
 * over 8-connected traversable cells. Unreachable cells are infinite, and so
 * is every cell if (x, y) is off the grid or traversable does not match it.
 * The start cell is expanded even if it is not traversable itself, so a start
 * close to a shelf still reaches open space. A diagonal step is allowed
 * between two blocked cells, so a path can cut a corner the robot could not.
 */
inline std::vector<double> drivingField (const Grid & grid, const std::vector<char> & traversable, double x, double y) {
    constexpr double kInf = std::numeric_limits<double>::infinity();
    std::vector<double> dist(grid.cells.size(), kInf);
    int sx = 0;
    int sy = 0;
    if (traversable.size() != grid.cells.size() || !worldToCell(grid, x, y, sx, sy)) {
        return dist;
    }
    using Entry = std::pair<double, std::size_t>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
    const std::size_t start = static_cast<std::size_t>(sy) * grid.width + sx;
    if (start >= dist.size()) {
        return dist;
    }
    dist[start] = 0.0;
    open.push({0.0, start});
    constexpr int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    constexpr int kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    const double diagonal = std::sqrt(2.0) * grid.resolution;
    while (!open.empty()) {
        const auto [d, index] = open.top();
        open.pop();
        if (d > dist[index]) {
            continue;
        }
        const int cx = static_cast<int>(index % grid.width);
        const int cy = static_cast<int>(index / grid.width);
        for (int k = 0; k < 8; ++k) {
            const int nx = cx + kDx[k];
            const int ny = cy + kDy[k];
            if (nx < 0 || ny < 0 || nx >= grid.width || ny >= grid.height){
                continue;
            }
            const std::size_t next = static_cast<std::size_t>(ny) * grid.width + nx;
            const double nd = d + (k < 4 ? grid.resolution : diagonal);
            if (next < traversable.size() && traversable[next] && nd < dist[next]) {
                dist [next] = nd;
                open.push({nd, next});
            }
        }
    }
    return dist;
}

/**
 * Length of the closed tour that leaves point 0, visits `order` and returns
 * to point 0, read from the distance matrix d.
 */
inline double tourLength(const std::vector<std::vector<double>> & d, const std::vector<int> & order) {
    double length = 0.0;
    int at = 0;
    for (int stop : order) {
        length += d[at][stop];
        at = stop;
    }
    return length + d[at][0];
}

/**
 * Orders points 1..n of the distance matrix d into a short closed tour from
 * and back to point 0: nearest neighbor first, then 2-opt until no segment
 * reversal shortens it. Returns the visiting order without point 0. This is a
 * heuristic, not the optimal tour, and 2-opt assumes d is symmetric.
 */
inline std::vector<int> orderTour(const std::vector<std::vector<double>> & d) {
    const int n = static_cast<int>(d.size()) - 1;
    std::vector<int> order;
    std::vector<char> used(d.size(), 0);
    int at = 0;
    for (int k = 0; k < n; ++k) {
        int best = -1;
        for (int i = 1; i <= n; ++i) {
            if (!used[i] && (best < 0 || d[at][i] < d[at][best])) {
                best = i;
            }
        }
        used[best] = 1;
        order.push_back(best);
        at = best;
    }
    for (bool improved = true; improved; ) {
        improved = false;
        for (std::size_t i = 0; i + 1 < order.size(); ++i){
            for (std::size_t j = i + 1; j < order.size(); ++j){
                const int a = i > 0 ? order[i - 1] : 0;
                const int b = order[i];
                const int c = order[j];
                const int e = j + 1 < order.size() ? order[j + 1] : 0;
                if (d[a][c] + d[b][e] < d[a][b] + d[c][e] - 1e-9) {
                    std::reverse( order.begin() + static_cast<std::ptrdiff_t>(i), order.begin() + static_cast<std::ptrdiff_t>(j) + 1);
                    improved = true;
                }
            }
        }
    }
    return order;
}

/**
 * Settings for planViewpoints(). range_m is how far the camera is trusted to
 * detect a person. robot_radius_m decides where the robot can drive, and the
 * larger clearance_m how much free space a waypoint needs around it.
 * sample_spacing_m sets how finely free space is sampled for coverage.
 * Planning stops once target_fraction of the samples are seen or at
 * max_waypoints.
 */
struct PlannerOptions {
    double range_m = 5.0;
    double clearance_m = 0.32;
    double robot_radius_m = 0.22;
    double sample_spacing_m = 0.30;
    double target_fraction = 0.95;
    int max_waypoints = 40;
};

/**
 * route is in visiting order and leaves out the start. covered_fraction is
 * the share of sampled free space the route sees, and tour_length_m includes
 * the drive back to the start.
 */
struct Plan{
    std::vector<Waypoint> route;
    double covered_fraction = 0.0;
    double tour_length_m = 0.0;
};

/**
 * Picks waypoints that together see most of the free map, then orders them
 * into a short closed tour from the start position.
 *
 * Free space is sampled every sample_spacing_m. Candidate waypoints sit on a
 * coarser lattice, max(0.9 m, 0.55 x range_m) apart, and must have
 * clearance_m free around them and be drivable from the start. A candidate
 * sees every sample within range_m that it has line of sight to; there is no
 * field-of-view limit, because the robot spins a full turn at each stop.
 * Candidates are taken greedily by how many new samples they add, then
 * ordered by driving distance with orderTour(). Each yaw faces along the
 * straight line from the previous stop.
 *
 * covered_fraction counts every free sample, including ones no candidate can
 * reach or see, so it can stay below target_fraction. Every candidate is
 * tested against every sample, so planning time grows with the square of the
 * map area.
 *
 * Invalid grid dimensions, a nonpositive range, sample spacing or waypoint
 * limit, or nothing to see give an empty plan. So does a start off the map,
 * because then no candidate is reachable.
 */
inline Plan planViewpoints(const Grid &grid, double start_x, double start_y,const PlannerOptions & opt){
    Plan plan;
    if (grid.resolution <= 0 || grid.width <= 0 || grid.height <= 0 || opt.range_m <= 0 || opt.sample_spacing_m <= 0 || opt.max_waypoints <= 0){
        return plan;
    }
    const auto traversable = traversableMask(grid, opt.robot_radius_m);
    const auto from_start = drivingField(grid, traversable, start_x, start_y);
    const auto reachable = [&](double x, double y) {
        int cx = 0;
        int cy = 0;
        return worldToCell(grid, x, y, cx, cy) && std::isfinite(from_start[static_cast<std::size_t>(cy) * grid.width + cx]);
    };
    const int stride = std::max(1, static_cast<int>(std::ceil(std::max(0.9, opt.range_m * 0.55) / grid.resolution)));
    const int sample_stride = std::max(1, static_cast<int>(std::ceil(opt.sample_spacing_m / grid.resolution)));

    std::vector<std::pair<double, double>> samples;
    for (int cy = 0; cy < grid.height; cy += sample_stride) {
        for (int cx = 0; cx < grid.width; cx += sample_stride) {
            double x = 0;
            double y = 0;
            cellToWorld(grid, cx, cy, x, y);
            if (knownFree(grid, x, y)) {
                samples.emplace_back(x,y);
            }
        }
    }

    struct Candidate {
        double x;
        double y;
        std::vector<std::size_t> seen;
    };

    std::vector<Candidate> candidates;
    for (int cy = 0; cy < grid.height; cy += stride) {
        for (int cx = 0; cx < grid.width; cx += stride) {
            double x = 0;
            double y = 0;
            cellToWorld(grid, cx, cy, x, y);
            if (!clearRobot(grid, x, y, opt.clearance_m) || !reachable(x,y)) {
                continue;
            }
            Candidate c{x, y, {}};
            for (std::size_t i = 0; i < samples.size(); i++) {
                const auto & s = samples[i];
                if (distance(x, y, s.first, s.second) <= opt.range_m && lineOfSight(grid, x, y, s.first, s.second)) {
                    c.seen.push_back(i);
                }
            }
            if (!c.seen.empty()) {
                candidates.push_back(std::move(c));
            }
        }
    }
    if (samples.empty() || candidates.empty()) {
        return plan;
    }

    std::vector<char> covered(samples.size(), 0);
    std::size_t covered_count = 0;
    std::vector<Waypoint> chosen;
    while (static_cast<int>(chosen.size()) <opt.max_waypoints) {
        std::size_t best = candidates.size();
        std::size_t best_gain = 0;
        for (std::size_t j = 0; j < candidates.size(); ++j) {
            std::size_t gain = 0;
            for (std::size_t i : candidates[j].seen) {
                if(!covered[i]) {
                    ++gain;
                }
            }
            if (gain > best_gain) {
                best = j;
                best_gain = gain;
            }
        }
        if (best == candidates.size()) {
            break;
        }
        chosen.push_back({candidates[best].x, candidates[best].y, 0.0});
        for (std::size_t i : candidates[best].seen) {
            if (!covered[i]) {
                covered[i] = 1;
                ++covered_count;
            }
        }
        candidates.erase(candidates.begin() + static_cast<std::ptrdiff_t>(best));
        if (static_cast<double>(covered_count) / samples.size() >= opt.target_fraction) {
            break;
        }
    }

    std::vector<Waypoint> points{{start_x, start_y, 0.0}};
    points.insert(points.end(), chosen.begin(), chosen.end());
    std::vector<std::vector<double>> dist(points.size(), std::vector<double>(points.size(), 0.0));
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto field = i == 0 ? from_start : drivingField(grid, traversable, points[i].x, points[i].y);
        for (std::size_t j = 0; j < points.size(); ++j) {
            int cx = 0;
            int cy = 0;
            worldToCell(grid, points[j].x, points[j].y, cx, cy);
            dist[i][j] = field[static_cast<std::size_t>(cy) * grid.width + cx];
        }
    }
    const auto order = orderTour(dist);
    double px = start_x;
    double py = start_y;
    for (int index : order) {
        Waypoint w = points[static_cast<std::size_t>(index)];
        w.yaw = std::atan2(w.y - py, w.x - px);
        plan.route.push_back(w);
        px = w.x;
        py = w.y;
    }
    plan.covered_fraction = static_cast<double>(covered_count) / samples.size();
    plan.tour_length_m = tourLength(dist, order);
    return plan;
}

/**
 * Folds track b into a as if a had seen all of b's observations too: a
 * hit-weighted mean, and the two Welford sums combined with the parallel
 * (Chan et al.) formula, so positionScatter() stays exact. a keeps its own id
 * and takes the newer last_stamp of the two, so the frame-separation check
 * in addObservation() still holds after a merge.
 */
inline void absorb(Person & a, const Person & b) {
    if (b.hits <= 0) return;
    const double total_hits = static_cast<double>(a.hits + b.hits);
    const double weight_a = static_cast<double>(a.hits) / total_hits;
    const double weight_b = static_cast<double>(b.hits) / total_hits;
    const double delta_x = b.x - a.x;
    const double delta_y = b.y - a.y;
    a.x += delta_x * weight_b;
    a.y += delta_y * weight_b;
    a.m2_x += b.m2_x + delta_x * delta_x * weight_a * weight_b * total_hits;
    a.m2_y += b.m2_y + delta_y * delta_y * weight_a * weight_b * total_hits;
    a.hits += b.hits;
    a.last_stamp = std::max(a.last_stamp, b.last_stamp);
}

/**
 * Merges every track within radius of track id into one, repeating because
 * each merge moves the mean and can bring another track into range. The
 * track with more hits survives, ties going to the lower (older) id, so the
 * better-supported track keeps its number. Returns the survivor's id, which
 * may differ from id, or 0 if id is missing or radius is not positive.
 */
inline int mergeNear(std::vector<Person> &people, int id, double radius) {
    if (!std::isfinite(radius) || radius <= 0.0) return 0;
    const double radius_squared = radius * radius;
    for (bool merged = true; merged;) {
        merged = false;
        const auto self = std::find_if(people.begin(), people.end(), [id](const Person &person) {
            return person.id == id;
        });
        if (self == people.end()) return 0;
        for (auto other = people.begin(); other != people.end(); ++other) {
            if (other == self || distanceSquared(self->x, self->y, other->x, other->y) > radius_squared) {
                    continue;
                }
            const bool keep_other = other->hits > self->hits || (other->hits == self->hits && other->id < self->id);

            const auto keep = keep_other ? other : self;
            const auto drop = keep_other ? self : other;

            absorb(*keep, *drop);
            
            id = keep->id;
            people.erase(drop);
            
            merged = true;
            break;
        }
    }
    return id;
}

/**
 * Copies out the tracks with at least min_hits and renumbers them 1..n in
 * creation order, so a report has no gaps from unconfirmed or merged tracks.
 * The new ids are for display only: they do not match the ids in people, and
 * a person's number can shift between calls when an older track is confirmed
 * or merged away later.
 */
inline std::vector<Person> confirmedPeople(const std::vector<Person> &people, int min_hits) {
    std::vector<Person> out;
    for (const auto &person : people) {
        if (person.hits >= min_hits) out.push_back(person);
    }
    std::sort(out.begin(), out.end(), [](const Person &a, const Person &b) {
        return a.id < b.id;
    });
    for (std::size_t i = 0; i < out.size(); ++i) {
        out[i].id = static_cast<int>(i) + 1;
    }
    return out;
}

/**
 * Associates a map-frame observation with the nearest track within
 * merge_radius, or starts a new track, and returns that track's id. 0 means
 * nothing was recorded: invalid input, or a stamp not more than
 * frame_separation newer than that track's last hit. That rule makes hits
 * count separate moments, so one burst of frames cannot confirm a person on
 * its own. Because 0 is the failure value, next_id must start at 1.
 *
 * An update moves the track's mean, which can bring it within merge_radius of
 * another track, so it is passed through mergeNear(). The id returned is then
 * the survivor's, not necessarily that of the track the observation hit.
 *
 * There is no motion model and tracks never expire. Two people closer than
 * merge_radius become one track, and the second of them in the same image is
 * dropped by the stamp check.
 */
inline int addObservation(
    std::vector<Person> &people,
    double x, double y, double stamp,
    double merge_radius, double frame_separation,
    int &next_id) {
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(stamp) ||
        !std::isfinite(merge_radius) || merge_radius <= 0.0 ||
        !std::isfinite(frame_separation) || frame_separation < 0.0) {
        return 0;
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
        people.push_back(person);
        return person.id;
    }

    if (stamp <= nearest->last_stamp + frame_separation) {
        return 0;
    }

    // Welford's update: running mean plus sum of squared deviations, so the
    // scatter needs no stored history.
    ++nearest->hits;
    const double count = static_cast<double>(nearest->hits);
    const double delta_x = x - nearest->x;
    const double delta_y = y - nearest->y;
    nearest->x += delta_x / count;
    nearest->y += delta_y / count;
    nearest->m2_x += delta_x * (x - nearest->x);
    nearest->m2_y += delta_y * (y - nearest->y);
    nearest->last_stamp = stamp;
    return mergeNear(people, nearest->id, merge_radius);
    }
}  // namespace search_core