#include <search/core.hpp>
#include <search/person_tracker.cpp>
#include <navigation/navigation.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2/utils.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2geometry_msgs.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>
#include <exception>
#include <optional>

namespace {

using search_core::Waypoint;

/**
 * Compiled-in route, used only when the waypoints parameter is empty, which
 * warehouse.yaml leaves it. Each entry is {x, y, yaw} in the map frame, yaw in
 * radians. They are driven in this order, and the robot then returns to
 * warehouse_initial_pose. If this list is emptied too, the node prints
 * map-based suggestions instead of moving the robot.
 */
const std::vector<Waypoint> WAREHOUSE_WAYPOINTS = {
    {1.47, -19.47, 1.91},
    {1.47, -13.95, 1.57},
    {1.47, -8.43, 1.57},
    {-4.05, -2.91, 2.36},
    {-4.05, -11.19, -1.57},
    {-6.81, -19.47, -1.89},
    {-6.81, -22.23, -1.89},
    {-12.33, -22.23, -3.14},
    {-12.33, -16.71, 1.57},
    {-12.33, -8.43, 1.57},
    {-12.33, -0.15, 1.57},
    {-4.05, 2.61, 0.32},
    {-4.23, 2.61, 0.00},
    {1.47, 5.37, 2.36},
    {-6.81, 10.89, 2.55},
    {-6.81, 16.41, 2.55},
    {1.47, 13.65, -0.32},
    {-12.33, 10.89, -2.94},
    {-12.33, 19.17, 1.57},
    {-9.57, 19.17, 1.57},
    {-4.05, 24.69, 0.00},
    {1.47, 21.93, -0.46},
    {9.57, 21.93, 0.00},
    {9.57, 16.41, -1.57},
    {9.57, 10.89, -1.57},
    {12.51, 5.37, -1.11},
    {12.51, -0.15, -2.03},
    {9.75, -11.19, -2.03},
    {9.75, -19.47, -1.57},
    {9.75, -22.23, -1.57},
    {1.47, -22.23, 3.14},
};

/**
 * Turns a waypoint into a Nav2 goal pose facing the waypoint's yaw. Roll and
 * pitch are always zero, since the robot drives on a flat floor.
 */
geometry_msgs::msg::Pose::SharedPtr toPose(const Waypoint &waypoint) {
    geometry_msgs::msg::Pose pose;

    pose.position.x = waypoint.x;
    pose.position.y = waypoint.y;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, waypoint.yaw);
    pose.orientation = tf2::toMsg(q);

    return pose;
}
}  // namespace

/**
 * Owns warehouse map configuration and suggestions. Perception runs in the
 * separate PersonLocalizer node, avoiding duplicate detection subscriptions.
 * The route itself is driven from main(), which blocks on Nav2 while this
 * node keeps receiving the map on its own executor thread.
 */
class WarehouseSearch final : public rclcpp::Node {
public:
    /**
     * Reads and validates every parameter up front and throws on a bad value,
     * so a broken warehouse.yaml fails at launch rather than halfway through
     * a route.
     */
    WarehouseSearch() : Node("warehouse_search"), tracker_(*this) {
        const auto map_topic = declare_parameter<std::string>("map_topic", "/map");
        reliable_range_ = declare_parameter<double>("reliable_range_m", 3.0);
        require_map_ = declare_parameter<bool>("require_map", true);
        suggest_only_ = declare_parameter<bool>("suggest_waypoints_only", false);
        suggest_max_ = declare_parameter<int>("suggest_max_waypoints", 24);
        navigation_timeout_ = declare_parameter<double>("navigation_timeout_seconds", 180.0);
        spin_timeout_ = declare_parameter<double>("spin_timeout_seconds", 45.0);
        scan_pause_ = declare_parameter<double>("scan_pause_seconds", 2.0);

        const auto initial = declare_parameter<std::vector<double>>(
            "warehouse_initial_pose", std::vector<double>{2.12, -21.3, 1.57});
        if (initial.size() != 3 ||
            !std::all_of(initial.begin(), initial.end(), [](double value) { return std::isfinite(value); })) {
            throw std::runtime_error(
                "warehouse_initial_pose must contain exactly 3 finite values: x, y, yaw_radians");
        }
        initial_pose_ = {initial[0], initial[1], initial[2]};

        // ROS 2 parameters cannot hold nested arrays, so waypoints arrive as a
        // flat list of x, y, yaw triples. A non-empty list replaces
        // WAREHOUSE_WAYPOINTS entirely rather than extending it.
        const auto flat_waypoints =
            declare_parameter<std::vector<double>>("waypoints", std::vector<double>{});
        if (flat_waypoints.size() % 3 != 0) {
            throw std::runtime_error(
                "waypoints parameter must contain triples of x, y, yaw_radians values");
        }
        waypoints_ = WAREHOUSE_WAYPOINTS;
        if (!flat_waypoints.empty()) {
            waypoints_.clear();
            for (std::size_t i = 0; i < flat_waypoints.size(); i += 3) {
                if (!std::isfinite(flat_waypoints[i]) ||
                    !std::isfinite(flat_waypoints[i + 1]) ||
                    !std::isfinite(flat_waypoints[i + 2])) {
                    throw std::runtime_error("waypoints values must all be finite");
                }
                waypoints_.push_back(
                    Waypoint{flat_waypoints[i], flat_waypoints[i + 1], flat_waypoints[i + 2]});
            }
        }

        if (!std::isfinite(reliable_range_) || reliable_range_ <= 0.0 ||
            suggest_max_ <= 0 || !std::isfinite(navigation_timeout_) ||
            navigation_timeout_ <= 0.0 || !std::isfinite(spin_timeout_) ||
            spin_timeout_ <= 0.0 || !std::isfinite(scan_pause_) || scan_pause_ < 0.0) {
            throw std::runtime_error("Invalid warehouse search parameter values");
        }

        // Transient-local matches map_server's latched /map, so the map still
        // arrives if this node starts after it was published.
        map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
            map_topic, rclcpp::QoS(1).reliable().transient_local(),
            [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr message) {
                std::lock_guard<std::mutex> lock(map_mutex_);
                map_ = std::move(message);
            });
        RCLCPP_INFO(get_logger(), "Warehouse search node subscribed to %s.", map_topic.c_str());
    }

    /**
     * The configured warehouse_initial_pose. main() gives it to Nav2 as the
     * localization estimate and drives back to it at the end, so the robot
     * must really start there: nothing checks it against TF.
     */
    geometry_msgs::msg::Pose::SharedPtr defaultInitialPose() const {
        return poseAt(initial_pose_);
    }

    bool mapAvailable() const {
        std::lock_guard<std::mutex> lock(map_mutex_);
        return static_cast<bool>(map_);
    }

    /** Suggestion mode always needs the map, whatever require_map says. */
    bool needsMap() const {
        return require_map_ || suggest_only_;
    }

    bool suggestWaypointsOnly() const {
        return suggest_only_;
    }

    double navigationTimeout() const {
        return navigation_timeout_;
    }

    double spinTimeout() const {
        return spin_timeout_;
    }

    double scanPause() const {
        return scan_pause_;
    }

    const std::vector<Waypoint> &waypoints() const {
        return waypoints_;
    }

    /**
     * Copies the latest map out under the lock, so the slow suggestion search
     * works on a stable snapshot while the subscription stays free to replace
     * map_.
     */
    std::optional<search_core::Grid> grid() const {
        std::lock_guard<std::mutex> lock(map_mutex_);
        if (!map_) return std::nullopt;
        search_core::Grid snapshot;
        snapshot.width = static_cast<int>(map_->info.width);
        snapshot.height = static_cast<int>(map_->info.height);
        snapshot.resolution = map_->info.resolution;
        snapshot.origin_x = map_->info.origin.position.x;
        snapshot.origin_y = map_->info.origin.position.y;
        snapshot.origin_yaw = tf2::getYaw(map_->info.origin.orientation);
        snapshot.data = map_->data;
        return snapshot;
    }

    /**
     * Selects free-cell viewpoints greedily by reliable-range coverage. The
     * resulting zero-yaw poses are suggestions and must be reviewed in RViz.
     *
     * Free cells are sampled on a coarse lattice, and each candidate viewpoint
     * "sees" every sample within reliable_range_m in a straight line. Walls
     * and shelves are not checked for line of sight, so a suggestion can claim
     * to cover the far side of a rack. Prints the route; never moves the robot.
     */
    void suggestWaypoints() const {
        const auto grid_opt = grid();
        if (!grid_opt) {
            RCLCPP_WARN(get_logger(), "Cannot suggest waypoints: occupancy grid not available.");
            return;
        }
        const auto &occupancy = *grid_opt;
        if (occupancy.width <= 0 || occupancy.height <= 0 ||
            !std::isfinite(occupancy.resolution) || occupancy.resolution <= 0.0 ||
            !std::isfinite(occupancy.origin_x) || !std::isfinite(occupancy.origin_y) ||
            !std::isfinite(occupancy.origin_yaw)) {
            RCLCPP_WARN(get_logger(), "Cannot suggest waypoints: occupancy grid metadata is invalid.");
            return;
        }

        const auto cell_count = static_cast<std::size_t>(occupancy.width) *
                                static_cast<std::size_t>(occupancy.height);
        if (occupancy.data.size() < cell_count) {
            RCLCPP_WARN(get_logger(), "Cannot suggest waypoints: occupancy grid data is incomplete.");
            return;
        }

        // Smallest lattice spacing, in cells, that keeps the lattice within
        // `limit` points. This bounds the work on large maps.
        const auto strideForLimit = [&occupancy](std::size_t limit) {
            int low = 1;
            int high = std::max(occupancy.width, occupancy.height);
            while (low < high) {
                const int step = low + (high - low) / 2;
                const auto columns = (static_cast<std::size_t>(occupancy.width) + step - 1) / step;
                const auto rows = (static_cast<std::size_t>(occupancy.height) + step - 1) / step;
                if (columns * rows <= limit) {
                    high = step;
                } else {
                    low = step + 1;
                }
            }
            return low;
        };
        const int max_dimension = std::max(occupancy.width, occupancy.height);
        // Clamped to the map size so a huge range cannot overflow int.
        const auto cellsForMeters = [&occupancy, max_dimension](double meters) {
            return static_cast<int>(std::min(
                std::ceil(meters / occupancy.resolution), static_cast<double>(max_dimension)));
        };
        // Coverage samples sit at least 0.30 m apart and candidate viewpoints at
        // least max(0.9 m, 0.55 x reliable range) apart; both lattices widen
        // further on big maps to stay within 10,000 and 1,000 points.
        const int sample_stride = std::max(cellsForMeters(0.30), strideForLimit(10000));
        const int candidate_stride = std::max(
            cellsForMeters(std::max(0.9, reliable_range_ * 0.55)), strideForLimit(1000));

        const int sample_columns = (occupancy.width - 1) / sample_stride + 1;
        const int sample_rows = (occupancy.height - 1) / sample_stride + 1;
        // sample_at maps a lattice position to its index in `samples`, or -1
        // for a non-free cell, so each candidate scans only the lattice window
        // inside its range instead of every sample.
        std::vector<int> sample_at(static_cast<std::size_t>(sample_columns) * sample_rows, -1);
        std::vector<std::pair<int, int>> samples;
        for (int sample_y = 0; sample_y < sample_rows; ++sample_y) {
            const int y = sample_y * sample_stride;
            for (int sample_x = 0; sample_x < sample_columns; ++sample_x) {
                const int x = sample_x * sample_stride;
                if (!search_core::isCellFree(occupancy, x, y)) continue;
                sample_at[static_cast<std::size_t>(sample_y) * sample_columns + sample_x] =
                    static_cast<int>(samples.size());
                samples.emplace_back(x, y);
            }
        }
        if (samples.empty()) {
            RCLCPP_WARN(get_logger(), "Cannot suggest waypoints: occupancy grid has no sampled free cells.");
            return;
        }

        struct Candidate {
            Waypoint waypoint;
            std::vector<int> seen;
        };
        const int range_cells = cellsForMeters(reliable_range_);
        std::vector<Candidate> candidates;
        for (std::size_t cell_y = 0; cell_y < static_cast<std::size_t>(occupancy.height);
             cell_y += static_cast<std::size_t>(candidate_stride)) {
            const int y = static_cast<int>(cell_y);
            for (std::size_t cell_x = 0; cell_x < static_cast<std::size_t>(occupancy.width);
                 cell_x += static_cast<std::size_t>(candidate_stride)) {
                const int x = static_cast<int>(cell_x);
                if (!search_core::isCellFree(occupancy, x, y)) continue;
                double world_x, world_y;
                if (!search_core::cellToWorld(occupancy, x, y, world_x, world_y)) continue;
                Candidate candidate{{world_x, world_y, 0.0}, {}};
                const int min_sample_x = x - std::min(x, range_cells);
                const int max_sample_x = x + std::min(occupancy.width - 1 - x, range_cells);
                const int min_sample_y = y - std::min(y, range_cells);
                const int max_sample_y = y + std::min(occupancy.height - 1 - y, range_cells);
                // Lattice columns and rows inside the range window, rounding the
                // lower bound up to the next lattice point.
                const int first_sample_x = min_sample_x / sample_stride +
                                           (min_sample_x % sample_stride != 0);
                const int last_sample_x = max_sample_x / sample_stride;
                const int first_sample_y = min_sample_y / sample_stride +
                                           (min_sample_y % sample_stride != 0);
                const int last_sample_y = max_sample_y / sample_stride;
                for (int sample_y = first_sample_y; sample_y <= last_sample_y; ++sample_y) {
                    for (int sample_x = first_sample_x; sample_x <= last_sample_x; ++sample_x) {
                        const int sample_index =
                            sample_at[static_cast<std::size_t>(sample_y) * sample_columns + sample_x];
                        if (sample_index < 0) continue;
                        const auto &sample = samples[static_cast<std::size_t>(sample_index)];
                        const double dx = static_cast<double>(x - sample.first) * occupancy.resolution;
                        const double dy = static_cast<double>(y - sample.second) * occupancy.resolution;
                        if (dx * dx + dy * dy <= reliable_range_ * reliable_range_) {
                            candidate.seen.push_back(sample_index);
                        }
                    }
                }
                if (!candidate.seen.empty()) candidates.push_back(std::move(candidate));
            }
        }
        if (candidates.empty()) {
            RCLCPP_WARN(get_logger(), "No candidate waypoints found in the occupancy grid.");
            return;
        }

        // Greedy set cover: repeatedly take the candidate that sees the most
        // samples not yet covered. Stops at 95% coverage, at
        // suggest_max_waypoints, or when no candidate adds anything new.
        std::vector<std::uint8_t> covered(samples.size(), 0);
        std::vector<Waypoint> route;
        std::size_t covered_count = 0;
        for (int step = 0; step < suggest_max_ && covered_count < samples.size(); ++step) {
            int best = -1;
            std::size_t best_seen = 0;
            for (std::size_t i = 0; i < candidates.size(); ++i) {
                std::size_t count = 0;
                for (const int index : candidates[i].seen) {
                    if (!covered[static_cast<std::size_t>(index)]) ++count;
                }
                if (count > best_seen) {
                    best_seen = count;
                    best = static_cast<int>(i);
                }
            }
            if (best < 0) break;
            auto &candidate = candidates[static_cast<std::size_t>(best)];
            route.push_back(candidate.waypoint);
            for (const int index : candidate.seen) {
                auto &is_covered = covered[static_cast<std::size_t>(index)];
                if (!is_covered) {
                    is_covered = 1;
                    ++covered_count;
                }
            }
            candidates.erase(candidates.begin() + best);
            if (static_cast<double>(covered_count) / static_cast<double>(samples.size()) >= 0.95) break;
        }

        // Order the picks as a nearest-neighbor tour from the start pose. It
        // uses straight-line distance, so two goals on opposite sides of a
        // shelf row look close even when the drive between them is long.
        double previous_x = initial_pose_.map_x;
        double previous_y = initial_pose_.map_y;
        std::vector<Waypoint> ordered;
        ordered.reserve(route.size());
        while (!route.empty()) {
            auto best = route.begin();
            double best_distance = std::numeric_limits<double>::max();
            for (auto it = route.begin(); it != route.end(); ++it) {
                const double distance = search_core::distanceSquared(
                    previous_x, previous_y, it->map_x, it->map_y);
                if (distance < best_distance) {
                    best_distance = distance;
                    best = it;
                }
            }
            ordered.push_back(*best);
            previous_x = best->map_x;
            previous_y = best->map_y;
            route.erase(best);
        }

        const double percentage = 100.0 * static_cast<double>(covered_count) /
                                  static_cast<double>(samples.size());
        RCLCPP_INFO(get_logger(), "Suggested %zu waypoints covering %.1f%% of %zu samples.",
                    ordered.size(), percentage, samples.size());
        RCLCPP_INFO(get_logger(), "Review these positions in RViz before using them as Nav2 goals:");
        for (const auto &waypoint : ordered) {
            RCLCPP_INFO(get_logger(), "  {%.3f, %.3f, %.3f},",
                        waypoint.map_x, waypoint.map_y, waypoint.start_yaw_radians);
        }
    }

private:
    Waypoint initial_pose_;
    std::vector<Waypoint> waypoints_;
    double reliable_range_ = 3.0;
    double navigation_timeout_ = 180.0;
    double spin_timeout_ = 45.0;
    double scan_pause_ = 2.0;
    int suggest_max_ = 24;
    bool require_map_ = true;
    bool suggest_only_ = false;
    /**
     * Guards map_. The subscription callback replaces it on the executor
     * thread while main() reads it from its own thread.
     */
    mutable std::mutex map_mutex_;
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
};

/**
 * Waits for the map when one is needed, then does one of three things: fails
 * if it did not arrive in time; prints waypoint suggestions and exits without
 * moving; or drives the route, spinning a full turn at each waypoint, and
 * returns to the start pose. Any failed goal or spin ends the route there,
 * and the robot is not sent home.
 */
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    int result = 0;
    std::shared_ptr<WarehouseSearch> node;
    rclcpp::executors::SingleThreadedExecutor executor;
    std::thread spin_thread;

    try {
        node = std::make_shared<WarehouseSearch>();
        executor.add_node(node);
        // Spin the node on its own thread so the map keeps arriving while this
        // thread blocks on Nav2. The Navigator is a separate node.
        spin_thread = std::thread([&executor]() { executor.spin(); });

        // The map wait reuses navigation_timeout_seconds as its deadline.
        const auto map_deadline = std::chrono::steady_clock::now() +
            std::chrono::duration<double>(node->navigationTimeout());
        while (rclcpp::ok() && node->needsMap() && !node->mapAvailable() &&
               std::chrono::steady_clock::now() < map_deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        if (node->needsMap() && !node->mapAvailable()) {
            RCLCPP_ERROR(node->get_logger(), "Timed out waiting for the occupancy grid.");
            result = 1;
        } else if (node->suggestWaypointsOnly() || node->waypoints().empty()) {
            if (node->waypoints().empty() && !node->suggestWaypointsOnly()) {
                RCLCPP_WARN(node->get_logger(), "No configured waypoints; printing map-based suggestions only.");
            }
            node->suggestWaypoints();
        } else {
            Navigator navigator(true, false);
            const auto start_pose = node->defaultInitialPose();
            navigator.SetInitialPose(start_pose);
            navigator.WaitUntilNav2Active();

            for (std::size_t i = 0; i < node->waypoints().size() && rclcpp::ok(); ++i) {
                RCLCPP_INFO(node->get_logger(), "Navigating to waypoint %zu.", i + 1);
                if (!navigator.GoToPose(poseAt(node->waypoints()[i])) ||
                    !waitForSuccess(navigator, node->navigationTimeout())) {
                    RCLCPP_ERROR(node->get_logger(), "Navigation failed or timed out at waypoint %zu.", i + 1);
                    result = 1;
                    break;
                }
                if (!navigator.Spin(2.0 * search_core::PI) ||
                    !waitForSuccess(navigator, node->spinTimeout())) {
                    RCLCPP_ERROR(node->get_logger(), "Scan spin failed or timed out at waypoint %zu.", i + 1);
                    result = 1;
                    break;
                }
                // Hold still after the spin so perception can catch up on the
                // last frames of the scan before the robot moves on.
                std::this_thread::sleep_for(std::chrono::duration<double>(node->scanPause()));
            }

            if (result == 0 && rclcpp::ok() &&
                (!navigator.GoToPose(start_pose) ||
                 !waitForSuccess(navigator, node->navigationTimeout()))) {
                RCLCPP_ERROR(node->get_logger(), "Failed to return to the configured warehouse start pose.");
                result = 1;
            }
        }
    } catch (const std::exception &error) {
        std::fprintf(stderr, "warehouse_search failed: %s\n", error.what());
        result = 1;
    }

    executor.cancel();
    if (spin_thread.joinable()) spin_thread.join();
    if (rclcpp::ok()) rclcpp::shutdown();
    return result;
}
