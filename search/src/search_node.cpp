#include <search/core.hpp>
#include <search/person_tracker.hpp>
#include <navigation/navigation.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2/utils.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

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
#include <visualization_msgs/msg/marker_array.hpp>

using namespace std::chrono_literals;

namespace {

using search_core::Waypoint;

/**
 * Compiled-in route, used when the waypoints parameter is empty.
 * Each entry is {x, y, yaw} in the map frame, with yaw in radians.
 *
 * The robot visits these waypoints in order and attempts to return
 * to its localized starting pose after completing the route.
 * Suggestion mode generates an alternative route without moving
 * the robot.
 */
const std::vector<Waypoint> WAREHOUSE_WAYPOINTS = {
    {1.47, -19.47, 1.91},
    {1.47, -13.95, 1.57},
    {1.47, -8.43, 1.57},
    {-4.05, -2.91, 2.36},
    {-4.05, -11.19, -1.57},
    {-6.81, -19.47, -1.89},
    {-6.81, -22.23, -1.57},
    {-12.33, -22.23, 3.14},
    {-12.33, -16.71, 1.57},
    {-12.33, -8.43, 1.57},
    {-12.33, -0.15, 1.57},
    {-4.05, 2.61, 0.32},
    {4.23, 2.61, 0.00},
    {1.47, 5.37, 2.36},
    {-6.81, 10.89, 2.55},//15
    {-6.81, 16.41, 1.57},//16
    {1.47, 13.65, -0.32},//17
    {9.75, 10.89, -1.57},//25
    {9.75, 16.41, -1.57},//24
    {9.75, 21.93, 0.00},//23
    {1.47, 21.93, -0.46},//22
    {-4.05, 24.69, 0.00},//21
    {-9.57, 24.69, 1.11},//20
    {-12.33, 19.17, 1.57},//19
    {-12.33, 10.89, -2.94},//18
    
    // {-9.57, 24.69, 1.11}//20
    // {-4.05, 24.69, 0.00},//21
    // {1.47, 21.93, -0.46},//22
    // {9.75, 21.93, 0.00},//23
    // {9.75, 16.41, -1.57},//24
    //{9.75, 10.89, -1.57},//25
    {12.51, 5.37, -1.11},//26
    {9.75, -0.15, -2.03},//27
    {12.51, -5.67, -1.11},//28
    {9.75, -11.19, -2.03},//29
    {9.75, -19.47, -1.57},//30
    {9.75, -22.23, -1.57},
    {1.47, -22.23, 3.14},
};

/**
 * Turns a waypoint into a Nav2 goal pose facing the waypoint's yaw. Roll and
 * pitch are always zero, since the robot drives on a flat floor.
 */
geometry_msgs::msg::Pose toPose(const Waypoint &waypoint){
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
 * Owns the warehouse map, route configuration, coverage planning,
 * and shared person tracker.
 *
 * Navigation runs through the MRTP Navigator while this node
 * receives map and perception data on a separate executor thread.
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

        reliable_range_ = declare_parameter<double>("reliable_range_m", 5.0);
        fov_deg_ = declare_parameter<double>("camera_horizontal_fov_deg", 70.0);
        scan_views_ = declare_parameter<int>("scan_views", 8);
        require_map_ = declare_parameter<bool>("require_map", true);
        suggest_only_ = declare_parameter<bool>("suggest_waypoints_only", false);
        suggest_max_ = declare_parameter<int>("suggest_max_waypoints", 40);
        navigation_timeout_ = declare_parameter<double>("navigation_timeout_seconds", 180.0);
        spin_timeout_ = declare_parameter<double>("spin_timeout_seconds", 45.0);
        scan_pause_ = declare_parameter<double>("scan_pause_seconds", 2.0);
        max_goal_attempts_ = declare_parameter<int>("max_goal_attempts", 3);
        retry_offset_ = declare_parameter<double>("retry_offset_m", 0.55);
        clearance_ = declare_parameter<double>("robot_clearance_radius_m", 0.32);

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
            !std::isfinite(fov_deg_) || fov_deg_ <= 0.0 || fov_deg_ >= 180.0 ||
            scan_views_ < 2 || scan_views_ > 36 ||
            suggest_max_ <= 0 ||
            !std::isfinite(navigation_timeout_) || navigation_timeout_ <= 0.0 ||
            !std::isfinite(spin_timeout_) || spin_timeout_ <= 0.0 ||
            !std::isfinite(scan_pause_) || scan_pause_ < 0.0 ||
            max_goal_attempts_ < 1 ||
            !std::isfinite(retry_offset_) || retry_offset_ < 0.0 ||
            !std::isfinite(clearance_) || clearance_ <= 0.0) {

            throw std::runtime_error("Invalid warehouse search parameter values");
        }

        // Transient-local matches map_server's latched /map, so the map still
        // arrives if this node starts after it was published.
        map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
            map_topic, rclcpp::QoS(1).reliable().transient_local(),
            [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr message) {
                onMap(std::move(message));
            });
        coverage_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/search/coverage",
            rclcpp::QoS(1).reliable().transient_local()
        );

        RCLCPP_INFO(get_logger(), "Route: %zu waypoints (%s)",
            waypoints_.size(),
            flat_waypoints.empty() ? "hardcoded" : "from the waypoints parameter");

        waypoints_pub_ =
        
        
        create_publisher<visualization_msgs::msg::MarkerArray>(
            "/search/waypoints",
            rclcpp::QoS(1).reliable().transient_local()
        );

    publishWaypoints();
    }

    /**
     * Provides access to the shared person tracker for sensor
     * readiness checks and final reporting.
     */
    search::PersonTracker &tracker() {
        return tracker_;
    }

    const std::vector<Waypoint> &waypoints() const {
        return waypoints_;
    }

    bool suggestOnly() const {
        return suggest_only_;
    }

    bool needsMap() const {
        return require_map_;
    }

    int scanViews() const {
        return scan_views_;
    }

    double scanPause() const {
        return scan_pause_;
    }

    double navigationTimeout() const {
        return navigation_timeout_;
    }

    double spinTimeout() const {
        return spin_timeout_;
    }

    geometry_msgs::msg::Pose spawnPose() const {
        return toPose(initial_pose_);
    }

    bool waitForMap(std::chrono::seconds timeout) const {
        const auto deadline = std::chrono::steady_clock::now() + timeout;

        while (rclcpp::ok() && !grid() && std::chrono::steady_clock::now() < deadline){
            std::this_thread::sleep_for(200ms);
        }
        return grid() != nullptr;
    }

    std::optional<geometry_msgs::msg::Pose> robotPose() const {
        try {
            const auto transform = tracker_.tfBuffer().lookupTransform(
                "map", "base_link",
                tf2::TimePointZero,
                tf2::durationFromSec(0.0));

            return toPose({
                transform.transform.translation.x,
                transform.transform.translation.y,
                tf2::getYaw(transform.transform.rotation)
            });
        }
        catch (const tf2::TransformException &) {
            return std::nullopt;
        }
    }

    std::optional<geometry_msgs::msg::Pose> waitForRobotPose(std::chrono::seconds timeout) const {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        auto pose = robotPose();

        while (rclcpp::ok() && !pose && std::chrono::steady_clock::now() < deadline){
            std::this_thread::sleep_for(200ms);
            pose = robotPose();
        }
        return pose;
    }

    std::vector<Waypoint> goalCandidates(const Waypoint &waypoint) const {
        std::vector<Waypoint> goals;

        if (validGoal(waypoint)) {
            goals.push_back(waypoint);
        }

        for (int i = 0;
             i < 8 && static_cast<int>(goals.size()) < max_goal_attempts_;
             ++i) {

            const double angle = search_core::PI * i / 4.0;

            const Waypoint alternative{
                waypoint.x + retry_offset_ * std::cos(angle),
                waypoint.y + retry_offset_ * std::sin(angle),
                waypoint.yaw
            };

            if (validGoal(alternative)) {
                goals.push_back(alternative);
            }
        }

        return goals;
    }

    void auditCoverage() {
        std::shared_ptr<const search_core::Grid> occupancy;
        nav_msgs::msg::OccupancyGrid::ConstSharedPtr map;

        {
            std::lock_guard<std::mutex> lock(map_mutex_);
            occupancy = grid_;
            map = map_;
        }
        if (!occupancy || !map) {
            RCLCPP_WARN(get_logger(), "No /map: cannot check the route's coverage");
            return;
        }
        for (std::size_t i = 0; i < waypoints_.size(); ++i) {
            if (!search_core::clearRobot(
                    *occupancy, waypoints_[i].x,
                    waypoints_[i].y, clearance_)) {

                RCLCPP_WARN(get_logger(),
                    "Waypoint %zu (%.2f, %.2f) is not on clear floor; "
                    "nearby alternatives will be tried",
                    i + 1, waypoints_[i].x, waypoints_[i].y);
            }
        }
        double fraction = 0.0;

        const auto seen = search_core::coverage(
            *occupancy,
            waypoints_,
            reliable_range_,
            scan_views_,
            2.0 * search_core::PI / scan_views_,
            fov_deg_ * search_core::PI / 360.0,
            fraction);

        nav_msgs::msg::OccupancyGrid output = *map;
        output.header.stamp = now();
        output.data = seen;

        coverage_pub_->publish(output);

        RCLCPP_INFO(get_logger(),
            "The route sees %.1f%% of the free floor within %.1f m "
            "(map estimate: ignores shelf height and detector misses). "
            "Seen area on /search/coverage",
            100.0 * fraction, reliable_range_);

        if (fraction < 0.90) {
            RCLCPP_WARN(get_logger(),
                "Coverage below 90%%: add waypoints near the unseen areas");
        }
    }

    /**
     * Generates reachable viewpoints using the shared coverage planner.
     * Accounts for map-based line of sight, approximate robot clearance,
     * and estimated driving distances.
     *
     * Orders the selected viewpoints into a short closed tour using
     * nearest-neighbor selection and 2-opt optimization.
     *
     * Prints the suggested route for review in RViz without moving
     * the robot.
     */
    void suggestWaypoints() const {
        const auto occupancy = grid();

        if (!occupancy) {
            RCLCPP_ERROR(get_logger(), "No /map received: cannot suggest waypoints");
            return;
        }

        const auto start = robotPose().value_or(spawnPose());

        search_core::PlannerOptions options;

        options.range_m = reliable_range_;
        options.clearance_m = clearance_;
        options.max_waypoints = suggest_max_;

        const auto plan = search_core::planViewpoints(
            *occupancy, start.position.x, start.position.y, options);

        if (plan.route.empty()) {
            RCLCPP_ERROR(get_logger(),
                "No reachable viewpoints from (%.2f, %.2f): check the start pose",
                start.position.x, start.position.y);
            return;
        }

        RCLCPP_INFO(get_logger(),
            "Suggested route: %zu stops seeing %.1f%% of the free floor "
            "within %.1f m; %.0f m loop from (%.2f, %.2f). "
            "Check it in RViz, then paste into WAREHOUSE_WAYPOINTS:",
            plan.route.size(),
            100.0 * plan.covered_fraction,
            reliable_range_,
            plan.tour_length_m,
            start.position.x,
            start.position.y);
        for (const auto &waypoint : plan.route) {
            RCLCPP_INFO(get_logger(), " {%.2f, %.2f, %.2f},", waypoint.x, waypoint.y, waypoint.yaw);
        }
    }

    void publishWaypoints() {
    using visualization_msgs::msg::Marker;
    using visualization_msgs::msg::MarkerArray;

    MarkerArray markers;

    // Draw the route connecting all waypoints.
    Marker route;
    route.header.frame_id = "map";
    route.header.stamp = now();
    route.ns = "warehouse_route";
    route.id = 0;
    route.type = Marker::LINE_STRIP;
    route.action = Marker::ADD;
    route.pose.orientation.w = 1.0;

    route.scale.x = 0.08;

    route.color.r = 0.1f;
    route.color.g = 0.5f;
    route.color.b = 1.0f;
    route.color.a = 1.0f;

    for (const auto &wp : waypoints_) {
        geometry_msgs::msg::Point p;
        p.x = wp.x;
        p.y = wp.y;
        p.z = 0.08;
        route.points.push_back(p);
    }

    markers.markers.push_back(route);

    // Draw a numbered marker for every waypoint.
    for (std::size_t i = 0; i < waypoints_.size(); ++i) {
        const auto &wp = waypoints_[i];

        Marker point;
        point.header.frame_id = "map";
        point.header.stamp = now();
        point.ns = "waypoint_points";
        point.id = static_cast<int>(i);
        point.type = Marker::SPHERE;
        point.action = Marker::ADD;

        point.pose.position.x = wp.x;
        point.pose.position.y = wp.y;
        point.pose.position.z = 0.15;
        point.pose.orientation.w = 1.0;

        point.scale.x = 0.4;
        point.scale.y = 0.4;
        point.scale.z = 0.4;

        point.color.r = 1.0f;
        point.color.g = 0.7f;
        point.color.b = 0.0f;
        point.color.a = 1.0f;

        markers.markers.push_back(point);

        // Add the waypoint number above the marker.
        Marker label;
        label.header.frame_id = "map";
        label.header.stamp = now();
        label.ns = "waypoint_labels";
        label.id = static_cast<int>(i);
        label.type = Marker::TEXT_VIEW_FACING;
        label.action = Marker::ADD;

        label.pose.position.x = wp.x;
        label.pose.position.y = wp.y;
        label.pose.position.z = 0.65;
        label.pose.orientation.w = 1.0;

        label.scale.z = 0.55;
        label.color.r = 1.0f;
        label.color.g = 1.0f;
        label.color.b = 1.0f;
        label.color.a = 1.0f;

        label.text =
        std::to_string(i + 1) +
        " (" +
        std::to_string(wp.x).substr(0, 5) +
        ", " +
        std::to_string(wp.y).substr(0, 6) +
        ")";

        markers.markers.push_back(label);
    }

    waypoints_pub_->publish(markers);
}


private:
    std::shared_ptr<const search_core::Grid> grid() const {
        std::lock_guard<std::mutex> lock(map_mutex_);
        return grid_;
    }

    bool validGoal(const Waypoint &waypoint) const {
        const auto occupancy = grid();

        return occupancy
            ? search_core::clearRobot(
                *occupancy, waypoint.x, waypoint.y, clearance_)
            : !require_map_;
    }

    void onMap(nav_msgs::msg::OccupancyGrid::ConstSharedPtr message) {
        auto occupancy = std::make_shared<search_core::Grid>();

        occupancy->width = static_cast<int>(message->info.width);
        occupancy->height = static_cast<int>(message->info.height);
        occupancy->resolution = message->info.resolution;
        occupancy->origin_x = message->info.origin.position.x;
        occupancy->origin_y = message->info.origin.position.y;
        occupancy->origin_yaw = tf2::getYaw(message->info.origin.orientation);

        occupancy->cells = message->data;

        if (occupancy->width <= 0 || occupancy->height <= 0|| 
            !std::isfinite(occupancy->resolution) || occupancy->resolution <= 0.0 ||
            !std::isfinite(occupancy->origin_x) || !std::isfinite(occupancy->origin_y) ||
            !std::isfinite(occupancy->origin_yaw) || 
            occupancy->cells.size() != static_cast<std::size_t>(occupancy->width) * static_cast<std::size_t>(occupancy->height)) {

            RCLCPP_WARN(get_logger(), "Ignoring malformed occupancy grid");
            return;
        }

        std::lock_guard<std::mutex> lock(map_mutex_);

        map_ = std::move(message);
        grid_ = std::move(occupancy);
    }

    // Shared perception implementation.
    search::PersonTracker tracker_;

    // Warehouse starting position and route.
    Waypoint initial_pose_{2.12, -21.3, 1.57};
    std::vector<Waypoint> waypoints_;

    // Navigation and camera configuration.
    double reliable_range_ = 5.0;
    double fov_deg_ = 70.0;
    int scan_views_ = 8;

    double navigation_timeout_ = 180.0;
    double spin_timeout_ = 45.0;
    double scan_pause_ = 2.0;

    int max_goal_attempts_ = 3;
    double retry_offset_ = 0.55;
    double clearance_ = 0.32;

    int suggest_max_ = 40;
    bool require_map_ = true;
    bool suggest_only_ = false;

    // Occupancy grid and synchronization.
    mutable std::mutex map_mutex_;
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;
    std::shared_ptr<const search_core::Grid> grid_;

    // ROS subscriptions and publishers.
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr coverage_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr waypoints_pub_;
};

namespace {
    enum class Task {kGoToPose, kSpin};

    void logFeedback(Navigator &navigator, Task task, const std::shared_ptr<const void> &stale, const rclcpp::Logger &logger){
        const auto feedback = navigator.GetFeedback();

        if (task != Task::kGoToPose || !feedback || feedback == stale) {
            return;
        }

        const auto navigation_feedback = std::static_pointer_cast<const nav2_msgs::action::NavigateToPose::Feedback>(feedback);

        RCLCPP_INFO(logger, " %.1f m to go (%d recoveries)", navigation_feedback->distance_remaining, navigation_feedback->number_of_recoveries);
    }

    bool awaitAction(Navigator &navigator, double timeout_seconds, const rclcpp::Logger &logger, Task task) {
        const rclcpp::Time sim_deadline = navigator.now() + rclcpp::Duration::from_seconds(timeout_seconds);
        const auto wall_deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(3.0 * timeout_seconds);
        const auto stale_feedback = navigator.GetFeedback();
        auto next_report = std::chrono::steady_clock::now() + 5s;
        while (rclcpp::ok() && !navigator.IsTaskComplete()) {
            if (std::chrono::steady_clock::now() > next_report) {
                logFeedback(navigator, task, stale_feedback, logger);
                next_report += 5s;
            }
            if (navigator.now() > sim_deadline || std::chrono::steady_clock::now() > wall_deadline) {
                RCLCPP_WARN(logger, "Nav2 action took longer than %.0f s; cancelling it", timeout_seconds);
                navigator.CancelTask();

                const auto cancel_deadline = std::chrono::steady_clock::now() + 8s;

                while (rclcpp::ok() && !navigator.IsTaskComplete() && std::chrono::steady_clock::now() < cancel_deadline) {
                    std::this_thread::sleep_for(100ms);
                }
                if (rclcpp::ok() && !navigator.IsTaskComplete()) {
                    throw std::runtime_error("Nav2 did not cancel the goal; " "not sending another one on top");
                }
                return false;
            }
            std::this_thread::sleep_for(100ms);
        }
        return rclcpp::ok() && navigator.GetResult() == rclcpp_action::ResultCode::SUCCEEDED;
    }

    bool driveTo(Navigator &navigator, const std::vector<Waypoint> &goals, double timeout_seconds, const rclcpp::Logger &logger) {
        for (std::size_t i = 0; i < goals.size() && rclcpp::ok(); ++i){
            if (i > 0) {
                navigator.ClearLocalCostmap();
            }
            const auto &waypoint = goals[i];
            RCLCPP_INFO(logger, "Driving to (%.2f, %.2f)%s", waypoint.x, waypoint.y, i > 0 ? " [nearby alternative]" : "");

            if (!navigator.GoToPose(std::make_shared<geometry_msgs::msg::Pose>(toPose(waypoint)))) {
                RCLCPP_WARN(logger, "NAV2 rejected the goal");
                continue;
            }
            if (awaitAction(navigator, timeout_seconds, logger, Task::kGoToPose)) {
                return true;
            }
        }
        return false;
    }

    void scanAround(Navigator &navigator, const WarehouseSearch &node) {
        const int views = node.scanViews();

        for (int view = 0; view < views && rclcpp::ok(); ++view) {
            std::this_thread::sleep_for(std::chrono::duration<double>(node.scanPause()));
            if (view + 1 == views) {
                break;
            }
            if (!navigator.Spin(2.0 * search_core::PI / views) ||
                !awaitAction(navigator, node.spinTimeout(), node.get_logger(), Task::kSpin)) {
                RCLCPP_WARN(node.get_logger(),
                    "Turn failed; moving on to the next waypoint");
                return;
            }
        }
    }

    int runMission(WarehouseSearch &node) {
        const auto logger = node.get_logger();

        if (node.suggestOnly()) {
            if (!node.waitForMap(20s)) {
                RCLCPP_ERROR(logger, "No map available for waypoint planning");
                return 3;
            }
            node.suggestWaypoints();
            return 0;
        }

        const auto &stops = node.waypoints();

        if(stops.empty()) {
            RCLCPP_ERROR(logger, "No waypoints: fill WAREHOUSE_WAYPOINTS " "or set the waypoints parameters");
            return 2;
        }
        if (!node.waitForMap(20s) && node.needsMap()) {
            RCLCPP_ERROR(logger, "No /map after 20 s: not navigating without checking the route");
            return 3;
        }
        if (!rclcpp::ok()) {
            return 1;
        }
        node.auditCoverage();
        Navigator navigator(false);

        const auto sim_time = navigator.set_parameter(rclcpp::Parameter("use_sim_time", true));

        if (!sim_time.successful) {
            throw std::runtime_error(
                "Cannot set use_sim_time on the Navigator: " + sim_time.reason);
        }

        const auto clock_deadline = std::chrono::steady_clock::now() + 10s;
        while (rclcpp::ok() && navigator.now().nanoseconds() == 0 && std::chrono::steady_clock::now() < clock_deadline) {
            rclcpp::spin_some(navigator.get_node_base_interface());
            std::this_thread::sleep_for(50ms);
        }
        if(navigator.now().nanoseconds() == 0) {
            throw std::runtime_error("The Navigator receives no /clock: is the simulation running?");
        }
        if(!rclcpp::ok()) {
            return 1;
        }
        auto home = node.waitForRobotPose(12s);

        if(!home) {
            RCLCPP_WARN(logger, "Not localized yet; initializing AMCL at warehouse_initial_pose");
            home = node.spawnPose();
        }

        const auto amcl_deadline = std::chrono::steady_clock::now() + 60s;

        while (rclcpp::ok() && navigator.count_subscribers("initialpose") == 0 && std::chrono::steady_clock::now() < amcl_deadline) {
            std::this_thread::sleep_for(200ms);
        }
        if (!rclcpp::ok()) {
            return 1;
        }
        if (navigator.count_subscribers("initialpose") == 0) {
            throw std::runtime_error(
                "AMCL does not subscribe to /initialpose: is Nav2 running?");
        }

        std::this_thread::sleep_for(1s);

        navigator.SetInitialPose(std::make_shared<geometry_msgs::msg::Pose>(*home));
        navigator.WaitUntilNav2Active();

        if (const auto localized = node.robotPose()) {
            home = localized;
        }
        RCLCPP_INFO(logger, "Nav2 ready; start pose (%.2f, %.2f)", home->position.x, home->position.y);

        RCLCPP_INFO(logger,
            "Waiting for detections, depth images, and camera_info");

        const auto sensor_deadline = std::chrono::steady_clock::now() + 60s;

        while (rclcpp::ok() && !node.tracker().ready() &&
               std::chrono::steady_clock::now() < sensor_deadline) {
            std::this_thread::sleep_for(200ms);
        }

        if (!rclcpp::ok()) {
            return 1;
        }
        
        if (!node.tracker().ready()) {
            throw std::runtime_error("No detections, depth images or camera_info after 60 s: " "check the detector and the camera topic parameters");
        }

        int status = 0;
        
        try {
            for (std::size_t i = 0; i < stops.size() && rclcpp::ok(); ++i){
                RCLCPP_INFO(logger, "Waypoint %zu of %zu", i + 1, stops.size());

                const auto goals = node.goalCandidates(stops[i]);

                if (goals.empty()) {
                    RCLCPP_WARN(logger, "Waypoint %zu has no clear floor nearby; skipped", i + 1);
                    continue;
                }
                if (!driveTo(navigator, goals, node.navigationTimeout(), logger)) {
                    RCLCPP_WARN(logger, "Could not reach waypoint %zu; skipped", i + 1);
                    continue;
                }
                scanAround(navigator, node);
            }
            if (rclcpp::ok()) {
                RCLCPP_INFO(logger, "Route done; returning to the start pose");

                if (!navigator.GoToPose(
                        std::make_shared<geometry_msgs::msg::Pose>(*home)) ||
                    !awaitAction(
                        navigator,
                        node.navigationTimeout(),
                        logger,
                        Task::kGoToPose)) {

                    RCLCPP_WARN(logger, "Could not return to the start pose");

                    status = 1;
                }
            }
        }
        catch (const std::exception &error) {
            RCLCPP_ERROR(logger, "Search stopped early: %s", error.what());
            status = 1;
        }
        node.tracker().printFinalReport();
        return status;
    }
}

/**
 * Initializes the warehouse search node and runs its executor
 * on a separate thread while the navigation mission executes.
 *
 * Supports waypoint suggestion mode and autonomous warehouse
 * search with navigation retries, stationary scans, and final
 * person reporting.
 *
 * Cancels the executor and joins its thread before shutting
 * down ROS.
 */
int main (int argc, char **argv) {
    rclcpp::init(argc, argv);

    int result = 0;
    std::shared_ptr<WarehouseSearch> node;
    rclcpp::executors::MultiThreadedExecutor executor;
    std::thread spin_thread;
    
    try {
        node = std::make_shared<WarehouseSearch>();
        executor.add_node(node);
        spin_thread = std::thread([&executor]() {
            executor.spin();
        });
        result = runMission(*node);
    }
    catch (const std::exception &error) {
        std::fprintf(stderr, "warehouse_search failed: %s\n", error.what());
        result = 1;
    }
    executor.cancel();

    if (spin_thread.joinable()) {
        spin_thread.join();
    }
    if(rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return result;
}