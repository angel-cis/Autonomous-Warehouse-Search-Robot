#include <search/core.hpp>
#include <navigation/navigation.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/exceptions.h>
#include <tf2/utils.h>
#include <tf2/LinearMath/Quaternion.h>
#include <algorithm>
#include <atomic>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <cstdio>
#include <stdexcept>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <iomanip>
#include <string>
#include <thread>
#include <utility>
#include <vector>
using namespace std::chrono_literals;
using search::core::Waypoint;

namespace {
    /**
     * Default warehouse survey route. Entries are map-frame coordinates in
     * [x, y, yaw_radians] form and can be replaced by the waypoints parameter.
     */
    const std::vector<Waypoint> WAREHOUSE_WAYPOINTS = {
        // {map_x, map_y, start_yaw_radians},  // Measure in RViz
    };

    constexpr double PI = search_core::PI;

    /**
     * Converts a ROS timestamp to a floating-point number of seconds. This
     * keeps comparisons and tolerances in one representation.
     */
    double seconds(const builtin_interfaces::msg::Time &time) {
        return static_cast<double>(time.sec) + 1e-9 * static_cast<double>(time.nanosec);
    }

    /**
     * Reports whether a message carries a nonzero timestamp. Unsynchronized
     * or placeholder frames are ignored rather than treated as recent sensor data.
     */
    bool hasStamp(const builtin_interfaces::msg::Time &stamp) { return t.sec!=0 || t.nanosec!=0; }

    /**
     * Converts a navigation waypoint into a map-frame ROS pose. The waypoint
     * yaw is applied around the map z-axis using a quaternion.
     */
    geometry_msgs::msg::Pose::SharedPtr poseAt(const Waypoint &w) {
        auto out = std::make_shared<geometry_msgs::msg::Pose>();
        out->position.x = w.map_x;
        out->position.y = w.map_y;
        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, w.start_yaw_radians);
        out->orientation = tf2::toMsg(q);
        return out;
    }
}

const double PI = search_core::PI;
double seconds(const builtin_interfaces::msg::Time &time) {
    return static_cast<double>(time.sec) + 1e-9 * static_cast<double>(time.nanosec);
}
bool hasStamp(const builtin_interfaces::msg::Time &stamp) { return stamp.sec!=0 || stamp.nanosec!=0; }
geometry_msgs::msg::Pose::SharedPtr poseAt(const Waypoint &w) {
    auto out = std::make_shared<geometry_msgs::msg::Pose>();
    out->position.x = w.map_x;
    out->position.y = w.map_y;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, w.start_yaw_radians);
    out->orientation = tf2::toMsg(q);
    return out;
}

/**
 * Coordinates warehouse exploration, sensor synchronization, person
 * localization, TF lookup, duplicate merging, and report generation.
 */
class WarehouseSearch : public rclcpp::Node {
public:
    /**
     * Declares runtime configuration, initializes TF, and connects sensor
     * subscriptions. ROS parameters allow the search behavior and thresholds
     * to be tuned without rebuilding the node.
     */
    WarehouseSearch() : Node("warehouse_search"),
        // Initialize subscribers, publishers, and action clients here
        tf_buffer_(std::make_shared<tf2_ros::Buffer>(get_clock())),
        tf_listener_(std::make_shared<tf2_ros::TransformListener>(*tf_buffer_)) {
            /**
             * Topic names are configurable so sensor and detector remapping
             * remain independent of the node implementation.
             */
            const auto depth_topic=declare_parameter<std::string>("depth_topic", "/camera/depth/image_raw");
            const auto info_topic=declare_parameter<std::string>("camera_info_topic", "/camera/depth/camera_info");
            const auto detection_topic=declare_parameter<std::string>("detection_topic", "/people/detections");
            const auto map_topic=declare_parameter<std::string>("map_topic", "/map");

            /**
             * Detection and scan thresholds control confidence requirements,
             * depth bounds, duplicate merging, frame separation, and scan timing.
             */
            min_confidence_ = declare_parameter<double>("min_confidence", 0.6);
            sync_tolerance_ = declare_parameter<double>("max_image_delta_seconds", 0.08);
            min_depth_ = declare_parameter<double>("min_depth_meters", 0.35);
            max_depth_ = declare_parameter<double>("max_depth_meters", 8.0);
            merge_radius_ = declare_parameter<double>("merge_radius_meters", 0.6);
            min_hits_ = declare_parameter<int>("min_hits", 2);
            frame_separator_ = declare_parameter<double>("min_frame_separator_seconds", 0.2);
            reliable_range_ = declare_parameter<double>("reliable_range_meters", 3.0);
            fov_deg_ = declare_parameter<double>("camera_fov_degrees", 70.0);
            scan_views_ = declare_parameter<int>("scan_views", 8);
            scan_pause_ = declare_parameter<double>("scan_pause_seconds", 2.0);
            nav_timeout_ = declare_parameter<double>("nav_timeout_seconds", 180.0);
            spin_timeout_ = declare_parameter<double>("spin_timeout_seconds", 45.0);
            retry_offset_ = declare_parameter<double>("retry_offset_meters", 0.55);
            clear_radius_ = declare_parameter<double>("clear_radius_meters", 0.32);
            require_map_ = declare_parameter<bool>("require_map", true);
            suggest_only_ = declare_parameter<bool>("suggest_waypoints_only", false);
            suggest_max_ = declare_parameter<int>("suggest_waypoints_max", 24);

            /**
             * Validates the warehouse origin before navigation begins. The
             * origin stores the starting position and yaw as [x, y, yaw].
             */
            const auto initial_value = declare_parameter<std::vector<double>>("warehouse_initial_waypoints",
                std::vector<double>{2.12, -21.3, 1.57});
            if(initial_value.size()!=3 || !std::all_of(initial_value.begin(), initial_value.end(), [](double v){ return std::isfinite(v); })) {
                throw std::runtime_error("warehouse_initial_position must contain exactly 3 finite values: x, y, yaw_radians");
            }
            default_inital_ = {initial_value[0], initial_value[1], initial_value[2]};

            /**
             * Loads the optional report path and waypoint override. A waypoint
             * override must contain complete triples of map x, map y, and yaw.
             */
            const auto waypoints_path = declare_parameter<std::string>("report_csv_path", "warehouse_people_report.csv");
            report_path_ = report_path;
            auto flat = declare_parameter<std::vector<double>>("waypoints", std::vector<double>{});
            waypoints_ = WAREHOUSE_WAYPOINTS;
            if(flat.size()%3!=0) {
                throw std::runtime_error("waypoints parameter must contain a multiple of 3 values [x, y, yaw_radians]");
                waypoints_.clear();
                for (size_t i=0; i<flat.size(); i+=3) {
                    waypoints_.emplace_back(flat[i], flat[i+1], flat[i+2]);
                }
            }
            if (scan_views_ < 2 || scan_views_ > 36 || sync_tolerance_ < 0.0 || min_depth_ < 0.0 || max_depth_ <= min_depth_ || reliable_range_ <= 0.0 || scan_pause_ < 0.0 || fov_deg_ <= 0.0 || fov_deg_ >= 180.0) {
                throw std::runtime_error("Invalid parameter values for scan_views, sync_tolerance, min_depth, max_depth, reliable_range, scan_pause, or fov_deg");
            }

            /**
             * Sensor and detector subscriptions feed the depth image, camera
             * calibration, and detection stream used for person localization.
             * Sensor callbacks run as the ROS executor invokes this node.
             */
            depth_sub_ = create_subscription<sensor_msgs::msg::Image>(depth_topic,rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Image::SharedPtr msg) {
                onDepth(msg);
            });
            info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(info_topic,rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::CameraInfo::SharedPtr msg) {
                std::lock_guard<std::mutex> lk(mutex); camera_info_ = std::move(msg);
            });
            detection_sub_ = create_subscription<vision_msgs::msg::Detection2DArray>(detections_topic,rclcpp::QoS(10).reliable(), [this](vision_msgs::msg::Detection2DArray::ConstSharedPtr msg) {
                if (!hasStamp(msg->header.stamp)) return;
                ++received_frames_;
                if (msg->detections.empty()) return;
                pending_.push_back({std::move(msg), std::chrono::steady_clock::now()});
                while (pending_.size() > 30) pending_.pop_front();
            });

            /**
             * Detection frames are counted and queued separately from depth
             * and camera calibration callbacks. Empty frames do not enter the
             * localization pipeline, and the queue keeps only recent samples.
             */
            detections_sub_ = create_subscription<vision_msgs::msg::Detection2DArray>(detection_topic,rclcpp::QoS(10).reliable(), [this](vision_msgs::msg::Detection2DArray::ConstSharedPtr msg) {
                if (!hasStamp(msg->header.stamp)) return;
                frames_seen_.fetch_add(1);
                if (msg->detections.empty()) return;
                pending_.push_back({msg,std::chrono::steady_clock::now()});
                while (pending_.size() > 30) pending_.pop_front();
            });

            /**
             * Map updates and visualization publishers stay separate from
             * sensor subscriptions. Timers drain pending detections and redraw
             * confirmed-person markers at a lower, bounded cadence.
             */
            map_sub_=create_subscription<nav_msgs::msg::OccupancyGrid>(map_topic,rclcpp::QoS(1).reliable().transient_local(), [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
                std::lock_guard<std::mutex> lk(mutex); map_ = std::move(msg);
            });
            markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/people/markers", rclcpp::QoS(5).reliable().transient_local());
            cov_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/people/covariances", rclcpp::QoS(5).reliable().transient_local());
            fusion_timer_ = create_wall_timer(100ms, [this]() { processPending(); });
            marker_timer_ = create_wall_timer(500ms, [this]() { publishMarkers(); });
            RCLCPP_INFO(get_logger(), "Warehouse search node initialized. Subscribed to %s, %s, %s, and publishing markers to /people/markers.", depth_topic.c_str(), info_topic.c_str(), detection_topic.c_str());
        }

        /**
         * Supplies the configured warehouse start pose to navigation callers.
         * This is a convenience over converting the waypoint again at each site.
         */
        geometry_msgs::msg::Pose defaultInitialPose() const {
            return *poseAt(default_inital_);
        }

        /**
         * Reports whether the occupancy grid has arrived. Callers use this to
         * gate grid-dependent navigation instead of constructing partial plans.
         */
        bool mapAvailable() const {
            std::lock_guard<std::map_mutex> lk(map_mutex);
            return bool(map_);
        }

        /**
         * Indicates whether an active warehouse search requires a live map.
         * Suggest-only mode can remain useful even when no grid is needed.
         */
        bool needsMap() const {
            return require_map_;
        }

        /**
         * Reports whether navigation planning should stop after suggesting
         * waypoints instead of executing the full warehouse survey.
         */
        bool suggestWaypointsOnly() const {
            return suggest_only_;
        }

        /**
         * Exposes the configured survey route. Existing values are not copied
         * or mutated here; callers may only inspect the node's waypoint list.
         */
        const std::vector<Waypoint>& waypoints() const {
            return waypoints_;
        }

        /**
         * Returns an independent grid snapshot for planning code. A missing map
         * is represented explicitly rather than as an invalid or empty grid.
         */
        std::optional<search_core::Grid> grid() const {
            std::lock_guard<std::map_mutex> lk(map_mutex);
            if (!map_) return std::nullopt;
            search_core::Grid grid;
            grid.width = static_cast<int>(map_->info.width);
            grid.height = static_cast<int>(map_->info.height);
            grid.resolution = map_->info.resolution;
            grid.origin_x = map_->info.origin.position.x;
            grid.origin_y = map_->info.origin.position.y;
            grid.origin_yaw = tf2::getYaw(map_->info.origin.orientation);
            grid.data = map_->data;
            return grid;
        }
    }