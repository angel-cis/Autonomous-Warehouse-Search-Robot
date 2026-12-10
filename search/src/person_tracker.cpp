#include <search/person_tracker.hpp>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <utility>

using namespace std::chrono_literals;

namespace search {
namespace {

/**
 * Converts a ROS timestamp into seconds for comparing
 * detection and depth image timestamps.
 */
double seconds(const builtin_interfaces::msg::Time &t) {
    return static_cast<double>(t.sec) +
           1e-9 * static_cast<double>(t.nanosec);
}

/**
 * Rejects unset timestamps so placeholder sensor data
 * is not treated as a valid observation.
 */
bool hasStamp(const builtin_interfaces::msg::Time &t) {
    return t.sec != 0 || t.nanosec != 0;
}

/**
 * Checks whether a detection represents a person and
 * satisfies the minimum confidence threshold.
 */
bool isPerson(
    const vision_msgs::msg::Detection2D &detection,
    double min_score) {

    for (const auto &result : detection.results) {
        const auto &h = result.hypothesis;

        if ((h.class_id == "person" || h.class_id == "0") &&
            h.score >= min_score) {
            return true;
        }
    }

    return false;
}

/**
 * Counts tracks that satisfy the minimum number of
 * observations required for confirmation.
 */
std::size_t countConfirmed(
    const std::vector<search_core::Person> &people,
    int min_hits) {

    return static_cast<std::size_t>(std::count_if(
        people.begin(), people.end(),
        [min_hits](const search_core::Person &p) {
            return p.hits >= min_hits;
        }));
}

}  // namespace

PersonTracker::PersonTracker(rclcpp::Node &node)
: node_(node),
  tf_buffer_(std::make_shared<tf2_ros::Buffer>(node.get_clock())),
  tf_listener_(std::make_shared<tf2_ros::TransformListener>(*tf_buffer_)) {

    // Topics of the TurtleBot 4 warehouse simulation (nav2_minimal_tb4_sim).
    const auto depth_topic =
        node.declare_parameter<std::string>("depth_topic", "/rgbd_camera/depth_image");
    const auto info_topic =
        node.declare_parameter<std::string>("camera_info_topic", "/rgbd_camera/camera_info");
    const auto detections_topic =
        node.declare_parameter<std::string>("detections_topic", "/people/detections");

    // Normally empty: the frame comes from the image headers. Set it only if
    // the simulator stamps the images with a frame that TF does not know.
    camera_frame_ = node.declare_parameter<std::string>("camera_frame", "");

    min_confidence_ = node.declare_parameter<double>("min_confidence", 0.60);
    max_image_delta_ = node.declare_parameter<double>("max_image_delta_seconds", 0.08);
    torso_.min_depth_m = node.declare_parameter<double>("min_depth_m", 0.35);
    torso_.max_depth_m = node.declare_parameter<double>("max_depth_m", 8.0);
    torso_.min_valid_fraction = node.declare_parameter<double>("min_torso_valid_fraction", 0.25);
    torso_.min_consensus = node.declare_parameter<double>("min_torso_depth_consensus", 0.60);
    torso_.max_mad_m = node.declare_parameter<double>("max_torso_depth_mad_m", 0.35);
    center_offset_ = node.declare_parameter<double>("person_center_offset_m", 0.12);
    merge_radius_ = node.declare_parameter<double>("merge_radius_m", 0.60);
    min_hits_ = node.declare_parameter<int>("confirmation_hits", 2);
    min_frame_separation_ = node.declare_parameter<double>("min_frame_separation_seconds", 0.20);
    report_path_ = node.declare_parameter<std::string>("report_csv_path", "warehouse_people.csv");

    if (!std::isfinite(min_confidence_) ||
        min_confidence_ <= 0.0 || min_confidence_ > 1.0 ||

        !std::isfinite(max_image_delta_) ||
        max_image_delta_ <= 0.0 ||

        !std::isfinite(torso_.min_depth_m) ||
        !std::isfinite(torso_.max_depth_m) ||
        torso_.min_depth_m <= 0.0 ||
        torso_.max_depth_m <= torso_.min_depth_m ||

        !std::isfinite(torso_.min_valid_fraction) ||
        torso_.min_valid_fraction <= 0.0 ||
        torso_.min_valid_fraction > 1.0 ||

        !std::isfinite(torso_.min_consensus) ||
        torso_.min_consensus <= 0.0 ||
        torso_.min_consensus > 1.0 ||

        !std::isfinite(torso_.max_mad_m) ||
        torso_.max_mad_m < 0.0 ||

        !std::isfinite(center_offset_) ||
        center_offset_ < 0.0 || center_offset_ > 0.5 ||

        !std::isfinite(merge_radius_) ||
        merge_radius_ <= 0.0 ||

        min_hits_ < 2 ||

        !std::isfinite(min_frame_separation_) ||
        min_frame_separation_ < 0.0) {

        throw std::invalid_argument(
            "Invalid perception parameters (see config/warehouse.yaml)");
    }

    depth_sub_ = node.create_subscription<sensor_msgs::msg::Image>(
        depth_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
            onDepth(std::move(msg));
        });

    info_sub_ = node.create_subscription<sensor_msgs::msg::CameraInfo>(
        info_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
            std::lock_guard<std::mutex> lock(mutex_);
            camera_info_ = std::move(msg);
        });

    detections_sub_ = node.create_subscription<vision_msgs::msg::Detection2DArray>(
        detections_topic, rclcpp::QoS(10).reliable(),
        [this](vision_msgs::msg::Detection2DArray::ConstSharedPtr msg) {
            onDetections(std::move(msg));
        });

    marker_pub_ = node.create_publisher<visualization_msgs::msg::MarkerArray>(
        "/people/markers", rclcpp::QoS(5).reliable().transient_local());

    fusion_timer_ = node.create_wall_timer(100ms, [this] { processPending(); });
    marker_timer_ = node.create_wall_timer(500ms, [this] { publishMarkers(); });

    RCLCPP_INFO(node.get_logger(), "People: %s + %s + %s -> /people/markers",
        detections_topic.c_str(), depth_topic.c_str(), info_topic.c_str());
}

/**
 * Checks whether the required perception inputs have been
 * received before allowing the search mission to begin.
 */
bool PersonTracker::ready() const {
    std::lock_guard<std::mutex> lock(mutex_);

    return frames_seen_ >= 2 &&
           camera_info_ != nullptr &&
           !depth_frames_.empty();
}

/**
 * Returns a snapshot of confirmed person tracks while
 * protecting the shared tracking state.
 */
std::vector<search_core::Person> PersonTracker::confirmed() const {
    std::lock_guard<std::mutex> lock(mutex_);

    return search_core::confirmedPeople(people_, min_hits_);
}

/**
 * Receives timestamped depth images and maintains a bounded
 * history for synchronization with person detections.
 *
 * Supports 32FC1 depth in meters and 16UC1 depth in millimeters.
 * Clears queued images and detections when a simulation clock
 * reset is detected.
 */
void PersonTracker::onDepth(sensor_msgs::msg::Image::ConstSharedPtr msg) {
    if (!hasStamp(msg->header.stamp)) {
        return;
    }

    if (msg->encoding != "32FC1" && msg->encoding != "16UC1") {
        RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000,
            "Depth encoding '%s' not supported (expected 32FC1 or 16UC1)",
            msg->encoding.c_str());
        return;
    }

    const double stamp = seconds(msg->header.stamp);

    std::lock_guard<std::mutex> lock(mutex_);

    if (!depth_frames_.empty() &&
        stamp < seconds(depth_frames_.back()->header.stamp) - 1.0) {
        // The simulation restarted: drop frames from the old clock.
        depth_frames_.clear();
        pending_.clear();
    }

    depth_frames_.push_back(std::move(msg));

    while (depth_frames_.size() > 100 ||
           (depth_frames_.size() > 1 &&
            stamp - seconds(depth_frames_.front()->header.stamp) > 8.0)) {
        depth_frames_.pop_front();
    }
}

/**
 * Receives timestamped detection batches and queues nonempty
 * batches for synchronization with depth images and TF.
 *
 * Empty detection messages still count toward sensor readiness.
 * The pending queue is bounded to prevent excessive memory use.
 */
void PersonTracker::onDetections(
    vision_msgs::msg::Detection2DArray::ConstSharedPtr msg) {

    if (!hasStamp(msg->header.stamp)) {
        return;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    ++frames_seen_;  // The detector also publishes frames without people.

    if (msg->detections.empty()) {
        return;
    }

    pending_.push_back({std::move(msg), std::chrono::steady_clock::now()});

    while (pending_.size() > 30) {
        pending_.pop_front();
    }
}

/**
 * Synchronizes pending detection batches with the closest
 * timestamped depth image and corresponding camera-to-map
 * transform.
 *
 * Temporarily releases the state mutex while processing
 * snapshots of the sensor data to reduce lock contention.
 *
 * Retries observations for up to two seconds when matching
 * depth images, calibration, or TF transforms may still arrive.
 * Rejects incompatible calibration and camera frames.
 */
void PersonTracker::processPending() {
    std::deque<Pending> work;
    std::deque<sensor_msgs::msg::Image::ConstSharedPtr> frames;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr info;

    {
        std::lock_guard<std::mutex> lock(mutex_);
        work.swap(pending_);
        frames = depth_frames_;
        info = camera_info_;
    }

    if (work.empty()) {
        return;
    }

    const auto now = std::chrono::steady_clock::now();
    std::deque<Pending> retry;

    for (const auto &item : work) {
        const auto &msg = *item.detections;
        const double stamp = seconds(msg.header.stamp);

        // Give depth and TF up to 2 s to arrive.
        const bool can_wait = now - item.arrived < 2s;

        // The depth image taken closest in time to the color image.
        sensor_msgs::msg::Image::ConstSharedPtr depth;
        double gap = std::numeric_limits<double>::infinity();
        double newest = -std::numeric_limits<double>::infinity();

        for (const auto &frame : frames) {
            const double t = seconds(frame->header.stamp);
            newest = std::max(newest, t);

            if (std::abs(t - stamp) < gap) {
                gap = std::abs(t - stamp);
                depth = frame;
            }
        }

        if (!depth || !info || gap > max_image_delta_) {
            if (can_wait && (!info || newest < stamp + max_image_delta_)) {
                retry.push_back(item);  // A matching depth image may still arrive.
            } else {
                ++missing_depth_;
                RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000,
                    "No depth image within %.2f s of a detection", max_image_delta_);
            }
            continue;
        }

        // Setting camera_frame skips this check; it does not register the
        // images, so only use it when color and depth are already aligned.
        const bool same_frame = !camera_frame_.empty() ||
            (depth->header.frame_id == msg.header.frame_id &&
             info->header.frame_id == msg.header.frame_id);

        if (info->width != depth->width || info->height != depth->height || !same_frame) {
            ++rejected_calibration_;
            RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000,
                "Color, depth and camera_info must share one frame and resolution "
                "(detections '%s', depth '%s' %ux%u, camera_info '%s' %ux%u)",
                msg.header.frame_id.c_str(), depth->header.frame_id.c_str(),
                depth->width, depth->height,
                info->header.frame_id.c_str(), info->width, info->height);
            continue;
        }

        if (!(info->k[0] > 0) || !(info->k[4] > 0) ||
            !std::isfinite(info->k[0]) || !std::isfinite(info->k[4]) ||
            !std::isfinite(info->k[2]) || !std::isfinite(info->k[5])) {
            ++rejected_calibration_;
            continue;
        }

        // Where the camera was when the image was taken (the robot may be turning).
        const std::string &camera_frame =
            camera_frame_.empty() ? msg.header.frame_id : camera_frame_;

        geometry_msgs::msg::TransformStamped camera_to_map;

        try {
            camera_to_map = tf_buffer_->lookupTransform(
                "map", camera_frame, rclcpp::Time(msg.header.stamp));
        }
        catch (const tf2::TransformException &e) {
            if (can_wait) {
                retry.push_back(item);
            } else {
                ++rejected_tf_;
                RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000,
                    "No map <- %s transform at the image time: %s",
                    camera_frame.c_str(), e.what());
            }
            continue;
        }

        locate(msg, *depth, *info, camera_to_map);
    }

    if (!retry.empty()) {
        std::lock_guard<std::mutex> lock(mutex_);

        // Put retries back in front to keep time order.
        pending_.insert(pending_.begin(), retry.begin(), retry.end());

        while (pending_.size() > 30) {
            pending_.pop_front();
        }
    }
}

/**
 * Converts valid person detections into map-frame observations.
 *
 * Estimates torso depth, back-projects the bounding-box center
 * through the camera model, applies the timestamped TF transform,
 * and rejects implausible positions.
 *
 * Associates accepted observations with existing person tracks
 * and records newly confirmed people.
 */
void PersonTracker::locate(
    const vision_msgs::msg::Detection2DArray &msg,
    const sensor_msgs::msg::Image &depth,
    const sensor_msgs::msg::CameraInfo &info,
    const geometry_msgs::msg::TransformStamped &camera_to_map) {

    search_core::DepthImageView view;
    view.data = depth.data.data();
    view.size = depth.data.size();
    view.width = static_cast<int>(depth.width);
    view.height = static_cast<int>(depth.height);
    view.step = depth.step;
    view.float32 = depth.encoding == "32FC1";
    view.big_endian = depth.is_bigendian != 0;

    const double stamp = seconds(msg.header.stamp);

    for (const auto &detection : msg.detections) {
        if (!isPerson(detection, min_confidence_)) {
            continue;
        }

        const search_core::PixelBox box{
            detection.bbox.center.position.x,
            detection.bbox.center.position.y,
            detection.bbox.size_x,
            detection.bbox.size_y
        };

        const auto depth_m = search_core::torsoDepth(view, box, torso_);

        if (!depth_m) {
            ++rejected_depth_;
            continue;
        }

        // Pinhole model in the camera optical frame. The depth image sees the
        // front of the body, so move the point back along the viewing ray by
        // about half a torso to estimate where the person stands.
        geometry_msgs::msg::PointStamped in_camera;
        geometry_msgs::msg::PointStamped in_map;

        in_camera.header = msg.header;
        in_camera.header.frame_id = camera_to_map.child_frame_id;

        search_core::projectPixel(
            box.cx, box.cy, *depth_m + center_offset_,
            info.k[0], info.k[4], info.k[2], info.k[5],
            in_camera.point.x, in_camera.point.y, in_camera.point.z);

        tf2::doTransform(in_camera, in_map, camera_to_map);

        const auto &p = in_map.point;

        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            p.z < -0.25 || p.z > 2.6) {
            ++rejected_height_;  // Not at a plausible height for a person's body.
            continue;
        }

        std::lock_guard<std::mutex> lock(mutex_);

        const std::size_t confirmed_before = countConfirmed(people_, min_hits_);

        const int id = search_core::addObservation(
            people_,
            p.x,
            p.y,
            stamp,
            merge_radius_,
            min_frame_separation_,
            next_id_);

        if (id == 0) {
            continue;  // Second box on the same person in the same image.
        }

        ++accepted_;

        if (countConfirmed(people_, min_hits_) > confirmed_before) {
            for (const auto &person : people_) {
                if (person.id == id) {
                    RCLCPP_INFO(node_.get_logger(),
                        "Person confirmed at map (%.2f, %.2f) after %d detections",
                        person.x, person.y, person.hits);
                }
            }
        }
    }
}

/**
 * Publishes confirmed people as cylindrical markers in RViz.
 *
 * Marker IDs follow the confirmed report numbering. Removes
 * obsolete markers when previously separate person tracks merge.
 */
void PersonTracker::publishMarkers() {
    const auto people = confirmed();
    visualization_msgs::msg::MarkerArray array;
    const auto stamp = node_.now();

    for (const auto &person : people) {
        visualization_msgs::msg::Marker marker;

        marker.header.frame_id = "map";
        marker.header.stamp = stamp;
        marker.ns = "people";
        marker.id = person.id;
        marker.type = visualization_msgs::msg::Marker::CYLINDER;
        marker.action = visualization_msgs::msg::Marker::ADD;

        marker.pose.position.x = person.x;
        marker.pose.position.y = person.y;
        marker.pose.position.z = 0.85;
        marker.pose.orientation.w = 1.0;

        marker.scale.x = 0.5;
        marker.scale.y = 0.5;
        marker.scale.z = 1.7;

        marker.color.r = 0.1f;
        marker.color.g = 0.8f;
        marker.color.b = 0.2f;
        marker.color.a = 0.8f;

        array.markers.push_back(marker);
    }

    for (std::size_t id = people.size() + 1; id <= markers_shown_; ++id) {
        visualization_msgs::msg::Marker gone;

        gone.header.frame_id = "map";
        gone.header.stamp = stamp;
        gone.ns = "people";
        gone.id = static_cast<int>(id);
        gone.action = visualization_msgs::msg::Marker::DELETE;

        array.markers.push_back(gone);
    }

    markers_shown_ = people.size();
    marker_pub_->publish(array);
}

/**
 * Generates the final report of confirmed people, including
 * map-frame coordinates, detection counts, and position scatter.
 *
 * Writes the report to the configured CSV file and logs
 * diagnostic counters for accepted and rejected observations.
 */
void PersonTracker::printFinalReport() const {
    const auto people = confirmed();
    const auto log = node_.get_logger();

    RCLCPP_INFO(log, "FINAL LIST: %zu %s found",
        people.size(), people.size() == 1 ? "person" : "people");

    std::ofstream csv(report_path_);

    if (csv) {
        csv << "person,map_x_m,map_y_m,detections,observation_scatter_m\n";
    }

    for (const auto &p : people) {
        const double scatter = search_core::positionScatter(p);

        RCLCPP_INFO(log,
            "  Person %d: map x = %.2f, y = %.2f  (%d detections, scatter %.2f m)",
            p.id, p.x, p.y, p.hits, scatter);

        if (csv) {
            csv << p.id << ',' << p.x << ',' << p.y << ','
                << p.hits << ',' << scatter << '\n';
        }
    }

    RCLCPP_INFO(log,
        "Detections used: %llu. Rejected: depth %llu, frame/calibration %llu, TF %llu, "
        "height %llu, no depth image %llu",
        static_cast<unsigned long long>(accepted_.load()),
        static_cast<unsigned long long>(rejected_depth_.load()),
        static_cast<unsigned long long>(rejected_calibration_.load()),
        static_cast<unsigned long long>(rejected_tf_.load()),
        static_cast<unsigned long long>(rejected_height_.load()),
        static_cast<unsigned long long>(missing_depth_.load()));

    if (csv) {
        RCLCPP_INFO(log, "List also written to %s", report_path_.c_str());
    } else {
        RCLCPP_WARN(log, "Could not write %s", report_path_.c_str());
    }
}

}  // namespace search
