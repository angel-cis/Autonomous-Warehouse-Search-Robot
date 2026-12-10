#pragma once

/**
 * Shared person localization and tracking pipeline used by
 * search_node and person_localizer.
 *
 * Estimates torso depth from person detections, projects image
 * coordinates into 3D using camera calibration, and transforms
 * observations into the map frame using timestamped TF2 transforms.
 *
 * Associates observations with existing person tracks, publishes
 * confirmed people as RViz markers, and generates a final CSV report.
 */

#include <search/core.hpp>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace search {

class PersonTracker {
public:
    /**
     * Initializes the perception parameters, sensor subscriptions,
     * TF listener, marker publisher, and processing timers using
     * the supplied ROS node.
     */
    explicit PersonTracker(rclcpp::Node &node);

    /**
     * Indicates whether the required detection, depth, and camera
     * calibration inputs have been received.
     */
    bool ready() const;

    /**
     * Returns confirmed person tracks that satisfy the configured
     * minimum detection count.
     */
    std::vector<search_core::Person> confirmed() const;

    /**
     * Prints confirmed person tracks and writes their positions
     * and detection counts to the configured CSV report.
     */
    void printFinalReport() const;

    /**
     * Provides access to the shared TF buffer for localization.
     */
    tf2_ros::Buffer &tfBuffer() const {
        return *tf_buffer_;
    }

private:
    /**
     * Stores a detection batch while waiting for matching depth
     * images or timestamped TF transforms.
     */
    struct Pending {
        vision_msgs::msg::Detection2DArray::ConstSharedPtr detections;
        std::chrono::steady_clock::time_point arrived;
    };

    void onDepth(sensor_msgs::msg::Image::ConstSharedPtr msg);

    void onDetections(
        vision_msgs::msg::Detection2DArray::ConstSharedPtr msg);

    void processPending();

    void locate(
        const vision_msgs::msg::Detection2DArray &msg,
        const sensor_msgs::msg::Image &depth,
        const sensor_msgs::msg::CameraInfo &info,
        const geometry_msgs::msg::TransformStamped &camera_to_map);

    void publishMarkers();

    // ROS node reference and perception configuration.
    rclcpp::Node &node_;

    double min_confidence_ = 0.60;
    double max_image_delta_ = 0.08;
    double merge_radius_ = 0.60;
    double min_frame_separation_ = 0.20;
    double center_offset_ = 0.12;
    int min_hits_ = 2;

    std::string report_path_;
    std::string camera_frame_;

    search_core::TorsoDepthOptions torso_;

    // TF buffer and listener, shared with search_node's robot-pose lookup.
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Tracking state, guarded by mutex_.
    mutable std::mutex mutex_;

    std::deque<sensor_msgs::msg::Image::ConstSharedPtr> depth_frames_;
    std::deque<Pending> pending_;

    sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info_;

    std::vector<search_core::Person> people_;

    // search_core::addObservation() returns 0 for a rejected observation,
    // so track ids must start at 1.
    int next_id_ = 1;
    int frames_seen_ = 0;

    std::size_t markers_shown_ = 0;

    // Diagnostic counters.
    std::atomic<uint64_t> accepted_{0};
    std::atomic<uint64_t> rejected_depth_{0};
    std::atomic<uint64_t> rejected_calibration_{0};
    std::atomic<uint64_t> rejected_tf_{0};
    std::atomic<uint64_t> rejected_height_{0};
    std::atomic<uint64_t> missing_depth_{0};

    // ROS subscriptions, publisher, and timers.
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;

    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;

    rclcpp::Subscription<
        vision_msgs::msg::Detection2DArray>::SharedPtr detections_sub_;

    rclcpp::Publisher<
        visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

    rclcpp::TimerBase::SharedPtr fusion_timer_;
    rclcpp::TimerBase::SharedPtr marker_timer_;
};

}  // namespace search
