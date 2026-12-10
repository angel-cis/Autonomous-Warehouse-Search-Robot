
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <navigation/navigation.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include <cmath>
#include <memory>
#include <vector>

#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>

#include <chrono>
#include <thread>


using Pose = geometry_msgs::msg::Pose;




/**
 * Builds a map-frame goal pose at (x, y) facing yaw. Only z and w of the
 * quaternion are set, which is a pure rotation about the vertical axis.
 */
Pose::SharedPtr makePose(double x, double y, double yaw = 0.0)
{
    auto pose = std::make_shared<Pose>();

    pose->position.x = x;
    pose->position.y = y;
    pose->orientation.z = std::sin(yaw / 2.0);
    pose->orientation.w = std::cos(yaw / 2.0);

    return pose;
}

/**
 * Has no timeout: if the Nav2 task never completes, this never returns. It
 * also polls without sleeping, which keeps a CPU core busy while it waits.
 * search_node.cpp has a version that takes a timeout and sleeps between
 * polls.
 */
bool waitForSuccess(Navigator& navigator)
{
    while (rclcpp::ok() && !navigator.IsTaskComplete())
    {
    }

    return rclcpp::ok() &&
           navigator.GetResult() ==
           rclcpp_action::ResultCode::SUCCEEDED;
}
/**
 * Reads where the robot actually is (map -> base_link) instead of assuming a
 * fixed start, so "return home" goes back to the real starting point.
 * Retries for about 4 s while localization comes up, and returns nullptr if
 * the transform never appears.
 */
Pose::SharedPtr getRobotPose(
    tf2_ros::Buffer& tfBuffer, Navigator& navigator
){
    for(int attempt = 0; attempt < 20 && rclcpp::ok(); attempt++){
        try{
            auto transform = tfBuffer.lookupTransform(
                "map", "base_link", tf2::TimePointZero
            );
            auto pose = std::make_shared<Pose>();

            pose->position.x = transform.transform.translation.x;
            pose->position.y = transform.transform.translation.y;
            pose->position.z = transform.transform.translation.z;
            pose->orientation = transform.transform.rotation;

            RCLCPP_INFO(
                navigator.get_logger(),
                "TF2 Robot Pose: x=%.3f, y=%.3f, z=%.3f",
                pose->position.x,
                pose->position.y,
                pose->position.z
            );
            
            return pose;
        }catch(const tf2::TransformException& ex){
            
            RCLCPP_WARN(
                navigator.get_logger(),
                "Waiting for robot pose: %s",
                ex.what()
            );
            std::this_thread::sleep_for(
                std::chrono::milliseconds(200)
            );

        }
    }
    return nullptr;
}


/**
 * Standalone navigation smoke test with no perception: reads the start pose
 * from TF, visits two hard-coded test waypoints with a full spin at each,
 * then drives back to the start. search_node.cpp is the configurable version
 * of this route. Exits 0 once it starts driving, even if a waypoint or the
 * return home fails.
 */
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    Navigator navigator(true, false);

    tf2_ros::Buffer tfBuffer(navigator.get_clock());
    tf2_ros::TransformListener tfListener(tfBuffer);

    // Give TF2 time to receive transforms
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // Retrieve the robot's actual starting pose
    auto start = getRobotPose(tfBuffer, navigator);

    if (!start)
    {
        RCLCPP_ERROR(
            navigator.get_logger(),
            "Could not determine starting pose"
        );

        rclcpp::shutdown();
        return 1;
    }

    // Initialize Navigator using the retrieved pose
    navigator.SetInitialPose(start);
    navigator.WaitUntilNav2Active();

    if(!start){
        RCLCPP_ERROR(
            navigator.get_logger(),
            "Could not determine starting pose"
        );

        rclcpp::shutdown();
        return 1;
    }else{
        RCLCPP_INFO(
            navigator.get_logger(),
            "Starting pose: x=%.3f y=%.3f",
            start->position.x,
            start->position.y
        );
    }



    // Temporary coordinates for testing
    //auto start = makePose(2.120, -21.300, 1.570);

    std::vector<Pose::SharedPtr> waypoints;

    // Test waypoints 0.5 m and 1.0 m ahead of the usual warehouse spawn pose
    // (2.12, -21.3, facing +y).
    waypoints.push_back(makePose(2.120, -20.800, 1.570));
    waypoints.push_back(makePose(2.120, -20.300, 1.570));


    constexpr double fullTurn = 6.283185307179586;

    // Visit every waypoint. Unlike search_node, a failed goal or spin is
    // logged and skipped rather than ending the run.
    for (size_t i = 0; i < waypoints.size(); i++){
        RCLCPP_INFO(
            navigator.get_logger(),
            "Navigating to waypoint: %zu", i + 1
        );

        bool reached = navigator.GoToPose(waypoints[i]) && waitForSuccess(navigator);
        if (reached){
            RCLCPP_INFO(
                navigator.get_logger(),
                "Waypoint reached: %zu", i + 1
            );

            bool spun = navigator.Spin(fullTurn) &&
                        waitForSuccess(navigator);

            if (!spun){
                RCLCPP_WARN(
                    navigator.get_logger(),
                    "Spin failed at waypoint: %zu", i + 1
                );
            }
        }else{
            RCLCPP_WARN(
                navigator.get_logger(),
                "Navigation failed at waypoint: %zu", i + 1
            );
            continue;
        }
    }

    // Return home after all waypoints
    RCLCPP_INFO(
        navigator.get_logger(),
        "Returning to starting pose"
    );

    bool returned = navigator.GoToPose(start) && waitForSuccess(navigator);

    if (returned){
        RCLCPP_INFO(
            navigator.get_logger(),
            "Returned home successfully"
        );

    }else{
        RCLCPP_ERROR(
            navigator.get_logger(),
            "Failed to return home"
        );
    }

    rclcpp::shutdown();
    return 0;
}
