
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




Pose::SharedPtr makePose(double x, double y, double yaw = 0.0)
{
    auto pose = std::make_shared<Pose>();

    pose->position.x = x;
    pose->position.y = y;
    pose->orientation.z = std::sin(yaw / 2.0);
    pose->orientation.w = std::cos(yaw / 2.0);

    return pose;
}

bool waitForSuccess(Navigator& navigator)
{
    while (rclcpp::ok() && !navigator.IsTaskComplete())
    {
    }

    return rclcpp::ok() &&
           navigator.GetResult() ==
           rclcpp_action::ResultCode::SUCCEEDED;
}

// Pose::SharedPtr getRobotPose(
//     tf2_ros::Buffer& tfBuffer, Navigator& navigator
// ){
//     for(int attempt = 0; attempt < 20 && rclcpp::ok(); attempt++){
//         try{
//             auto transform = tfBuffer.lookupTransform(
//                 "map", "base_link", tf2::TimePointZero
//             );
//             auto pose = std::make_shared<Pose>();

//             pose->position.x = transform.transform.translation.x;
//             pose->position.y = transform.transform.translation.y;
//             pose->position.z = transform.transform.translation.z;
//             pose->orientation = transform.transform.rotation;

//             RCLCPP_INFO(
//                 navigator.get_logger(),
//                 "TF2 Robot Pose: x=%.3f, y=%.3f, z=%.3f",
//                 pose->position.x,
//                 pose->position.y,
//                 pose->position.z
//             );
            
//             return pose;
//         }catch(const tf2::TransformException& ex){
            
//             RCLCPP_WARN(
//                 navigator.get_logger(),
//                 "Waiting for robot pose: %s",
//                 ex.what()
//             );
//             std::this_thread::sleep_for(
//                 std::chrono::milliseconds(200)
//             );

//         }
//     }
//     return nullptr;
// }


Pose::SharedPtr getRobotPose(
    tf2_ros::Buffer& tfBuffer,
    Navigator& navigator)
{
    Pose::SharedPtr previousPose = nullptr;
    int stableCount = 0;

    for (int attempt = 0; attempt < 50 && rclcpp::ok(); attempt++)
    {
        try
        {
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
                "Pose sample: x=%.3f y=%.3f",
                pose->position.x,
                pose->position.y
            );

            if (previousPose)
            {
                double dx = pose->position.x - previousPose->position.x;
                double dy = pose->position.y - previousPose->position.y;

                if (std::hypot(dx, dy) < 0.05)
                {
                    stableCount++;
                }
                else
                {
                    stableCount = 0;
                }
            }

            previousPose = pose;

            // Require five consecutive agreeing measurements
            if (stableCount >= 4)
            {
                RCLCPP_INFO(
                    navigator.get_logger(),
                    "Stable starting pose: x=%.3f y=%.3f",
                    pose->position.x,
                    pose->position.y
                );

                return pose;
            }
        }
        catch (const tf2::TransformException& ex)
        {
            stableCount = 0;
            previousPose = nullptr;

            RCLCPP_WARN(
                navigator.get_logger(),
                "Waiting for TF2: %s",
                ex.what()
            );
        }

        std::this_thread::sleep_for(
            std::chrono::milliseconds(200)
        );
    }

    return nullptr;
}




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

//Test waypoints
    waypoints.push_back(makePose(2.120, -20.800, 1.570));
    waypoints.push_back(makePose(2.120, -20.300, 1.570));

    // double qz = start->orientation.z;
    // double qw = start->orientation.w;
    // double yaw = 2.0 * std::atan2(qz, qw);
    // waypoints.push_back(makePose(
    //     start->position.x + 0.5 * std::cos(yaw),
    //     start->position.y + 0.5 * std::sin(yaw),
    //     yaw
    // ));
    // waypoints.push_back(makePose(
    //     start->position.x + 1.0 * std::cos(yaw),
    //     start->position.y + 1.0 * std::sin(yaw),
    //     yaw
    // ));

//////////////

    constexpr double fullTurn = 6.283185307179586;

    // Visit every waypoint
    for (int i = 0; i < waypoints.size(); i++){
        RCLCPP_INFO(
            navigator.get_logger(),
            "Navigating to waypoint: %d", i + 1
        );

        bool reached = navigator.GoToPose(waypoints[i]) && waitForSuccess(navigator);

        if (reached){
            RCLCPP_INFO(
                navigator.get_logger(),
                "Waypoint reached: %d", i + 1
            );

            bool spun = navigator.Spin(fullTurn) &&
                        waitForSuccess(navigator);

            if (!spun){
                RCLCPP_WARN(
                    navigator.get_logger(),
                    "Spin failed at waypoint: %d", i + 1
                );
            }
        }else{
            RCLCPP_WARN(
                navigator.get_logger(),
                "Navigation failed at waypoint: %d", i + 1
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
