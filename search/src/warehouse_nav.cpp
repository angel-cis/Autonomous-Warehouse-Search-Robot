
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <navigation/navigation.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include <cmath>
#include <memory>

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

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    Navigator navigator(true, false);

    // Temporary coordinates for testing
    auto start = makePose(2.120, -21.300, 1.570);
    auto waypoint = makePose(2.120, -20.300, 1.570);

    navigator.SetInitialPose(start);
    navigator.WaitUntilNav2Active();

    RCLCPP_INFO(navigator.get_logger(),
                "Navigating to test waypoint");

    bool reached = navigator.GoToPose(waypoint) &&
                   waitForSuccess(navigator);

    if (reached)
    {
        RCLCPP_INFO(navigator.get_logger(),
                    "Waypoint reached. Starting scan.");

        constexpr double fullTurn = 6.283185307179586;

        if (!navigator.Spin(fullTurn) ||
            !waitForSuccess(navigator))
        {
            RCLCPP_WARN(navigator.get_logger(),
                        "Spin was unsuccessful");
        }
    }
    else
    {
        RCLCPP_WARN(navigator.get_logger(),
                    "Waypoint navigation failed");
    }

    RCLCPP_INFO(navigator.get_logger(),
                "Returning to starting pose");

    if (navigator.GoToPose(start) &&
        waitForSuccess(navigator))
    {
        RCLCPP_INFO(navigator.get_logger(),
                    "Returned home successfully");
    }
    else
    {
        RCLCPP_ERROR(navigator.get_logger(),
                     "Failed to return home");
    }

    rclcpp::shutdown();
    return 0;
}
