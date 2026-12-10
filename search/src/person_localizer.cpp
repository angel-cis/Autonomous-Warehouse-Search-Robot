#include <search/person_tracker.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <cstdio>
#include <exception>
#include <memory>
#include <string>

/**
 * Standalone ROS node that hosts a search::PersonTracker. The tracker does
 * the detection, depth, and TF fusion; this node only gives it a ROS node
 * to run on and adds a way to request the report. It is perception only
 * and never sends navigation goals.
 */
class PersonLocalizer : public rclcpp::Node {

public:
  /**
   * Builds the tracker against this node so it can set up its parameters
   * and topics here, then advertises the ~/report service. An exception
   * thrown while building the tracker propagates to main().
   */
  PersonLocalizer()
  : Node("person_localizer"), tracker_(*this) {
    // Lets an operator get the confirmed-person list mid-run without
    // stopping the node. The full list goes to the log; the response only
    // carries the count.
    report_service_ = create_service<std_srvs::srv::Trigger>(
      "~/report",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response
      ){
        tracker_.printFinalReport();
        response->success = true;
        response -> message = std::to_string(tracker_.confirmed().size()) +
        " people; list printed in the node's log";
      }
    );
    RCLCPP_INFO(get_logger(), "Perception only: this node never sends navigation goals");
  }

  /**
   * Gives main() access to the tracker so it can print the final report
   * once spinning stops.
   */
  search::PersonTracker & tracker() {
    return tracker_;
  }
private:

  /** Owns all person localization state for this node. */
  search::PersonTracker tracker_;

  /** Handles ~/report requests (std_srvs/Trigger). */
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr report_service_;
};

int main(int argc,char **argv){
  rclcpp::init(argc,argv);
  std::shared_ptr<PersonLocalizer> node;
  // Only construction is guarded: a startup failure, such as invalid
  // parameters, exits with an error instead of spinning a half-built node.
  try {
    node = std::make_shared<PersonLocalizer>();
  }
  catch (const std::exception &error) {
    std::fprintf(stderr, "person_localizer failed: %s\n", error.what());
    rclcpp::shutdown();
    return 1;
  }

  // Runs until shutdown (e.g. Ctrl+C), then writes the final report once.
  rclcpp::spin(node);
  node->tracker().printFinalReport();

  rclcpp::shutdown();
  return 0;
}
