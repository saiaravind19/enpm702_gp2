#include "gp2_patrol/patrol_status_node.hpp"

namespace gp2_patrol {

using gp2_interfaces::msg::PatrolCommand;

void PatrolStatusNode::command_callback(const PatrolCommand &command) {
    if (command.command == PatrolCommand::PAUSE) {
        paused_ = true;
        RCLCPP_INFO_STREAM(get_logger(), "patrol paused (" << command.reason << ")");
    } else if (command.command == PatrolCommand::RESUME) {
        paused_ = false;
        RCLCPP_INFO_STREAM(get_logger(), "patrol resumed (" << command.reason << ")");
    } else {
        // neither PAUSE nor RESUME: ignore it
        RCLCPP_WARN_STREAM(get_logger(), "unknown patrol command "
                                             << static_cast<int>(command.command) << " ignored");
        return;
    }
    // publish the change now, not at the next 2 Hz tick
    publish_status();
}

void PatrolStatusNode::publish_status() {
    gp2_interfaces::msg::PatrolStatus status{};
    status.paused = paused_;
    status_publisher_->publish(status);
}

}
