/**
* @file patrol_status_node.hpp
* @brief Patrol status node: keeps whether the patrol is paused and publishes it.
* @author Sai Achyut Madhira
*/

#pragma once
#include <chrono>
#include <functional>
#include <gp2_interfaces/msg/patrol_command.hpp>
#include <gp2_interfaces/msg/patrol_status.hpp>
#include <rclcpp/rclcpp.hpp>

namespace gp2_patrol {

/**
* @brief Keeps whether the patrol is paused, from the PAUSE and RESUME commands
* on patrol_command, and publishes it on patrol_status at 2 Hz.
*
* The timer runs on the node clock (create_timer). The patrol starts paused.
* A change is also published at once, so mission_node
* does not wait up to 0.5 s for the next tick.
*/
class PatrolStatusNode : public rclcpp::Node {
public:
        /**
        * @brief Sets up the command subscription, the status publisher and the 2 Hz timer.
        */
    PatrolStatusNode()
        : Node{"patrol_status_node"},
          command_subscription_{create_subscription<gp2_interfaces::msg::PatrolCommand>(
              "patrol_command", 10,
              std::bind(&PatrolStatusNode::command_callback, this, std::placeholders::_1))},
          status_publisher_{
              create_publisher<gp2_interfaces::msg::PatrolStatus>("patrol_status", 10)},
          status_timer_{create_timer(
              std::chrono::milliseconds{500},
              std::bind(&PatrolStatusNode::publish_status, this))} {
        RCLCPP_INFO(get_logger(), "patrol status ready: patrol paused");
    }

private:
        /**
        * @brief PAUSE pauses the patrol, RESUME resumes it. Logs what happened.
        * @param command Incoming command. Unknown commands are ignored.
        */
    void command_callback(const gp2_interfaces::msg::PatrolCommand &command);

    /**
    * @brief Publishes the current paused value. Runs at 2 Hz and after each change.
    */
    void publish_status();

    rclcpp::Subscription<gp2_interfaces::msg::PatrolCommand>::SharedPtr command_subscription_;
    rclcpp::Publisher<gp2_interfaces::msg::PatrolStatus>::SharedPtr status_publisher_;
    rclcpp::TimerBase::SharedPtr status_timer_;

    bool paused_{true};
};

}
