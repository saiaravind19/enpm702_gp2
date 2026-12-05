/**
* @file operator_node.hpp
* @brief Operator node: sends RESUME, PAUSE and RESUME on patrol_command at set times.
* @author Sai Achyut Madhira
*/

#pragma once
#include <chrono>
#include <cstdint>
#include <functional>
#include <gp2_interfaces/msg/patrol_command.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

namespace gp2_patrol {

/**
* @brief Sends a RESUME, then a PAUSE, then a RESUME again on patrol_command, each
* with a reason, at the times of its parameters. Uses a timer, never sleep.
*
* A 10 Hz timer of the node clock (create_timer) checks the schedule. The times
* count from the first reading of the node clock, now(). In Gazebo the
* node uses the simulation time, so each command comes at the same point of the
* patrol on every computer, however fast Gazebo runs.
*/
class OperatorNode : public rclcpp::Node {
public:
    /**
    * @brief Sets up the publisher, reads the three times and starts the 10 Hz check timer.
    */
    OperatorNode()
        : Node{"operator_node"},
          command_publisher_{
              create_publisher<gp2_interfaces::msg::PatrolCommand>("patrol_command", 10)},
          schedule_timer_{create_timer(
              std::chrono::milliseconds{100},
              std::bind(&OperatorNode::schedule_callback, this))} {
        load_schedule();
    }

private:
        /**
        * @brief One command of the schedule.
        */
    struct ScheduledCommand {
        double time_s;          ///< Seconds after the node clock starts.
        std::uint8_t command;   ///< PatrolCommand::PAUSE or PatrolCommand::RESUME.
        std::string reason;     ///< Why it is sent.
        bool sent;              ///< True once published, so each is sent once.
    };

    /**
    * @brief Declares resume_time_s, pause_time_s and resume_again_time_s and builds the schedule.
    */
    void load_schedule();

    /**
    * @brief Runs at 10 Hz: sends each command whose time has come, then stops when all are sent.
    */
    void schedule_callback();

    /**
    * @brief Publishes one command, stamped with now(), and logs it.
    * @param command PAUSE or RESUME (PatrolCommand constants).
    * @param reason Why it was sent.
    * @param elapsed_s Seconds since the node clock started, for the log.
    */
    void send_command(std::uint8_t command, const std::string &reason, double elapsed_s);

    rclcpp::Publisher<gp2_interfaces::msg::PatrolCommand>::SharedPtr command_publisher_;    ///< /patrol_command
    rclcpp::TimerBase::SharedPtr schedule_timer_;                                           ///< 10 Hz check of the schedule.

    std::vector<ScheduledCommand> schedule_{};      ///< RESUME, PAUSE, RESUME.
    std::optional<rclcpp::Time> start_time_{};      ///< First nonzero reading of now().
};

}
