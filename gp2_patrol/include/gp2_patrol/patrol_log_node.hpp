/**
 * @file patrol_log_node.hpp
 * @brief Patrol log node: counts inspection results and logs them every 2 s.
 * @author Sai Aravind Chinthanippu, Anirban Bhaumik
 */

#pragma once
#include <array>
#include <chrono>
#include <functional>
#include <gp2_interfaces/msg/inspection_report.hpp>
#include <rclcpp/rclcpp.hpp>

namespace gp2_patrol {

/**
 * @brief Counts inspection results and logs the counts every 2 s.
 *
 * As in GP1, with the fifth result of GP2, RESULT_NOT_REACHED. The log timer
 * sleeps 1.5 s to simulate slow work. The subscription and the timer share the
 * default (mutually exclusive) callback group.
 */
class PatrolLogNode : public rclcpp::Node {
public:
    /**
     * @brief Sets up the inspection_report subscription and the 2 s log timer.
     */
    PatrolLogNode()
        : Node{"patrol_log_node"},
          report_subscription_{create_subscription<gp2_interfaces::msg::InspectionReport>(
              "inspection_report", 10,
              std::bind(&PatrolLogNode::report_callback, this, std::placeholders::_1))},
          log_timer_{create_wall_timer(
              std::chrono::seconds{2},
              std::bind(&PatrolLogNode::log_timer_callback, this))} {}

private:
    /**
     * @brief Adds the report to the count for its result.
     * @param report Incoming report. Unknown results are ignored.
     */
    void report_callback(const gp2_interfaces::msg::InspectionReport &report);

    /**
     * @brief Sleeps 1.5 s, then logs the counts.
     *
     * The sleep blocks one thread, and mission_node keeps running on the other
     * because each node has its own mutually exclusive group
     */
    void log_timer_callback();

    rclcpp::Subscription<gp2_interfaces::msg::InspectionReport>::SharedPtr report_subscription_; ///< /inspection_report
    rclcpp::TimerBase::SharedPtr log_timer_;  ///< Fires every 2 s.

    std::array<int, 5> counts_{};  ///< Count per result, indexed by the InspectionReport constants (0 to 4).
};

}  // namespace gp2_patrol
