/**
 * @file controller_node.hpp
 * @brief Controller node: drives the robot to a checkpoint with a proportional controller.
 * @author Sai Aravind Chinthanippu
 */

#pragma once
#include <chrono>
#include <cstdint>
#include <functional>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <gp2_interfaces/msg/checkpoint_feedback.hpp>
#include <gp2_interfaces/msg/checkpoint_goal.hpp>
#include <gp2_interfaces/msg/checkpoint_result.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/empty.hpp>
#include <vector>

#include "gp2_patrol/checkpoints.hpp"

namespace gp2_patrol {

/**
 * @brief Takes a goal on checkpoint_goal and drives there with a proportional
 *        controller, then turns on the spot to the checkpoint's heading.
 *
 * - 20 Hz control loop on the node clock (create_timer, simulation time in Gazebo):
 *   angular and linear commands at once, so the robot drives a curve.
 * - 2 Hz feedback on checkpoint_feedback while a goal runs.
 * - Exactly one result on checkpoint_result per goal: reached, obstacle (cone of the
 *   scan below stop_range_m), cancelled (cancel_goal or a new goal), timed out
 *   (goal_timeout_s of the node clock after the first pose) or rejected (unknown id).
 * - cmd_vel is a Twist (stand-in robot) or a TwistStamped (ROSbot), by parameter.
 *
 * All callbacks are in the default (mutually exclusive) callback group.
 */
class ControllerNode : public rclcpp::Node {
public:
    /**
     * @brief Sets up the topics and the two timers, then reads the parameters.
     */
    ControllerNode()
        : Node{"controller_node"},
          goal_subscription_{create_subscription<gp2_interfaces::msg::CheckpointGoal>(
              "checkpoint_goal", 10,
              std::bind(&ControllerNode::goal_callback, this, std::placeholders::_1))},
          cancel_subscription_{create_subscription<std_msgs::msg::Empty>(
              "cancel_goal", 10,
              std::bind(&ControllerNode::cancel_callback, this, std::placeholders::_1))},
          odometry_subscription_{create_subscription<nav_msgs::msg::Odometry>(
              "odometry/filtered", 10,
              std::bind(&ControllerNode::odometry_callback, this, std::placeholders::_1))},
          // best effort: works with a reliable or a best-effort lidar publisher
          scan_subscription_{create_subscription<sensor_msgs::msg::LaserScan>(
              "scan", rclcpp::SensorDataQoS(),
              std::bind(&ControllerNode::scan_callback, this, std::placeholders::_1))},
          feedback_publisher_{create_publisher<gp2_interfaces::msg::CheckpointFeedback>(
              "checkpoint_feedback", 10)},
          result_publisher_{create_publisher<gp2_interfaces::msg::CheckpointResult>(
              "checkpoint_result", 10)},
          control_timer_{create_timer(
              std::chrono::milliseconds{50},
              std::bind(&ControllerNode::control_callback, this))},
          feedback_timer_{create_timer(
              std::chrono::milliseconds{500},
              std::bind(&ControllerNode::feedback_callback, this))} {
        load_parameters();
    }

private:
    /**
     * @brief The goal that runs now.
     */
    struct ActiveGoal {
        Checkpoint checkpoint;                   ///< Where to go.
        std::optional<rclcpp::Time> start_time;  ///< Set at the first control tick with a pose.
        bool turning_to_heading;                 ///< True once within distance_tolerance_m.
    };

    /**
     * @brief Declares every parameter, reads the checkpoints and creates the cmd_vel publisher.
     */
    void load_parameters();

    /**
     * @brief Starts a goal. An unknown id is rejected at once; a known one replaces
     *        the running goal, which ends as cancelled.
     * @param goal Incoming goal.
     */
    void goal_callback(const gp2_interfaces::msg::CheckpointGoal &goal);

    /**
     * @brief Stops the robot and ends the running goal as cancelled.
     * @param cancel Incoming cancel (empty). With no goal running, nothing happens.
     */
    void cancel_callback(const std_msgs::msg::Empty &cancel);

    /**
     * @brief Saves the latest x, y and yaw.
     * @param odometry Incoming odometry.
     */
    void odometry_callback(const nav_msgs::msg::Odometry &odometry);

    /**
     * @brief Saves the latest scan. Logs its layout and the straight-ahead beam once.
     * @param scan Incoming laser scan.
     */
    void scan_callback(const sensor_msgs::msg::LaserScan &scan);

    /**
     * @brief Runs at 20 Hz: timeout, obstacle, drive, turn to the heading, success.
     */
    void control_callback();

    /**
     * @brief Runs at 2 Hz: publishes the distance left and the heading error of the running goal.
     */
    void feedback_callback();

    /**
     * @brief Stops the robot, publishes the result of the running goal and clears it.
     * @param outcome A CheckpointResult::OUTCOME_ constant.
     */
    void finish_goal(std::uint8_t outcome);

    /**
     * @brief Publishes one CheckpointResult and logs it.
     * @param checkpoint_id Checkpoint of the goal.
     * @param outcome A CheckpointResult::OUTCOME_ constant.
     * @param final_distance_m Distance left, in meters (NaN if unknown).
     */
    void publish_result(std::uint32_t checkpoint_id, std::uint8_t outcome, float final_distance_m);

    /**
     * @brief Publishes a velocity command on cmd_vel, as a Twist or a TwistStamped.
     * @param linear_mps Forward speed (m/s).
     * @param angular_rps Turn rate (rad/s), positive counterclockwise.
     */
    void publish_velocity(double linear_mps, double angular_rps);

    /**
     * @brief Computes the distance from the robot to the running goal's checkpoint.
     * @return The distance in meters. Call only while a goal runs.
     */
    double compute_distance_to_goal() const;

    /**
     * @brief Computes the angle the robot must turn now.
     * @return The bearing error while driving, then the error to the checkpoint's
     *         heading while turning on the spot, in radians in (-pi, pi].
     */
    double compute_heading_error_to_goal() const;

    rclcpp::Subscription<gp2_interfaces::msg::CheckpointGoal>::SharedPtr goal_subscription_;     ///< /checkpoint_goal
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr cancel_subscription_;                  ///< /cancel_goal
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription_;             ///< /odometry/filtered
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;             ///< /scan
    rclcpp::Publisher<gp2_interfaces::msg::CheckpointFeedback>::SharedPtr feedback_publisher_;   ///< /checkpoint_feedback
    rclcpp::Publisher<gp2_interfaces::msg::CheckpointResult>::SharedPtr result_publisher_;       ///< /checkpoint_result
    rclcpp::TimerBase::SharedPtr control_timer_;   ///< 20 Hz control loop.
    rclcpp::TimerBase::SharedPtr feedback_timer_;  ///< 2 Hz feedback.
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr twist_publisher_{};                ///< /cmd_vel (stand-in)
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_stamped_publisher_{}; ///< /cmd_vel (ROSbot)

    // Parameters (see the YAML files).
    std::vector<Checkpoint> checkpoints_{};  ///< The checkpoint table.
    double kp_linear_{0.0};                  ///< Linear gain (1/s).
    double kp_angular_{0.0};                 ///< Angular gain (1/s).
    double max_linear_mps_{0.0};             ///< Speed limit (m/s).
    double max_angular_rps_{0.0};            ///< Turn rate limit (rad/s).
    double distance_tolerance_m_{0.0};       ///< Close enough in position (m).
    double yaw_tolerance_rad_{0.0};          ///< Close enough in heading (rad).
    double stop_range_m_{0.0};               ///< Stop when the cone ahead is closer (m).
    double goal_timeout_s_{0.0};             ///< Give up after this long (s).
    double cone_half_angle_rad_{0.0};        ///< Half angle of the cone ahead (rad).
    double scan_forward_angle_rad_{0.0};     ///< Straight ahead in scan (rad).

    // State.
    std::optional<ActiveGoal> goal_{};                          ///< Empty when no goal runs.
    double x_m_{0.0};                                           ///< x from odometry (m).
    double y_m_{0.0};                                           ///< y from odometry (m).
    double yaw_rad_{0.0};                                       ///< Heading from odometry (rad).
    bool has_pose_{false};                                      ///< False until the first odometry message.
    std::optional<sensor_msgs::msg::LaserScan> latest_scan_{};  ///< Empty until the first scan.
};

} // namespace gp2_patrol
