/**
 * @file mission_node.hpp
 * @brief Mission node: sends the goals in order, inspects each checkpoint and
 *        reports what the lidar and the logical camera found.
 * @author Anirban Bhaumik
 */

#pragma once
#include <cstddef>
#include <cstdint>
#include <functional>
#include <gp2_interfaces/msg/checkpoint_feedback.hpp>
#include <gp2_interfaces/msg/checkpoint_goal.hpp>
#include <gp2_interfaces/msg/checkpoint_result.hpp>
#include <gp2_interfaces/msg/detected_object.hpp>
#include <gp2_interfaces/msg/inspection_report.hpp>
#include <gp2_interfaces/msg/patrol_status.hpp>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <ros_gz_interfaces/msg/logical_camera_image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/empty.hpp>
#include <string>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <vector>

#include "gp2_patrol/checkpoints.hpp"

namespace gp2_patrol {

/**
 * @brief Sends goals 1, 2, ... one at a time on checkpoint_goal and decides from
 *        each result on checkpoint_result. Never blocks: everything happens in callbacks.
 *
 * - The patrol starts paused. A pause (patrol_status) publishes on cancel_goal; a
 *   resume sends the same checkpoint again.
 * - Reached: the average of the scan cone ahead gives door open / door closed or
 *   clear / blocked. Obstacle: blocked. Timed out or rejected: not reached.
 * - Then the objects in view of the logical camera are moved from
 *   logical_camera_link to odom with tf2 and added to the InspectionReport.
 *
 * Runs with patrol_log_node in a MultiThreadedExecutor with 2 threads. All its
 * callbacks are in its default (mutually exclusive) callback group.
 */
class MissionNode : public rclcpp::Node {
public:
    /**
     * @brief Sets up the topics and tf2, then reads the parameters.
     */
    MissionNode()
        : Node{"mission_node"},
          goal_publisher_{
              create_publisher<gp2_interfaces::msg::CheckpointGoal>("checkpoint_goal", 10)},
          cancel_publisher_{create_publisher<std_msgs::msg::Empty>("cancel_goal", 10)},
          report_publisher_{create_publisher<gp2_interfaces::msg::InspectionReport>(
              "inspection_report", 10)},
          status_subscription_{create_subscription<gp2_interfaces::msg::PatrolStatus>(
              "patrol_status", 10,
              std::bind(&MissionNode::status_callback, this, std::placeholders::_1))},
          result_subscription_{create_subscription<gp2_interfaces::msg::CheckpointResult>(
              "checkpoint_result", 10,
              std::bind(&MissionNode::result_callback, this, std::placeholders::_1))},
          feedback_subscription_{create_subscription<gp2_interfaces::msg::CheckpointFeedback>(
              "checkpoint_feedback", 10,
              std::bind(&MissionNode::feedback_callback, this, std::placeholders::_1))},
          scan_subscription_{create_subscription<sensor_msgs::msg::LaserScan>(
              "scan", rclcpp::SensorDataQoS(),
              std::bind(&MissionNode::scan_callback, this, std::placeholders::_1))},
          camera_subscription_{create_subscription<ros_gz_interfaces::msg::LogicalCameraImage>(
              "logical_camera", rclcpp::SensorDataQoS(),
              std::bind(&MissionNode::camera_callback, this, std::placeholders::_1))},
          tf_buffer_{std::make_unique<tf2_ros::Buffer>(get_clock())},
          tf_listener_{std::make_shared<tf2_ros::TransformListener>(*tf_buffer_)} {
        load_parameters();
    }

private:
    /**
     * @brief Declares every parameter and reads the checkpoints.
     */
    void load_parameters();

    /**
     * @brief Pause: cancel the running goal. Resume: send the current checkpoint.
     * @param status Incoming status (2 Hz). Only a change does something.
     */
    void status_callback(const gp2_interfaces::msg::PatrolStatus &status);

    /**
     * @brief Decides from the result of the running goal, reports, then sends the next goal.
     * @param result Incoming result. A result for another checkpoint is ignored.
     */
    void result_callback(const gp2_interfaces::msg::CheckpointResult &result);

    /**
     * @brief Logs the progress of the running goal (debug level).
     * @param feedback Incoming feedback.
     */
    void feedback_callback(const gp2_interfaces::msg::CheckpointFeedback &feedback);

    /**
     * @brief Saves the latest scan.
     * @param scan Incoming laser scan.
     */
    void scan_callback(const sensor_msgs::msg::LaserScan &scan);

    /**
     * @brief Saves the latest logical camera image and when it arrived.
     * @param image Incoming image.
     */
    void camera_callback(const ros_gz_interfaces::msg::LogicalCameraImage &image);

    /**
     * @brief Publishes the goal of the current checkpoint. Does nothing once the patrol is complete.
     */
    void send_current_goal();

    /**
     * @brief Builds, publishes and logs the InspectionReport of a checkpoint.
     * @param checkpoint The checkpoint whose goal ended.
     * @param outcome The goal's outcome (not cancelled).
     */
    void inspect(const Checkpoint &checkpoint, std::uint8_t outcome);

    /**
     * @brief Objects in the latest camera image, with their positions in odom.
     * @return One DetectedObject per object; empty with no recent image or no transform.
     */
    std::vector<gp2_interfaces::msg::DetectedObject> find_objects();

    /**
     * @brief Whether a model of the camera image is an object.
     * @param name The model's name.
     * @return False if the name starts with one of non_object_prefixes (walls, pads, doors, ...).
     */
    bool is_object(const std::string &name) const;

    rclcpp::Publisher<gp2_interfaces::msg::CheckpointGoal>::SharedPtr goal_publisher_;                   ///< /checkpoint_goal
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr cancel_publisher_;                                ///< /cancel_goal
    rclcpp::Publisher<gp2_interfaces::msg::InspectionReport>::SharedPtr report_publisher_;               ///< /inspection_report
    rclcpp::Subscription<gp2_interfaces::msg::PatrolStatus>::SharedPtr status_subscription_;             ///< /patrol_status
    rclcpp::Subscription<gp2_interfaces::msg::CheckpointResult>::SharedPtr result_subscription_;         ///< /checkpoint_result
    rclcpp::Subscription<gp2_interfaces::msg::CheckpointFeedback>::SharedPtr feedback_subscription_;     ///< /checkpoint_feedback
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;                     ///< /scan
    rclcpp::Subscription<ros_gz_interfaces::msg::LogicalCameraImage>::SharedPtr camera_subscription_;    ///< /logical_camera
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;                  ///< Frames from /tf and /tf_static.
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;     ///< Fills tf_buffer_.

    // Parameters (see the YAML files).
    std::vector<Checkpoint> checkpoints_{};             ///< The checkpoint table, in patrol order.
    double door_tolerance_m_{0.0};                      ///< Closed if at most this above doorway_distance_m.
    double blocked_range_m_{0.0};                       ///< Room blocked below this (m).
    double cone_half_angle_rad_{0.0};                   ///< Half angle of the cone ahead (rad).
    double scan_forward_angle_rad_{0.0};                ///< Straight ahead in scan (rad).
    std::string camera_frame_{};                        ///< Frame of the model poses.
    std::string odom_frame_{};                          ///< Frame of the reported positions.
    double camera_max_age_s_{0.0};                      ///< Older images are not used (s).
    std::vector<std::string> non_object_prefixes_{};    ///< Model names that are not objects.

    // State.
    std::size_t current_index_{0};     ///< Checkpoint the patrol is at (0 = the first one).
    bool paused_{true};                ///< The patrol starts paused.
    bool goal_in_flight_{false};       ///< True from a goal until its result.
    std::optional<sensor_msgs::msg::LaserScan> latest_scan_{};                    ///< Empty until the first scan.
    std::optional<ros_gz_interfaces::msg::LogicalCameraImage> latest_image_{};    ///< Empty with no camera (stand-in).
    rclcpp::Time image_received_time_{0, 0, RCL_ROS_TIME};                        ///< now() when latest_image_ came.
};

} // namespace gp2_patrol
