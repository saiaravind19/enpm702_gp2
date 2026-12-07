#include "gp2_patrol/controller_node.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

#include "gp2_patrol/geometry.hpp"
#include "gp2_patrol/scan_cone.hpp"

namespace gp2_patrol {

using gp2_interfaces::msg::CheckpointResult;

namespace {
/**
 * @brief Describes an outcome in words, for the logs.
 * @param outcome A CheckpointResult::OUTCOME_ constant.
 * @return For example "reached", or "unknown" for any other value.
 */
std::string describe_outcome(std::uint8_t outcome) {
    switch (outcome) {
    case CheckpointResult::OUTCOME_REACHED:
        return "reached";
    case CheckpointResult::OUTCOME_OBSTACLE:
        return "obstacle";
    case CheckpointResult::OUTCOME_CANCELLED:
        return "cancelled";
    case CheckpointResult::OUTCOME_TIMED_OUT:
        return "timed out";
    case CheckpointResult::OUTCOME_REJECTED:
        return "rejected";
    default:
        return "unknown";
    }
}
} // namespace

void ControllerNode::load_parameters() {
    checkpoints_ = declare_checkpoints(*this);
    kp_linear_ = declare_parameter<double>("kp_linear", 0.8);
    kp_angular_ = declare_parameter<double>("kp_angular", 1.5);
    max_linear_mps_ = declare_parameter<double>("max_linear_mps", 0.5);
    max_angular_rps_ = declare_parameter<double>("max_angular_rps", 1.0);
    distance_tolerance_m_ = declare_parameter<double>("distance_tolerance_m", 0.04);
    yaw_tolerance_rad_ = declare_parameter<double>("yaw_tolerance_rad", 0.025);
    stop_range_m_ = declare_parameter<double>("stop_range_m", 0.35);
    goal_timeout_s_ = declare_parameter<double>("goal_timeout_s", 90.0);
    cone_half_angle_rad_ = convert_deg_to_rad(declare_parameter<double>("cone_half_angle_deg", 10.0));
    scan_forward_angle_rad_ = declare_parameter<double>("scan_forward_angle_rad", 0.0);
    const bool cmd_vel_stamped{declare_parameter<bool>("cmd_vel_stamped", false)};

    // R8: the ROSbot takes a TwistStamped on cmd_vel, the stand-in robot a Twist
    if (cmd_vel_stamped) {
        twist_stamped_publisher_ =
            create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10);
    } else {
        twist_publisher_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    }

    RCLCPP_INFO(get_logger(),
                "controller ready: %zu checkpoints, kp_linear %.2f, kp_angular %.2f, "
                "max %.2f m/s and %.2f rad/s, tolerances %.3f m and %.3f rad, "
                "stop below %.2f m, timeout %.0f s, cmd_vel as %s",
                checkpoints_.size(), kp_linear_, kp_angular_, max_linear_mps_,
                max_angular_rps_, distance_tolerance_m_, yaw_tolerance_rad_, stop_range_m_,
                goal_timeout_s_, cmd_vel_stamped ? "TwistStamped" : "Twist");
}

void ControllerNode::goal_callback(const gp2_interfaces::msg::CheckpointGoal &goal) {
    const std::optional<Checkpoint> checkpoint{find_checkpoint(checkpoints_, goal.checkpoint_id)};
    if (!checkpoint.has_value()) {
        // no checkpoint with this id: answer at once, leave any running goal alone
        publish_result(goal.checkpoint_id, CheckpointResult::OUTCOME_REJECTED,
                       std::numeric_limits<float>::quiet_NaN());
        return;
    }
    if (goal_.has_value()) {
        // a new goal replaces the running one, which gets its one result
        RCLCPP_INFO(get_logger(), "goal for checkpoint %u replaces checkpoint %u",
                    checkpoint->id, goal_->checkpoint.id);
        finish_goal(CheckpointResult::OUTCOME_CANCELLED);
    }
    goal_ = ActiveGoal{*checkpoint, std::nullopt, false};
    RCLCPP_INFO(get_logger(), "goal: checkpoint %u at (%.2f, %.2f), heading %.2f rad",
                checkpoint->id, checkpoint->x, checkpoint->y, checkpoint->heading);
    if (!has_pose_) {
        RCLCPP_INFO(get_logger(), "waiting for the first pose on odometry/filtered");
    }
}

void ControllerNode::cancel_callback(const std_msgs::msg::Empty &) {
    if (!goal_.has_value()) {
        return;  // a cancel with no goal running does nothing
    }
    finish_goal(CheckpointResult::OUTCOME_CANCELLED);  // publishes a zero velocity first
}

void ControllerNode::odometry_callback(const nav_msgs::msg::Odometry &odometry) {
    x_m_ = odometry.pose.pose.position.x;
    y_m_ = odometry.pose.pose.position.y;
    yaw_rad_ = yaw_from_quaternion(odometry.pose.pose.orientation);
    if (!has_pose_) {
        has_pose_ = true;
        RCLCPP_INFO(get_logger(), "first pose: (%.2f, %.2f), yaw %.2f rad", x_m_, y_m_, yaw_rad_);
    }
}

void ControllerNode::scan_callback(const sensor_msgs::msg::LaserScan &scan) {
    if (!latest_scan_.has_value()) {
        // R8: print the layout once, to check which beam is straight ahead
        const std::optional<std::size_t> forward_index{
            find_forward_beam_index(scan, scan_forward_angle_rad_)};
        RCLCPP_INFO(get_logger(),
                    "first scan: %zu beams, angle_min %.4f rad, angle_increment %.6f rad, "
                    "straight ahead (%.4f rad) is beam %ld",
                    scan.ranges.size(), scan.angle_min, scan.angle_increment,
                    scan_forward_angle_rad_,
                    forward_index.has_value() ? static_cast<long>(*forward_index) : -1L);
    }
    latest_scan_ = scan;

    // R5: while driving, stop if the cone ahead is closer than stop_range_m.
    // Checked on every scan as it arrives, so a single short scan is never missed.
    if (!goal_.has_value() || !goal_->start_time.has_value() || goal_->turning_to_heading) {
        return;
    }
    const std::optional<double> ahead_m{
        average_cone_ranges(scan, scan_forward_angle_rad_, cone_half_angle_rad_)};
    if (ahead_m.has_value() && *ahead_m < stop_range_m_) {
        RCLCPP_WARN(get_logger(), "obstacle %.2f m ahead, closer than %.2f m", *ahead_m,
                    stop_range_m_);
        finish_goal(CheckpointResult::OUTCOME_OBSTACLE);
    }
}

void ControllerNode::control_callback() {
    if (!goal_.has_value() || !has_pose_) {
        return;  // nothing to do, or no pose yet (Gazebo can take 40 s to start)
    }

    // R5: the timeout counts on the node clock (simulation time in Gazebo) from
    // the first tick that has both a goal and a pose
    const rclcpp::Time time_now{now()};
    if (!goal_->start_time.has_value()) {
        goal_->start_time = time_now;
    }
    if ((time_now - *goal_->start_time).seconds() > goal_timeout_s_) {
        finish_goal(CheckpointResult::OUTCOME_TIMED_OUT);
        return;
    }

    const Checkpoint &checkpoint{goal_->checkpoint};
    const double distance_m{compute_distance_to_goal()};

    // R4 step 3: within the distance tolerance, stop driving and turn on the spot
    if (!goal_->turning_to_heading && distance_m <= distance_tolerance_m_) {
        goal_->turning_to_heading = true;
    }
    if (goal_->turning_to_heading) {
        const double heading_error_rad{angle_difference(checkpoint.heading, yaw_rad_)};
        if (std::abs(heading_error_rad) > yaw_tolerance_rad_) {
            publish_velocity(0.0, std::clamp(kp_angular_ * heading_error_rad, -max_angular_rps_,
                                             max_angular_rps_));
            return;
        }
        if (distance_m <= distance_tolerance_m_) {
            finish_goal(CheckpointResult::OUTCOME_REACHED);
            return;
        }
        // the heading is right but the robot slid out of the tolerance: drive back
        goal_->turning_to_heading = false;
    }

    // R4 steps 1 and 2: both commands at once, so the robot drives a curve
    const double bearing_error_rad{
        angle_difference(bearing_between(x_m_, y_m_, checkpoint.x, checkpoint.y), yaw_rad_)};
    const double angular_rps{
        std::clamp(kp_angular_ * bearing_error_rad, -max_angular_rps_, max_angular_rps_)};
    // pointing away (|error| > 90 degrees): cos < 0, so turn on the spot
    const double linear_mps{std::min(kp_linear_ * distance_m, max_linear_mps_) *
                            std::max(0.0, std::cos(bearing_error_rad))};
    publish_velocity(linear_mps, angular_rps);
}

void ControllerNode::feedback_callback() {
    if (!goal_.has_value() || !has_pose_) {
        return;
    }
    gp2_interfaces::msg::CheckpointFeedback feedback{};
    feedback.header.stamp = now();
    feedback.checkpoint_id = goal_->checkpoint.id;
    feedback.distance_left_m = static_cast<float>(compute_distance_to_goal());
    feedback.heading_error_rad = static_cast<float>(compute_heading_error_to_goal());
    feedback_publisher_->publish(feedback);
}

void ControllerNode::finish_goal(std::uint8_t outcome) {
    if (!goal_.has_value()) {
        return;
    }
    publish_velocity(0.0, 0.0);
    const float final_distance_m{has_pose_ ? static_cast<float>(compute_distance_to_goal())
                                           : std::numeric_limits<float>::quiet_NaN()};
    publish_result(goal_->checkpoint.id, outcome, final_distance_m);
    goal_.reset();
}

void ControllerNode::publish_result(std::uint32_t checkpoint_id, std::uint8_t outcome,
                                   float final_distance_m) {
    CheckpointResult result{};
    result.header.stamp = now();
    result.checkpoint_id = checkpoint_id;
    result.outcome = outcome;
    result.final_distance_m = final_distance_m;
    result_publisher_->publish(result);
    RCLCPP_INFO(get_logger(), "checkpoint %u: %s, %.3f m from it", checkpoint_id,
                describe_outcome(outcome).c_str(), static_cast<double>(final_distance_m));
}

void ControllerNode::publish_velocity(double linear_mps, double angular_rps) {
    if (twist_stamped_publisher_) {
        geometry_msgs::msg::TwistStamped command{};
        command.header.stamp = now();  // R8: the ROSbot needs the header stamp
        command.twist.linear.x = linear_mps;
        command.twist.angular.z = angular_rps;
        twist_stamped_publisher_->publish(command);
    } else if (twist_publisher_) {
        geometry_msgs::msg::Twist command{};
        command.linear.x = linear_mps;
        command.angular.z = angular_rps;
        twist_publisher_->publish(command);
    }
}

double ControllerNode::compute_distance_to_goal() const {
    return distance_between(x_m_, y_m_, goal_->checkpoint.x, goal_->checkpoint.y);
}

double ControllerNode::compute_heading_error_to_goal() const {
    const Checkpoint &checkpoint{goal_->checkpoint};
    if (goal_->turning_to_heading) {
        return angle_difference(checkpoint.heading, yaw_rad_);
    }
    return angle_difference(bearing_between(x_m_, y_m_, checkpoint.x, checkpoint.y), yaw_rad_);
}

} // namespace gp2_patrol
