#include "gp2_patrol/mission_node.hpp"

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <iomanip>
#include <limits>
#include <sstream>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "gp2_patrol/scan_cone.hpp"

namespace gp2_patrol {

using gp2_interfaces::msg::CheckpointResult;
using gp2_interfaces::msg::DetectedObject;
using gp2_interfaces::msg::InspectionReport;

void MissionNode::load_parameters() {
    checkpoints_ = declare_checkpoints(*this);
    door_tolerance_m_ = declare_parameter<double>("door_tolerance_m", 0.4);
    blocked_range_m_ = declare_parameter<double>("blocked_range_m", 1.0);
    cone_half_angle_rad_ = convert_deg_to_rad(declare_parameter<double>("cone_half_angle_deg", 10.0));
    scan_forward_angle_rad_ = declare_parameter<double>("scan_forward_angle_rad", 0.0);
    camera_frame_ = declare_parameter<std::string>("camera_frame", "logical_camera_link");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    camera_max_age_s_ = declare_parameter<double>("camera_max_age_s", 1.0);
    non_object_prefixes_ = declare_parameter<std::vector<std::string>>(
        "non_object_prefixes",
        std::vector<std::string>{"wall_", "checkpoint_pad_", "door_", "floor", "patrol_cam",
                                 "rosbot", "logical_camera_rig", "ground_plane"});
    RCLCPP_INFO(get_logger(), "mission ready: %zu checkpoints, waiting for the patrol to resume",
                checkpoints_.size());
}

void MissionNode::status_callback(const gp2_interfaces::msg::PatrolStatus &status) {
    if (status.paused == paused_) {
        return;  // the 2 Hz status repeats itself: only a change matters
    }
    paused_ = status.paused;
    if (paused_) {
        RCLCPP_INFO(get_logger(), "patrol paused");
        if (goal_in_flight_) {
            // the controller stops the robot and answers OUTCOME_CANCELLED
            cancel_publisher_->publish(std_msgs::msg::Empty{});
            RCLCPP_INFO(get_logger(), "cancel sent for checkpoint %u",
                        checkpoints_[current_index_].id);
        }
        return;
    }
    RCLCPP_INFO(get_logger(), "patrol resumed");
    // first resume: goal 1. Later: the checkpoint that was cancelled, again.
    // If its cancelled result has not come back yet, result_callback sends it.
    if (!goal_in_flight_) {
        send_current_goal();
    }
}

void MissionNode::result_callback(const gp2_interfaces::msg::CheckpointResult &result) {
    if (!goal_in_flight_ || current_index_ >= checkpoints_.size() ||
        result.checkpoint_id != checkpoints_[current_index_].id) {
        RCLCPP_DEBUG(get_logger(), "result for checkpoint %u ignored", result.checkpoint_id);
        return;
    }
    goal_in_flight_ = false;
    const Checkpoint checkpoint{checkpoints_[current_index_]};

    if (result.outcome == CheckpointResult::OUTCOME_CANCELLED) {
        RCLCPP_INFO(get_logger(), "checkpoint %u: goal cancelled", checkpoint.id);
        if (!paused_) {
            send_current_goal();  // resumed before the cancel came back: go there again
        }
        return;
    }

    inspect(checkpoint, result.outcome);
    ++current_index_;
    if (current_index_ == checkpoints_.size()) {
        RCLCPP_INFO(get_logger(), "patrol complete");
        return;
    }
    if (!paused_) {
        send_current_goal();
    }
}

void MissionNode::feedback_callback(const gp2_interfaces::msg::CheckpointFeedback &feedback) {
    RCLCPP_DEBUG(get_logger(), "checkpoint %u: %.2f m left, heading error %.2f rad",
                 feedback.checkpoint_id, static_cast<double>(feedback.distance_left_m),
                 static_cast<double>(feedback.heading_error_rad));
}

void MissionNode::scan_callback(const sensor_msgs::msg::LaserScan &scan) {
    latest_scan_ = scan;
}

void MissionNode::camera_callback(const ros_gz_interfaces::msg::LogicalCameraImage &image) {
    latest_image_ = image;
    image_received_time_ = now();
}

void MissionNode::send_current_goal() {
    if (current_index_ >= checkpoints_.size()) {
        if (checkpoints_.empty()) {
            RCLCPP_WARN(get_logger(), "no checkpoints: nothing to patrol");
        }
        return;
    }
    gp2_interfaces::msg::CheckpointGoal goal{};
    goal.header.stamp = now();
    goal.header.frame_id = "odom";
    goal.checkpoint_id = checkpoints_[current_index_].id;
    goal_publisher_->publish(goal);
    goal_in_flight_ = true;
    RCLCPP_INFO(get_logger(), "goal sent: checkpoint %u", goal.checkpoint_id);
}

void MissionNode::inspect(const Checkpoint &checkpoint, std::uint8_t outcome) {
    std::optional<double> ahead_m{};
    if (latest_scan_.has_value()) {
        ahead_m = average_cone_ranges(*latest_scan_, scan_forward_angle_rad_, cone_half_angle_rad_);
    } else {
        RCLCPP_WARN(get_logger(), "no scan yet: no finite range ahead");
    }
    const bool is_door{checkpoint.kind == kKindDoor};

    InspectionReport report{};
    report.header.stamp = now();
    report.header.frame_id= "odom";
    report.checkpoint_id = checkpoint.id;
    report.range_m = ahead_m.has_value() ? static_cast<float>(*ahead_m)
                                         : std::numeric_limits<float>::infinity();
    std::string description{};
    if (outcome == CheckpointResult::OUTCOME_REACHED) {
        if (is_door) {
            // closed: a range no more than door_tolerance_m above the doorway distance
            const bool closed{ahead_m.has_value() &&
                              *ahead_m <= checkpoint.doorway_distance_m + door_tolerance_m_};
            report.result = closed ? InspectionReport::RESULT_DOOR_CLOSED
                                   : InspectionReport::RESULT_DOOR_OPEN;
            description = closed ? "door closed" : "door open";
        } else {
            const bool blocked{ahead_m.has_value() && *ahead_m < blocked_range_m_};
            report.result = blocked ? InspectionReport::RESULT_BLOCKED
                                    : InspectionReport::RESULT_CLEAR;
            description = blocked ? "blocked" : "clear";
        }
    } else if (outcome == CheckpointResult::OUTCOME_OBSTACLE) {
        report.result = InspectionReport::RESULT_BLOCKED;
        description = "blocked";
        RCLCPP_INFO(get_logger(), "checkpoint %u: the robot stopped on an obstacle",
                    checkpoint.id);
    } else {
        report.result = InspectionReport::RESULT_NOT_REACHED;
        description = "not reached";
        RCLCPP_INFO(get_logger(), "checkpoint %u: the goal %s", checkpoint.id,
                    outcome == CheckpointResult::OUTCOME_TIMED_OUT ? "timed out"
                                                                   : "was rejected");
    }

    // R10: after the door or room decision, the objects in view. Not after a
    // timeout or a rejected goal: the robot is not at the checkpoint then.
    if (report.result != InspectionReport::RESULT_NOT_REACHED) {
        report.objects = find_objects();
    }
    report_publisher_->publish(report);

    std::ostringstream log_line{};
    log_line << "checkpoint " << checkpoint.id << " (" << describe_kind(checkpoint.kind)
         << "): " << description << ", ";
    if (ahead_m.has_value()) {
        log_line << "average " << std::fixed << std::setprecision(1) << *ahead_m << " m";
    } else {
        log_line << "no finite range ahead";
    }
    RCLCPP_INFO_STREAM(get_logger(), log_line.str());

    if (report.objects.empty()) {
        RCLCPP_INFO(get_logger(), "checkpoint %u: no objects", checkpoint.id);
    }
    for (const auto &object : report.objects) {
        RCLCPP_INFO(get_logger(), "checkpoint %u: found %s at (%.2f, %.2f) in %s",
                    checkpoint.id, object.name.c_str(), object.position.x, object.position.y,
                    odom_frame_.c_str());
    }
}

std::vector<DetectedObject> MissionNode::find_objects() {
    std::vector<DetectedObject> objects{};
    if (!latest_image_.has_value()) {
        return objects;  // no camera, as with the stand-in robot
    }
    const double age_s{(now() - image_received_time_).seconds()};
    if (age_s > camera_max_age_s_) {
        RCLCPP_WARN(get_logger(), "camera image is %.1f s old: not used", age_s);
        return objects;
    }

    // camera frame -> odom, from tf2: the static base_link -> logical_camera_link of
    // the launch file and the robot's odom -> base_link. No offset is added by hand.
    geometry_msgs::msg::TransformStamped camera_to_odom{};
    try {
        camera_to_odom = tf_buffer_->lookupTransform(odom_frame_, camera_frame_,
                                                     rclcpp::Time{latest_image_->header.stamp});
    } catch (const tf2::TransformException &) {
        // not at the image's stamp yet: the robot stands still at the checkpoint,
        // so the latest transform gives the same pose
        try {
            camera_to_odom =
                tf_buffer_->lookupTransform(odom_frame_, camera_frame_, tf2::TimePointZero);
        } catch (const tf2::TransformException &exception) {
            RCLCPP_WARN(get_logger(), "no transform from %s to %s: %s", camera_frame_.c_str(),
                        odom_frame_.c_str(), exception.what());
            return objects;
        }
    }

    for (const auto &model : latest_image_->model) {
        if (!is_object(model.name)) {
            continue;  // a wall, a pad, a door, the floor, a camera or the robot
        }
        DetectedObject object{};
        object.name = model.name;
        tf2::doTransform(model.pose.position, object.position, camera_to_odom);
        objects.push_back(object);
    }
    return objects;
}

bool MissionNode::is_object(const std::string &name) const {
    for (const auto &prefix : non_object_prefixes_) {
        if (name.rfind(prefix, 0) == 0) {  // name starts with prefix
            return false;
        }
    }
    return true;
}

} // namespace gp2_patrol
