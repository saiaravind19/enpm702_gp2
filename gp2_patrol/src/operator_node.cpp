#include "gp2_patrol/operator_node.hpp"

#include <iomanip>

namespace gp2_patrol {

using gp2_interfaces::msg::PatrolCommand;

void OperatorNode::load_schedule() {
    const double resume_time_s{declare_parameter<double>("resume_time_s", 5.0)};
    const double pause_time_s{declare_parameter<double>("pause_time_s", 20.0)};
    const double resume_again_time_s{declare_parameter<double>("resume_again_time_s", 25.0)};

    schedule_ = {
        {resume_time_s, PatrolCommand::RESUME, "start patrol", false},
        {pause_time_s, PatrolCommand::PAUSE, "operator pause", false},
        {resume_again_time_s, PatrolCommand::RESUME, "operator resume", false},
    };
    if (!(resume_time_s < pause_time_s && pause_time_s < resume_again_time_s)) {
        RCLCPP_WARN(get_logger(), "the times should increase: RESUME, then PAUSE, then RESUME");
    }
    RCLCPP_INFO_STREAM(get_logger(), std::fixed << std::setprecision(1)
                                                << "operator schedule: RESUME at " << resume_time_s
                                                << " s, PAUSE at " << pause_time_s
                                                << " s, RESUME at " << resume_again_time_s << " s");
}

void OperatorNode::schedule_callback() {
    const rclcpp::Time time_now{now()};
    if (time_now.nanoseconds() == 0) {
        return;
    }
    if (!start_time_.has_value()) {
        start_time_ = time_now;
        RCLCPP_INFO(get_logger(), "operator clock started");
    }
    const double elapsed_s{(time_now - *start_time_).seconds()};

    bool all_sent{true};
    for (auto &scheduled : schedule_) {
        if (!scheduled.sent && elapsed_s >= scheduled.time_s) {
            send_command(scheduled.command, scheduled.reason, elapsed_s);
            scheduled.sent = true;
        }
        all_sent = all_sent && scheduled.sent;
    }
    if (all_sent) {
        schedule_timer_->cancel();
    }
}

void OperatorNode::send_command(std::uint8_t command, const std::string &reason,
                                double elapsed_s) {
    PatrolCommand message{};
    message.header.stamp = now();
    message.command = command;
    message.reason = reason;
    command_publisher_->publish(message);
    RCLCPP_INFO_STREAM(get_logger(), "sent " << (command == PatrolCommand::PAUSE ? "PAUSE" : "RESUME")
                                             << " (" << reason << ") at " << std::fixed
                                             << std::setprecision(1) << elapsed_s << " s");
}

}
