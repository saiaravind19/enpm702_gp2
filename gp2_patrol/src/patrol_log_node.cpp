#include "gp2_patrol/patrol_log_node.hpp"

#include <chrono>
#include <thread>

namespace gp2_patrol {

using gp2_interfaces::msg::InspectionReport;

void PatrolLogNode::report_callback(const InspectionReport &report) {
    if (report.result < counts_.size()) {
        ++counts_[report.result];
    }
}

void PatrolLogNode::log_timer_callback() {
    std::this_thread::sleep_for(std::chrono::milliseconds{1500});
    RCLCPP_INFO_STREAM(get_logger(),
                       "patrol log: clear " << counts_[InspectionReport::RESULT_CLEAR]
                                            << ", blocked "
                                            << counts_[InspectionReport::RESULT_BLOCKED]
                                            << ", door open "
                                            << counts_[InspectionReport::RESULT_DOOR_OPEN]
                                            << ", door closed "
                                            << counts_[InspectionReport::RESULT_DOOR_CLOSED]
                                            << ", not reached "
                                            << counts_[InspectionReport::RESULT_NOT_REACHED]);
}

}  // namespace gp2_patrol
