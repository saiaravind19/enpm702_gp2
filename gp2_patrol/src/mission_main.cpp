#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "gp2_patrol/mission_node.hpp"
#include "gp2_patrol/patrol_log_node.hpp"

// R6: mission node and patrol log node in one process, run by a multi-threaded
// executor with 2 threads
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto mission_node{std::make_shared<gp2_patrol::MissionNode>()};
    auto patrol_log_node{std::make_shared<gp2_patrol::PatrolLogNode>()};
    // Thread 1: the log node's slow timer (1.5 s of work every 2 s).
    // Thread 2: the mission callbacks, so a pause cancels the goal at once.
    // With one thread a pause could wait up to 1.5 s for the log node.
    rclcpp::executors::MultiThreadedExecutor executor{rclcpp::ExecutorOptions{}, 2};
    executor.add_node(mission_node);
    executor.add_node(patrol_log_node);
    executor.spin();
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return 0;
}
