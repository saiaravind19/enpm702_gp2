#include "gp2_patrol/checkpoint_frames_node.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <iomanip>
#include <string>
#include <vector>

#include "gp2_patrol/checkpoints.hpp"
#include "gp2_patrol/geometry.hpp"

namespace gp2_patrol {

void CheckpointFramesNode::broadcast_frames() {
    const std::vector<Checkpoint> checkpoints{declare_checkpoints(*this)};
    const std::string parent_frame{declare_parameter<std::string>("parent_frame", "odom")};

    std::vector<geometry_msgs::msg::TransformStamped> transforms{};
    transforms.reserve(checkpoints.size());
    const rclcpp::Time stamp{now()};
    for (const auto &checkpoint : checkpoints) {
        geometry_msgs::msg::TransformStamped transform{};
        transform.header.stamp = stamp;
        transform.header.frame_id = parent_frame;
        transform.child_frame_id = "checkpoint_" + std::to_string(checkpoint.id);
        transform.transform.translation.x = checkpoint.x;
        transform.transform.translation.y = checkpoint.y;
        transform.transform.translation.z = 0.0;
        transform.transform.rotation = quaternion_from_yaw(checkpoint.heading);
        transforms.push_back(transform);

        RCLCPP_INFO_STREAM(get_logger(), std::fixed << std::setprecision(2) << "frame "
                                                    << transform.child_frame_id << " in "
                                                    << parent_frame << ": (" << checkpoint.x
                                                    << ", " << checkpoint.y << "), heading "
                                                    << checkpoint.heading << " rad");
    }
    static_broadcaster_->sendTransform(transforms);
    RCLCPP_INFO(get_logger(), "broadcast %zu checkpoint frames", transforms.size());
}

}
