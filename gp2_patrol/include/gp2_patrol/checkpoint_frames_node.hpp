/**
* @file checkpoint_frames_node.hpp
* @brief Checkpoint frames node: one static TF frame per checkpoint.
* @author Sai Achyut Madhira
*/

#pragma once
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>

namespace gp2_patrol {

/**
* @brief Reads the checkpoint parameters and broadcasts checkpoint_1, checkpoint_2, ...
* with odom as parent, once, with a StaticTransformBroadcaster.
*
* Each frame sits at the checkpoint's x and y and turns by its heading (a
* quaternion with only z and w set). Static frames are latched on /tf_static, so
* the node only needs to stay alive.
*/
class CheckpointFramesNode : public rclcpp::Node {
public:
        /**
        * @brief Creates the broadcaster and sends the frames.
        */
    CheckpointFramesNode()
        : Node{"checkpoint_frames_node"},
          static_broadcaster_{std::make_shared<tf2_ros::StaticTransformBroadcaster>(this)} {
        broadcast_frames();
    }

private:
    /**
    * @brief Declares the checkpoint parameters and parent_frame, then sends one transform per checkpoint.
    */
    void broadcast_frames();

    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;
};

}
