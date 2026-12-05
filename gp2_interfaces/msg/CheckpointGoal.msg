# CheckpointGoal.msg
# Sent by mission_node on checkpoint_goal to controller_node.
# controller_node answers every goal with exactly one CheckpointResult.

# Header is used to record the timestamp of the data published.
std_msgs/Header header

# Checkpoint to drive to (an entry of the checkpoint_ids parameter).
uint32 checkpoint_id