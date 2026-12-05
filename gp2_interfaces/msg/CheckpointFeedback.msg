# CheckpointFeedback.msg
# Published by controller_node on checkpoint_feedback at 2 Hz while a goal runs.

# Header is used to record the timestamp of the data published.
std_msgs/Header header

# Checkpoint the robot is driving to.
uint32 checkpoint_id

# Distance left to the checkpoint, in meters.
float32 distance_left_m

# Heading error in radians: the bearing error while driving, then the error to
# the checkpoint's heading while turning on the spot.
float32 heading_error_rad