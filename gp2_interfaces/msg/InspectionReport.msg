# InspectionReport.msg
# Published by mission_node after it inspects a checkpoint.
# patrol_log_node counts it. GP2 adds RESULT_NOT_REACHED and the objects field.

# Constants for the possible results of an inspection.
# Room checkpoint: nothing within blocked_range_m ahead.
uint8 RESULT_CLEAR=0
# Room checkpoint with something close ahead, or the robot stopped on an obstacle.
uint8 RESULT_BLOCKED=1
# Door checkpoint: the doorway ahead is open.
uint8 RESULT_DOOR_OPEN=2
# Door checkpoint: a closed door ahead.
uint8 RESULT_DOOR_CLOSED=3
# The robot did not reach the checkpoint (goal timed out or was rejected).
uint8 RESULT_NOT_REACHED=4

# Header is used to record the timestamp of the data published.
std_msgs/Header header

# Checkpoint that was inspected.
uint32 checkpoint_id

# One of the result constants.
uint8 result

# Range in meters: the average of the finite ranges in the cone ahead (inf if none).
float32 range_m

# Objects the logical camera saw, positions in odom. Empty when it saw none.
DetectedObject[] objects