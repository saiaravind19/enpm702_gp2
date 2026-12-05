# CheckpointResult.msg
# Published once by controller_node on checkpoint_result when a drive ends.
# mission_node decides from it what to do next.

# Constants for the possible outcomes of a goal.
# Within the distance and heading tolerances.
uint8 OUTCOME_REACHED=0
# Stopped: the scan cone ahead was closer than stop_range_m.
uint8 OUTCOME_OBSTACLE=1
# Stopped by cancel_goal, or replaced by a new goal.
uint8 OUTCOME_CANCELLED=2
# Stopped after goal_timeout_s.
uint8 OUTCOME_TIMED_OUT=3
# No checkpoint has this id.
uint8 OUTCOME_REJECTED=4

# Header is used to record the timestamp of the data published.
std_msgs/Header header

# Checkpoint of the goal that ended.
uint32 checkpoint_id

# One of the outcome constants.
uint8 outcome

# Distance left to the checkpoint when the drive ended, in meters (NaN if unknown).
float32 final_distance_m