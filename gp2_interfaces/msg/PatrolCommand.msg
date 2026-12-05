# PatrolCommand.msg
# Sent by operator_node on patrol_command to patrol_status_node.

# Constants for the commands.
# Pause the patrol.
uint8 PAUSE=0
# Resume the patrol.
uint8 RESUME=1

# Header is used to record the timestamp of the data published.
std_msgs/Header header

# PAUSE or RESUME
uint8 command

# Why the operator sent it.
string reason