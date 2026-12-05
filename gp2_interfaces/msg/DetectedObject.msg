# DetectedObject.msg
# One object found by mission_node with the logical camera.
# Used in InspectionReport.objects.

# Name of the Gazebo model,
string name
# Position of the object in the odom frame, (mts).
geometry_msgs/Point position