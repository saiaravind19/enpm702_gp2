"""Week 1: the GP1 stand-in robot and the five GP2 executables, no Gazebo.

ros2 launch gp2_patrol stand_in_launch.py

The stand-in robot is stand_in_robot_exe of gp1_patrol: keep GP1 in the workspace.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ld = LaunchDescription()

    # R2: the YAML file of every node, named by an argument
    params_arg = DeclareLaunchArgument(
        "params_file",
        default_value=PathJoinSubstitution(
            [FindPackageShare("gp2_patrol"), "config", "params_stand_in.yaml"]
        ),
        description="YAML file with the parameters of every node",
    )
    params_file = LaunchConfiguration("params_file")

    stand_in_robot = Node(
        package="gp1_patrol",
        executable="stand_in_robot_exe",
        output="screen",
    )
    patrol_status = Node(
        package="gp2_patrol",
        executable="patrol_status_exe",
        parameters=[params_file],
        output="screen",
    )
    checkpoint_frames = Node(
        package="gp2_patrol",
        executable="checkpoint_frames_exe",
        parameters=[params_file],
        output="screen",
    )
   # controller = Node(
   #     package="gp2_patrol",
   #     executable="controller_exe",
   #     parameters=[params_file],
   #     output="screen",
   # )
    # mission_node and patrol_log_node, in one process
    mission = Node(
        package="gp2_patrol",
        executable="mission_exe",
        parameters=[params_file],
        output="screen",
    )
    operator = Node(
        package="gp2_patrol",
        executable="operator_exe",
        parameters=[params_file],
        output="screen",
    )

    ld.add_action(params_arg)
    ld.add_action(stand_in_robot)
    ld.add_action(patrol_status)
    ld.add_action(checkpoint_frames)
    #ld.add_action(controller)
    ld.add_action(mission)
    ld.add_action(operator)
    return ld
