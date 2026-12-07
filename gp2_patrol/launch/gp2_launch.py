"""R9: Gazebo with the ROSbot (gp2_bringup), then the five GP2 executables.

ros2 launch gp2_patrol gp2_launch.py                              # patrol world
ros2 launch gp2_patrol gp2_launch.py world:=patrol_doors_swapped  # swapped world
ros2 launch gp2_patrol gp2_launch.py gui:=false                   # no Gazebo window
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ld = LaunchDescription()

    world_arg = DeclareLaunchArgument(
        "world",
        default_value="patrol",
        description="patrol or patrol_doors_swapped",
    )
    gui_arg = DeclareLaunchArgument(
        "gui",
        default_value="true",
        description="false runs Gazebo without a window",
    )
    # R2: the YAML file of every node, named by an argument
    params_arg = DeclareLaunchArgument(
        "params_file",
        default_value=PathJoinSubstitution(
            [FindPackageShare("gp2_patrol"), "config", "params_gazebo.yaml"]
        ),
        description="YAML file with the parameters of every node",
    )
    params_file = LaunchConfiguration("params_file")

    # Gazebo, the ROSbot and the logical camera, from the instructor's gp2_bringup
    simulation = IncludeLaunchDescription(
        PathJoinSubstitution(
            [FindPackageShare("gp2_bringup"), "launch", "gp2_sim.launch.py"]
        ),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "gui": LaunchConfiguration("gui"),
        }.items(),
    )

    # The five GP2 executables. use_sim_time comes from the YAML file.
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

    ld.add_action(world_arg)
    ld.add_action(gui_arg)
    ld.add_action(params_arg)
    ld.add_action(simulation)
    ld.add_action(patrol_status)
    ld.add_action(checkpoint_frames)
    #ld.add_action(controller)
    ld.add_action(mission)
    ld.add_action(operator)
    return ld
