"""Start the planner, controller, and navigator nodes."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_respawn = LaunchConfiguration("use_respawn")

    configured_params = [
        params_file,
        {"use_sim_time": use_sim_time},
    ]

    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("bringup"),
                "params",
                "navigator.yaml",
            ]),
            description="Full path to the navigation parameter file",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="Use the simulation clock",
        ),
        DeclareLaunchArgument(
            "use_respawn",
            default_value="false",
            description="Restart a node when its process exits",
        ),
        Node(
            package="planner",
            executable="planner_server_node",
            output="screen",
            parameters=configured_params,
            respawn=use_respawn,
            respawn_delay=2.0,
        ),
        Node(
            package="controller",
            executable="controller_server_node",
            output="screen",
            parameters=configured_params,
            respawn=use_respawn,
            respawn_delay=2.0,
        ),
        Node(
            package="navigator",
            executable="navigator_node",
            output="screen",
            parameters=configured_params,
            respawn=use_respawn,
            respawn_delay=2.0,
        ),
    ])
