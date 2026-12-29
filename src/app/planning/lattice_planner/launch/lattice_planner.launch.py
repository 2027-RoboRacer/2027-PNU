from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("lattice_planner"), "config", "lattice_planner.yaml",
            ]),
            description="Path to lattice_planner_node parameter YAML",
        ),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(
            package="lattice_planner",
            executable="lattice_planner_node",
            name="lattice_planner_node",
            output="screen",
            parameters=[
                LaunchConfiguration("params_file"),
                {"use_sim_time": LaunchConfiguration("use_sim_time")},
            ],
        ),
    ])
