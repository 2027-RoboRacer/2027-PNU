"""Start the lattice planner together with the obstacle detector that feeds it."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 검출기 벽 필터의 기준맵은 런타임 /map과 좌표계가 같은 kissmap 렌더여야 한다.
    default_reference_map = os.path.join(
        get_package_share_directory("kinematic_localization"), "maps", "map_kissmap_render.yaml")
    detector = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("obstacle_detector"), "launch",
            "obstacle_detector.launch.py")),
        condition=IfCondition(LaunchConfiguration("start_obstacle_detector")),
        launch_arguments={
            "simulator": LaunchConfiguration("simulator"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "detector_map_yaml": LaunchConfiguration("reference_map"),
            "rviz": "false",
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(
                get_package_share_directory("lattice_planner"), "config", "lattice_planner.yaml"),
            description="Path to lattice_planner_node parameter YAML",
        ),
        DeclareLaunchArgument(
            "override_params_file",
            default_value=LaunchConfiguration("params_file"),
            description="YAML overriding a subset of params_file keys (default: no override)",
        ),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "simulator",
            default_value="false",
            description="true: detector uses /ego_racecar/odom; false: real vehicle /pf/pose/odom",
        ),
        DeclareLaunchArgument("start_obstacle_detector", default_value="true"),
        DeclareLaunchArgument(
            "reference_map",
            default_value=default_reference_map,
            description="Wall-only map YAML used by the detector",
        ),
        detector,
        Node(
            package="lattice_planner",
            executable="lattice_planner_node",
            name="lattice_planner_node",
            output="screen",
            parameters=[
                LaunchConfiguration("params_file"),
                LaunchConfiguration("override_params_file"),
                {"use_sim_time": LaunchConfiguration("use_sim_time")},
            ],
        ),
    ])
