"""Launch the MCL localizer and its map server.

Run this OR kinematic_localization, never both: they publish the same
/pf/pose/odom topic and map->odom TF.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _nodes(context):
    share = get_package_share_directory('particle_filter_cpp')
    config = os.path.join(share, 'config', 'mcl.yaml')
    name = LaunchConfiguration('map_name').perform(context)
    map_yaml = name if os.path.isabs(name) else os.path.join(share, 'maps', name + '.yaml')
    # launch_ros can skip a missing parameter file silently, so fail here.
    for path in (config, map_yaml):
        if not os.path.isfile(path):
            raise RuntimeError(f'Required file not found: {path}')

    def typed(arg, value_type):
        return ParameterValue(LaunchConfiguration(arg), value_type=value_type)

    sim_time = {'use_sim_time': typed('use_sim_time', bool)}
    return [
        Node(
            package='nav2_map_server', executable='map_server', name='mcl_map_server',
            output='screen',
            parameters=[{'yaml_filename': map_yaml, 'topic_name': '/map', 'frame_id': 'map'},
                        sim_time]),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_mcl', output='screen',
            parameters=[{'autostart': True, 'node_names': ['mcl_map_server']}, sim_time]),
        Node(
            package='particle_filter_cpp', executable='particle_filter_cpp_node',
            name='particle_filter', output='screen',
            parameters=[config, sim_time, {
                'odometry_topic': typed('odom_topic', str),
                'base_frame': typed('base_frame', str),
                'laser_frame': typed('laser_frame', str),
                'scan_match_enabled': typed('scan_match_enabled', bool),
            }]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'map_name', default_value='map',
            description='Occupancy map: maps/<map_name>.yaml, or an absolute yaml path'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('base_frame', default_value='base_link'),
        DeclareLaunchArgument('laser_frame', default_value='laser'),
        DeclareLaunchArgument(
            'scan_match_enabled', default_value='true',
            description='Slip detection. Needs an IMU to recover, so set false in the gym sim'),
        OpaqueFunction(function=_nodes),
    ])
