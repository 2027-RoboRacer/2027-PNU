"""순정 f1tenth_stack bringup + A/B/X 주행 모드 게이트 (f110 대신 실행)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('drive_mode_manager')
    return LaunchDescription([
        DeclareLaunchArgument(
            'mode_config',
            default_value=os.path.join(share, 'config', 'drive_mode_manager.yaml'),
            description='drive_mode_manager 파라미터 파일'),
        Node(
            package='drive_mode_manager',
            executable='drive_mode_manager',
            name='drive_mode_manager',
            output='screen',
            parameters=[LaunchConfiguration('mode_config')]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('f1tenth_stack'),
                'launch', 'bringup_launch.py')),
            launch_arguments={
                'mux_config': os.path.join(share, 'config', 'mux.yaml')}.items()),
    ])
