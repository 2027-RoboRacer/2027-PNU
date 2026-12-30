import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('drive_calibration'), 'config', 'drive_calibration.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='straight', choices=['straight', 'steering'],
            description='straight: 직진 중립·거리 스케일 / steering: 좌우 조향 게인'),
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='파라미터 YAML 경로'),
        Node(
            package='drive_calibration',
            executable='drive_calibration_node',
            name='drive_calibration_node',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {'mode': LaunchConfiguration('mode')},
            ],
        ),
    ])
