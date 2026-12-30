import os
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.join(
    get_package_prefix('drive_calibration'), 'lib', 'drive_calibration'))
import update_vesc  # noqa: E402


def _node(context):
    path = update_vesc.find_vesc_yaml(LaunchConfiguration('vesc_config').perform(context))
    print(f'기준값을 읽은 파일: {path}')
    return [Node(
        package='drive_calibration',
        executable='drive_calibration_node',
        name='drive_calibration_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            update_vesc.read_vesc(path),
            {'mode': LaunchConfiguration('mode')},
        ],
    )]


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('drive_calibration'), 'config', 'drive_calibration.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='straight', choices=['straight', 'steering'],
            description='straight: 직진 중립·거리 스케일 / steering: 좌우 조향 게인'),
        DeclareLaunchArgument(
            'vesc_config', default_value='',
            description='기준값을 읽을 vesc.yaml 경로. 비우면 source된 f1tenth_stack의 파일'),
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='파라미터 YAML 경로'),
        OpaqueFunction(function=_node),
    ])
