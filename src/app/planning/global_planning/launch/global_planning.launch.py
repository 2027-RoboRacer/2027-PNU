import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_param_file = os.path.join(
        get_package_share_directory("global_planning"),
        "config",
        "global_planning.yaml",
    )
    params_arg = DeclareLaunchArgument(
        "params_file",
        default_value=default_param_file,
        description="Path to global planning parameter yaml",
    )
    # 기동 시 읽을 글로벌 경로 번들을 고른다. 노드는 이 경로를 주행 중 바꾸지 않는다.
    # YAML의 map_name을 이 인자로 덮어쓴다(미설정 시 'map').
    map_name_arg = DeclareLaunchArgument(
        "map_name",
        default_value=os.environ.get("F1_MAP", "map"),
        description="Map name (overrides map_name in yaml). Shared via F1_MAP env var.",
    )
    output_base_dir_arg = DeclareLaunchArgument(
        "output_base_dir",
        default_value=os.environ.get("IFAC_RACELINE_DIR", "resources/raceline"),
        description="Directory containing <raceline>/global_waypoints.json",
    )
    # 한 지도에 여러 버전의 경로를 둘 수 있다. 비우면 <map_name>_raceline 폴더를 읽는다.
    raceline_arg = DeclareLaunchArgument(
        "raceline",
        default_value="",
        description="Raceline folder under output_base_dir (default: <map_name>_raceline)",
    )

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="true only when replaying a rosbag with --clock",
    )

    params = LaunchConfiguration("params_file")
    use_sim_time = {
        "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}

    global_republisher = Node(
        package="global_planning",
        executable="global_trajectory_publisher_node",
        name="global_trajectory_publisher_node",
        output="screen",
        parameters=[params, {
            "map_name": LaunchConfiguration("map_name"),
            "output_base_dir": LaunchConfiguration("output_base_dir"),
            "raceline_name": ParameterValue(LaunchConfiguration("raceline"), value_type=str),
        }, use_sim_time],
    )

    frenet_odom = Node(
        package="global_planning",
        executable="frenet_odom_node",
        name="frenet_odom_node",
        output="screen",
        parameters=[params, use_sim_time],
    )

    # lap_counter_node는 기본 스택에 포함되지 않는다. 필요하면
    # lap_counter.launch.py로 단독 실행한다.
    return LaunchDescription([
        params_arg,
        map_name_arg,
        output_base_dir_arg,
        raceline_arg,
        use_sim_time_arg,
        global_republisher,
        frenet_odom,
    ])
