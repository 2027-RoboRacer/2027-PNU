"""Launch the IFAC autonomy stack after the external gym bridge is running."""

import fcntl
import json
import math
import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetLaunchConfiguration,
    TimerAction,
)
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def package_launch(package, filename, arguments=None, condition=None):
    path = os.path.join(get_package_share_directory(package), "launch", filename)
    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=(arguments or {}).items()
    )
    return GroupAction(
        actions=[include],
        scoped=True,
        condition=condition,
    )


def lock_single_instance(context):
    """Refuse a second stack: two controllers and localizers on one car drive it off the track."""
    domain = os.environ.get("ROS_DOMAIN_ID") or "0"
    lock_file = open(f"/tmp/ifac_simulation_stack_{os.getuid()}_{domain}.lock", "w")
    try:
        fcntl.flock(lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise RuntimeError(
            "simulation_stack이 이미 다른 터미널에서 실행 중입니다. 그쪽을 Ctrl+C로 끄고 다시 실행하세요."
        ) from None
    context.extend_globals({"simulation_stack_lock": lock_file})  # 종료할 때까지 잠금 유지


def select_map(context):
    """Use the map stored beside the raceline (new_map.py), else the maps built into the packages."""
    name = LaunchConfiguration("map_name").perform(context)
    bundled = Path(LaunchConfiguration("raceline_dir").perform(context)) / name / "map.yaml"
    if bundled.is_file():
        localization_map = wall_map = str(bundled)
    else:
        localization_map = name
        wall_map = os.path.join(
            get_package_share_directory("kinematic_localization"), "maps",
            "map_kissmap_render.yaml")
    return [
        SetLaunchConfiguration("localization_map", localization_map),
        SetLaunchConfiguration("wall_map", wall_map),
    ]


def start_from_raceline(context, stack):
    """Put the gym car on the raceline start, then start the stack.

    The gym spawns the car at (0, 0) while localization auto-initializes at the raceline start
    and accepts that wrong pose, so the car must be moved before anything drives.
    """
    bundle = (
        Path(LaunchConfiguration("raceline_dir").perform(context))
        / LaunchConfiguration("map_name").perform(context)
        / "global_waypoints.json"
    )
    start = json.loads(bundle.read_text())["global_traj_wpnts_iqp"]["wpnts"][0]
    message = {
        "header": {"frame_id": "map"},
        "pose": {"pose": {
            "position": {"x": start["x_m"], "y": start["y_m"]},
            "orientation": {
                "z": math.sin(start["psi_rad"] / 2.0),
                "w": math.cos(start["psi_rad"] / 2.0),
            },
        }},
    }
    # 구독자 2개(gym 브리지, 위치추정)가 모두 붙은 뒤에만 발행하고 끝난다.
    place_car = ExecuteProcess(
        cmd=["ros2", "topic", "pub", "-t", "2", "-w", "2", "/initialpose",
             "geometry_msgs/msg/PoseWithCovarianceStamped", json.dumps(message)],
        output="screen",
    )
    # gym은 마지막 /drive 명령을 계속 유지하므로, 재시작 때 굴러가지 않게 먼저 0으로 덮는다.
    stop_car = ExecuteProcess(
        cmd=["ros2", "topic", "pub", "-t", "2", "-w", "1", "/drive",
             "ackermann_msgs/msg/AckermannDriveStamped", "{}"],
        output="screen",
    )
    return [
        RegisterEventHandler(OnProcessExit(target_action=stop_car, on_exit=[place_car])),
        RegisterEventHandler(OnProcessExit(target_action=place_car, on_exit=stack)),
        stop_car,
    ]


def generate_launch_description():
    map_name = LaunchConfiguration("map_name")
    use_sim_time = LaunchConfiguration("use_sim_time")
    workspace_root = Path(get_package_prefix("ifac_bringup")).parent.parent
    # 실차가 기본으로 읽는 resources/raceline과 나눠, 빠른 시뮬 라인이 실차에 쓰이지 않게 한다.
    default_raceline_dir = os.environ.get(
        "IFAC_RACELINE_DIR", str(workspace_root / "resources" / "raceline" / "sim_fast")
    )

    localization_args = {
        "map_name": map_name,
        "use_sim_time": use_sim_time,
        "odom_topic": LaunchConfiguration("localization_odom_topic"),
        "base_frame": LaunchConfiguration("localization_base_frame"),
    }
    mcl = package_launch(
        "particle_filter_cpp",
        "mcl.launch.py",
        {
            **localization_args,
            "map_name": LaunchConfiguration("localization_map"),
            "laser_frame": LaunchConfiguration("localization_laser_frame"),
            "scan_match_enabled": "false",  # gym publishes no IMU
        },
        condition=LaunchConfigurationEquals("localization", "mcl"),
    )
    kicp = package_launch(
        "kinematic_localization",
        "kinematic_localization.launch.py",
        {
            **localization_args,
            # 기본 대응 거리(약 1 m)는 맵에 없는 장애물까지 벽에 맞춰 헤딩이 최대 29도 틀어진다.
            "use_adaptive_threshold": "false",
            "fixed_threshold": LaunchConfiguration("localization_match_distance"),
        },
        condition=LaunchConfigurationEquals("localization", "kicp"),
    )
    global_planning = package_launch(
        "global_planning",
        "global_planning.launch.py",
        {
            "map_name": map_name,
            "output_base_dir": LaunchConfiguration("raceline_dir"),
            "use_sim_time": use_sim_time,
        },
    )
    # lattice 플래너는 /local_waypoints와 /state를 직접 발행하므로 state_machine과 함께 켜지 않는다.
    # p3(local_planning + state_machine)는 쓰지 않는다. 되살리려면 이 파일의 p3 주석을 모두 풀고
    # src/app/planning/local_planning/COLCON_IGNORE를 지운 뒤 빌드한다.
    # local_planning = package_launch(
    #     "local_planning",
    #     "local_planning.launch.py",
    #     {
    #         "simulator": "true",
    #         "override_params_file": os.path.join(
    #             get_package_share_directory("ifac_bringup"),
    #             "config",
    #             "sim_local_planning.yaml",
    #         ),
    #         "use_sim_time": use_sim_time,
    #         "start_obstacle_detector": LaunchConfiguration("start_obstacle_detector"),
    #     },
    #     condition=LaunchConfigurationEquals("planner", "p3"),
    # )
    # state_machine = package_launch(
    #     "state_machine",
    #     "state_machine.launch.py",
    #     condition=LaunchConfigurationEquals("planner", "p3"),
    # )
    lattice_planner = package_launch(
        "lattice_planner",
        "lattice_planner.launch.py",
        {
            "simulator": "true",
            "override_params_file": os.path.join(
                get_package_share_directory("ifac_bringup"),
                "config",
                "sim_lattice_planner.yaml",
            ),
            "use_sim_time": use_sim_time,
            "start_obstacle_detector": LaunchConfiguration("start_obstacle_detector"),
            "reference_map": LaunchConfiguration("wall_map"),
        },
        condition=LaunchConfigurationEquals("planner", "lattice"),
    )
    control = package_launch(
        "f1tenth_control",
        "control_sim.launch.py",
        {
            "max_speed": LaunchConfiguration("max_speed"),
            "min_speed": LaunchConfiguration("min_speed"),
            "use_sim_time": use_sim_time,
        },
        condition=IfCondition(LaunchConfiguration("start_control")),
    )
    opponent = package_launch(
        "new_map_con",
        "opponent_simulator.launch.py",
        condition=IfCondition(LaunchConfiguration("with_opponent")),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "map_name",
            default_value=os.environ.get("F1_MAP", "map"),
            description="Map and raceline bundle name",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use /clock; the installed gym bridge uses wall time",
        ),
        DeclareLaunchArgument(
            "localization",
            default_value="mcl",
            choices=["mcl", "kicp"],
            description="Localizer: particle filter (mcl) or Kinematic-ICP (kicp)",
        ),
        DeclareLaunchArgument(
            "localization_laser_frame",
            default_value="ego_racecar/laser",
            description="Simulator LiDAR TF frame for the particle filter",
        ),
        DeclareLaunchArgument(
            "localization_odom_topic",
            default_value="/ego_racecar/odom",
            description="Simulator odometry input for localization",
        ),
        DeclareLaunchArgument(
            "localization_base_frame",
            default_value="ego_racecar/base_link",
            description="Simulator base TF frame for localization",
        ),
        DeclareLaunchArgument(
            "raceline_dir",
            default_value=default_raceline_dir,
            description="Absolute directory containing raceline map bundles",
        ),
        DeclareLaunchArgument(
            "localization_match_distance",
            default_value="0.5",
            description="kicp only: scan-to-map match distance [m]; keeps unmapped obstacles out of ICP",
        ),
        DeclareLaunchArgument(
            "max_speed",
            default_value="9.0",
            description="Control speed cap [m/s]; use 1.5 for the widest obstacle clearance",
        ),
        DeclareLaunchArgument(
            "min_speed",
            default_value="2.0",
            description="Floor of the curvature slowdown [m/s]; 3 or more nearly stops at the hairpin",
        ),
        DeclareLaunchArgument(
            "planner",
            default_value="lattice",
            choices=["lattice"],  # "p3"
            description="Local planner",
        ),
        DeclareLaunchArgument("start_obstacle_detector", default_value="true"),
        DeclareLaunchArgument("start_control", default_value="true"),
        DeclareLaunchArgument("with_opponent", default_value="false"),
        OpaqueFunction(function=lock_single_instance),
        OpaqueFunction(function=select_map),
        mcl,
        kicp,
        OpaqueFunction(function=start_from_raceline, args=[[
            global_planning,
            TimerAction(period=2.0, actions=[lattice_planner]),  # p3: local_planning
            # TimerAction(period=4.0, actions=[state_machine]),  # p3
            TimerAction(period=6.0, actions=[control]),
            TimerAction(period=8.0, actions=[opponent]),
        ]]),
    ])
