#!/usr/bin/env python3
"""control_map_node가 입력이 끊겼을 때 합의안(16-1, 16-2, 16-4)대로 서는지 확인한다. 약 15초.

    ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1 python3 check_input_loss_stop.py
"""

import math
import subprocess
import sys
import time

from f110_msgs.msg import Wpnt, WpntArray
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from ackermann_msgs.msg import AckermannDriveStamped

RADIUS = 5.0


def loop():
    """반지름 5 m 원 경로."""
    msg = WpntArray()
    msg.header.frame_id = 'map'
    count = 314
    for i in range(count):
        a = 2 * math.pi * i / count
        msg.wpnts.append(Wpnt(
            id=i, s_m=RADIUS * a, x_m=RADIUS * math.cos(a), y_m=RADIUS * math.sin(a),
            psi_rad=a + math.pi / 2, kappa_radpm=1 / RADIUS, vx_mps=2.0, d_left=1.0, d_right=1.0))
    return msg


def run(extra):
    """시나리오 하나를 돌리고 단계별 마지막 속도 명령을 돌려준다."""
    # process group이 아니라 노드 실행 파일을 직접 띄워 terminate가 바로 닿게 한다.
    prefix = subprocess.check_output(['ros2', 'pkg', 'prefix', 'f1tenth_control'], text=True).strip()
    process = subprocess.Popen(
        [f'{prefix}/lib/f1tenth_control/control_map_node', '--ros-args',
         '-p', 'odom_topic:=/odom_test', *extra],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    node = rclpy.create_node('input_loss_check')
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pubs = {'odom': node.create_publisher(Odometry, '/odom_test', 10),
            'local': node.create_publisher(WpntArray, '/local_waypoints', 10),
            'mode': node.create_publisher(String, '/drive_mode', 10)}
    path = loop()
    node.create_publisher(WpntArray, '/global_waypoints', latched).publish(path)
    speeds = []
    node.create_subscription(
        AckermannDriveStamped, '/drive_autonomous', lambda m: speeds.append(m.drive.speed), 10)

    def phase(seconds, odom=True, local=True, mode='autonomous'):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if odom:
                msg = Odometry()
                msg.header.frame_id = 'map'
                msg.pose.pose.position.x = RADIUS
                msg.pose.pose.orientation.z = msg.pose.pose.orientation.w = math.sqrt(0.5)
                msg.twist.twist.linear.x = 1.0
                pubs['odom'].publish(msg)
            if local:
                pubs['local'].publish(path)
            if mode:
                pubs['mode'].publish(String(data=mode))
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(0.01)
        return speeds[-1] if speeds else None

    try:
        result = {'주행': phase(2.5),
                  '경로 끊김': phase(0.8, local=False),
                  '경로 복구': phase(1.0),
                  '위치 0.42초 끊김 뒤': (phase(0.42, odom=False), phase(0.5))[1],
                  '위치 끊김': phase(1.0, odom=False),
                  '위치 복구, 버튼 없음': phase(1.0),
                  '수동': phase(0.3, mode='manual'),
                  '자율 다시 누름': phase(1.0)}
    finally:
        process.terminate()
        process.wait()
        node.destroy_node()
    return result


def main():
    rclpy.init()
    moving = {'주행', '경로 복구', '위치 0.42초 끊김 뒤', '자율 다시 누름'}
    stopped = {'경로 끊김', '위치 끊김', '위치 복구, 버튼 없음'}
    ok = True
    for title, extra, go, stop in (
            ('기본', [], moving, stopped),
            ('allow_global_fallback', ['-p', 'allow_global_fallback:=true'],
             moving | {'경로 끊김'}, stopped - {'경로 끊김'})):
        result = run(extra)
        for name, speed in result.items():
            good = speed is not None and (
                name not in go or speed > 0.1) and (name not in stop or speed == 0.0)
            ok &= good
            print(f'{"PASS" if good else "FAIL"} [{title}] {name}: {speed}')
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
