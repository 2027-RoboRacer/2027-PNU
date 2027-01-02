#!/usr/bin/env python3
"""시뮬 주행 중 몇 바퀴를 재서 friction_circle 켬/끔을 비교할 숫자를 출력한다.

사용: python3 measure_friction_circle.py <이름> --base-accel <base_max_accel 값> [--laps 3]
출발 바퀴는 버리고 그다음 바퀴부터 잰다. 읽기만 하며 아무것도 발행하지 않는다.
"""
import argparse

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node

WINDOW = 0.1  # 가속도를 구하는 구간 [s]


def slope(t, v):
    """WINDOW 동안의 평균 기울기 [m/s²]. 뒤쪽 시각에 맞춰 돌려준다."""
    return (v - np.interp(t - WINDOW, t, v)) / WINDOW


class Recorder(Node):
    def __init__(self, laps):
        super().__init__('measure_friction_circle')
        self.laps = laps
        self.odom, self.cmd, self.lat_err, self.lap_t = [], [], [], []
        self.last_s = None
        self.create_subscription(Odometry, '/ego_racecar/odom', self.on_odom, 50)
        self.create_subscription(AckermannDriveStamped, '/drive', self.on_cmd, 50)
        self.create_subscription(Odometry, '/car_state/frenet/odom', self.on_frenet, 50)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, m):
        v = m.twist.twist.linear.x
        self.odom.append((self.now(), v, v * m.twist.twist.angular.z))

    def on_cmd(self, m):
        self.cmd.append((self.now(), m.drive.speed))

    def on_frenet(self, m):
        s = m.pose.pose.position.x
        self.lat_err.append((self.now(), m.pose.pose.position.y))
        if self.last_s is not None and self.last_s - s > 5.0:  # s가 끝에서 0으로 돌아감
            self.lap_t.append(self.now())
            print(f'출발선 통과 {len(self.lap_t)}/{self.laps + 1}', flush=True)
        self.last_s = s

    def done(self):
        return len(self.lap_t) > self.laps


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('name')
    p.add_argument('--base-accel', type=float, required=True)
    p.add_argument('--laps', type=int, default=3)
    p.add_argument('--lat-limit', type=float, default=3.4)
    args = p.parse_args()

    rclpy.init()
    node = Recorder(args.laps)
    while rclpy.ok() and not node.done():
        rclpy.spin_once(node, timeout_sec=0.5)

    t0, t1 = node.lap_t[0], node.lap_t[-1]
    t, v, a_lat = np.array(node.odom).T
    tc, vc = np.array(node.cmd).T
    te, err = np.array(node.lat_err).T
    a_real = slope(t, v)
    a_cmd = np.interp(t, tc, slope(tc, vc))
    a_lat = np.abs(a_lat)
    lap = (t >= t0) & (t <= t1)
    corner = lap & (a_lat > 0.5 * args.lat_limit)
    allowed = args.base_accel * np.sqrt(1.0 - np.minimum(1.0, a_lat / args.lat_limit) ** 2)
    over = lap & (a_cmd > 0.0) & (a_cmd > allowed + 0.3)  # 0.3: WINDOW 평균 때문에 생기는 오차
    over_time = np.sum(np.diff(t, append=t[-1])[over]) / args.laps
    peak = np.argmax(np.where(lap, a_lat, 0.0))

    print(f'\n[{args.name}] base_max_accel {args.base_accel}, {args.laps}바퀴')
    print(f'  랩타임 평균              {np.mean(np.diff(node.lap_t)):.2f} s')
    print(f'  최고 속도                {v[lap].max():.2f} m/s')
    print(f'  코너 가속 명령 최대      {a_cmd[corner].max():.2f} m/s² (횡가속이 한계의 50% 초과일 때)')
    print(f'  코너 실제 가속 최대      {a_real[corner].max():.2f} m/s²')
    print(f'  허용치를 넘긴 가속 명령  바퀴당 {over_time:.2f} s')
    print(f'  횡가속 최대              {a_lat[peak]:.2f} m/s² (그 순간 종가속 {a_real[peak]:+.2f})')
    print(f'  경로 이탈 최대           {np.abs(err[(te >= t0) & (te <= t1)]).max():.2f} m')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
