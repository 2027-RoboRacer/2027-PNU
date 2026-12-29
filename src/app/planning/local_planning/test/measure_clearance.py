#!/usr/bin/env python3
"""
시뮬레이터에서 실제 차체와 벽, 장애물 사이의 최소 간격을 잰다.

시뮬레이터(num_agent: 1)와 자율주행을 켠 뒤 실행한다. 맵 해상도(5 cm)만큼 오차가 있다.
    python3 measure_clearance.py --seconds 40
"""
import argparse
import math

import numpy as np
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.ndimage import distance_transform_edt

FRONT, REAR, HALF_WIDTH = 0.455, 0.095, 0.153  # docs/vehicle/miru_2027.md


class Recorder(Node):

    def __init__(self):
        super().__init__('measure_clearance')
        xs, ys = np.linspace(-REAR, FRONT, 23), np.linspace(-HALF_WIDTH, HALF_WIDTH, 13)
        self.body = np.array([(x, y) for x in xs for y in (ys[0], ys[-1])] +
                             [(x, y) for x in (xs[0], xs[-1]) for y in ys])
        self.grid = None
        self.rows = []
        self.create_subscription(
            OccupancyGrid, '/map', self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Odometry, '/ego_racecar/odom', self.on_odom, 10)

    def on_map(self, msg):
        info = msg.info
        free = np.array(msg.data).reshape(info.height, info.width) < 65
        self.grid = (distance_transform_edt(free) * info.resolution, info.resolution,
                     info.origin.position.x, info.origin.position.y)

    def on_odom(self, msg):
        if self.grid is None:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = 2.0 * math.atan2(q.z, q.w)
        c, s = math.cos(yaw), math.sin(yaw)
        points = self.body @ np.array([[c, s], [-s, c]]) + (p.x, p.y)
        distance, resolution, x0, y0 = self.grid
        cells = ((points - (x0, y0)) / resolution).astype(int)
        # 거리는 셀 중심 기준이라 반 칸을 뺀다.
        gap = distance[cells[:, 1], cells[:, 0]].min() - 0.5 * resolution
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.rows.append((stamp, p.x, p.y, msg.twist.twist.linear.x, gap))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=40.0)
    args = parser.parse_args()
    rclpy.init()
    node = Recorder()
    end = node.get_clock().now().nanoseconds * 1e-9 + args.seconds
    while node.get_clock().now().nanoseconds * 1e-9 < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    rows = np.array(node.rows)
    if len(rows) < 2:
        raise SystemExit('측정 실패: /map과 /ego_racecar/odom이 나오는지 확인')
    steps = np.diff(rows[:, 0])
    worst = rows[np.argmin(rows[:, 4])]
    print(f'distance_m: {np.hypot(*np.diff(rows[:, 1:3], axis=0).T).sum():.1f}')
    print(f'stopped_sec: {steps[np.abs(rows[1:, 3]) < 0.05].sum():.1f}')
    print(f'min_clearance_m: {worst[4]:.3f} at x={worst[1]:.2f} y={worst[2]:.2f}')
    print(f'contact_sec: {steps[rows[1:, 4] <= 0.0].sum():.2f}')


if __name__ == '__main__':
    main()
