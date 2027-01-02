#!/usr/bin/env python3
"""시뮬 주행 중 몇 바퀴를 재서 l1_preview_enable 켬/끔을 비교할 숫자를 출력한다.

사용: python3 measure_l1_preview.py <이름> [--laps 3]
출발 바퀴는 버리고 그다음 바퀴부터 잰다. 읽기만 하며 아무것도 발행하지 않는다.
옆 오차는 코너 바깥쪽이 +, 안쪽이 -다.
"""
import argparse

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import WpntArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import MarkerArray

CORNER_KAPPA = 0.3  # 이 곡률을 넘는 구간을 코너로 본다 [1/m]
APPROACH = 1.0      # 코너 시작 전 이만큼도 진입에 넣는다 [m]


class Recorder(Node):
    def __init__(self, laps):
        super().__init__('measure_l1_preview')
        self.laps = laps
        self.path = None
        self.pose, self.odom, self.steer, self.l1, self.lap_t = None, [], [], [], []
        self.last_s = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(WpntArray, '/global_waypoints', self.on_path, latched)
        self.create_subscription(Odometry, '/ego_racecar/odom', self.on_odom, 50)
        self.create_subscription(AckermannDriveStamped, '/drive', self.on_cmd, 50)
        self.create_subscription(MarkerArray, '/debug/l1_lookahead', self.on_l1, 50)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_path(self, m):
        self.path = np.array([(w.x_m, w.y_m, w.psi_rad, w.kappa_radpm, w.s_m) for w in m.wpnts])

    def on_odom(self, m):
        if self.path is None:
            return
        x, y = m.pose.pose.position.x, m.pose.pose.position.y
        self.pose = (x, y)
        i = int(np.argmin(np.hypot(self.path[:, 0] - x, self.path[:, 1] - y)))
        px, py, psi, _, s = self.path[i]
        left = -np.sin(psi) * (x - px) + np.cos(psi) * (y - py)
        self.odom.append((self.now(), i, left, m.twist.twist.linear.x))
        if self.last_s is not None and self.last_s - s > 5.0:  # s가 끝에서 0으로 돌아감
            self.lap_t.append(self.now())
            print(f'출발선 통과 {len(self.lap_t)}/{self.laps + 1}', flush=True)
        self.last_s = s

    def on_cmd(self, m):
        self.steer.append((self.now(), m.drive.steering_angle))

    def on_l1(self, m):
        if self.pose is not None and m.markers:
            p = m.markers[0].pose.position
            self.l1.append((self.now(), np.hypot(p.x - self.pose[0], p.y - self.pose[1])))

    def done(self):
        return len(self.lap_t) > self.laps


def corner_labels(path):
    """점마다 (코너 방향, 구간)을 정한다. 구간: 0 직선, 1 진입(정점 전), 2 탈출(정점 뒤)."""
    kappa, n = path[:, 3], len(path)
    gap = np.median(np.hypot(*np.diff(path[:, :2], axis=0).T))
    sign, part = np.zeros(n), np.zeros(n, int)
    corner = np.abs(kappa) > CORNER_KAPPA
    start = int(np.argmin(np.abs(kappa)))  # 직선에서 시작해 코너가 잘리지 않게 한다
    i = 0
    while i < n:
        a = (start + i) % n
        if not corner[a]:
            i += 1
            continue
        side, run = np.sign(kappa[a]), []
        while i < n and corner[(start + i) % n] and np.sign(kappa[(start + i) % n]) == side:
            run.append((start + i) % n)
            i += 1
        apex = int(np.argmax(np.abs(kappa[run])))
        before = [(run[0] - k) % n for k in range(1, int(APPROACH / gap) + 1)]
        before = [b for b in before if part[b] == 0]
        sign[run], sign[before] = side, side
        part[run[:apex + 1]], part[before], part[run[apex + 1:]] = 1, 1, 2
    return sign, part


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('name')
    p.add_argument('--laps', type=int, default=3)
    args = p.parse_args()

    rclpy.init()
    node = Recorder(args.laps)
    while rclpy.ok() and not node.done():
        rclpy.spin_once(node, timeout_sec=0.5)

    t0, t1 = node.lap_t[0], node.lap_t[-1]
    t, idx, left, _ = np.array(node.odom).T
    keep = (t >= t0) & (t <= t1)
    t, idx, left = t[keep], idx[keep].astype(int), left[keep]
    sign, part = corner_labels(node.path)
    outside = -left * sign[idx]
    part = part[idx]
    tl, l1 = np.array(node.l1).T
    l1 = np.interp(t, tl, l1)
    ts, st = np.array(node.steer).T
    grid = np.arange(t0, t1, 0.02)
    rate = np.abs(np.diff(np.interp(grid, ts, st))) / 0.02

    print(f'\n[{args.name}] {args.laps}바퀴')
    print(f'  랩타임 평균         {np.mean(np.diff(node.lap_t)):.2f} s')
    print(f'  경로 이탈           평균 {np.abs(left).mean():.3f} / 최대 {np.abs(left).max():.3f} m')
    for name, k in (('진입', 1), ('탈출', 2)):
        e = outside[part == k]
        print(f'  코너 {name} 옆 오차   평균 {e.mean():+.3f} / 바깥 최대 {max(e.max(), 0):.3f}'
              f' / 안쪽 최대 {max(-e.min(), 0):.3f} m')
    print('  목표점까지 거리     ' + ' / '.join(
        f'{name} {l1[part == k].mean():.2f}' for name, k in (('직선', 0), ('진입', 1), ('탈출', 2)))
        + ' m')
    print(f'  조향 변화 속도      평균 {rate.mean():.3f} / 상위 1% {np.percentile(rate, 99):.2f} rad/s')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
