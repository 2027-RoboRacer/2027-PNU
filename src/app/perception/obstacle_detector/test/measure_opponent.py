#!/usr/bin/env python3
"""
시뮬레이터의 실제 위치와 비교해 상대차 검출률, ID 유지, 속도 오차를 잰다.

시뮬레이터(num_agent: 2), 자율주행, 상대차 주행을 모두 켠 뒤 실행한다.
    python3 measure_opponent.py --seconds 35
"""
import argparse
import json
import math

import numpy as np
from f110_msgs.msg import ObstacleArray, WpntArray
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

LIDAR_X = 0.27          # 시뮬레이터 라이다 위치 [m]
OPPONENT_CENTER = 0.165  # base_link에서 상대차 차체 중심까지 [m]
RANGE_M = 13.0          # 검출기 전방 범위 [m]
MATCH_M = 1.0           # 실제 상대차와 이 거리 안이면 같은 물체로 본다 [m]
MOVING_MPS = 0.3


class Recorder(Node):

    def __init__(self):
        super().__init__('measure_opponent')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pose, self.rows = {}, []
        self.grid = self.line = self.start = None
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(WpntArray, '/global_waypoints', self.on_line, 10)
        for name in ('ego', 'opp'):
            self.create_subscription(
                Odometry, f'/{name}_racecar/odom',
                lambda msg, key=name: self.pose.__setitem__(key, msg), 10)
        self.create_subscription(ObstacleArray, '/opp_obs', self.on_opponent, 50)

    def on_map(self, msg):
        info = msg.info
        occupied = np.array(msg.data).reshape(info.height, info.width) >= 65
        self.grid = (occupied, info.resolution, info.origin.position.x, info.origin.position.y)

    def on_line(self, msg):
        self.line = np.array([(w.x_m, w.y_m, w.psi_rad) for w in msg.wpnts])

    def visible(self, start, end):
        occupied, resolution, x0, y0 = self.grid
        count = int(math.dist(start, end) / 0.02) + 2
        columns = ((np.linspace(start[0], end[0], count) - x0) / resolution).astype(int)
        rows = ((np.linspace(start[1], end[1], count) - y0) / resolution).astype(int)
        return not occupied[rows, columns].any()

    def on_opponent(self, msg):
        if len(self.pose) < 2 or self.grid is None or self.line is None:
            return
        ego, opp = (state(self.pose[key]) for key in ('ego', 'opp'))
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.start is None:
            if opp[3] < MOVING_MPS:
                return
            self.start = now
        lidar = ahead(ego, LIDAR_X)
        body = ahead(opp, OPPONENT_CENTER)
        hit = next((o for o in msg.obstacles if o.has_cartesian and
                    math.dist((o.x_center, o.y_center), body) < MATCH_M), None)
        yaw = self.line[np.argmin(np.hypot(*(self.line[:, :2] - body).T)), 2]
        distance = math.dist(lidar, body)
        self.rows.append({
            't': now - self.start, 'gap': distance,
            'v': opp[3] * math.cos(opp[2] - yaw),
            'visible': distance < RANGE_M and self.visible(lidar, body),
            'id': hit.id if hit else None, 'vs': hit.vs if hit else None,
            'false': any(not o.has_cartesian or math.dist((o.x_center, o.y_center), body) >= 2.0
                         for o in msg.obstacles if o.is_visible)})


def state(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return p.x, p.y, 2.0 * math.atan2(q.z, q.w), msg.twist.twist.linear.x


def ahead(pose, distance):
    return pose[0] + distance * math.cos(pose[2]), pose[1] + distance * math.sin(pose[2])


def summarize(rows):
    # 처음 1초는 동적으로 판정되는 데 필요한 시간이라 뺀다.
    rows = [r for r in rows if r['t'] > 1.0]
    seen = [r for r in rows if r['visible']]
    hits = [r for r in rows if r['id'] is not None]
    changes = hidden_changes = 0
    last = None
    hidden = False
    for row in rows:
        hidden = hidden or not row['visible']
        if row['id'] is None:
            continue
        if last is not None and row['id'] != last:
            changes += 1
            hidden_changes += hidden
        last, hidden = row['id'], False
    error = np.array([r['vs'] - r['v'] for r in hits if r['visible']])
    return {
        'seconds': round(rows[-1]['t'], 1), 'scans': len(rows),
        'opponent_speed_p10_p50_p90':
            [round(float(v), 2) for v in np.percentile([r['v'] for r in rows], (10, 50, 90))],
        'min_distance_m': round(min(r['gap'] for r in rows), 2),
        'visible_percent': round(100 * len(seen) / len(rows), 1),
        'detected_percent_when_visible':
            round(100 * sum(r['id'] is not None for r in seen) / max(1, len(seen)), 1),
        'id_changes': changes, 'id_changes_after_hidden': hidden_changes,
        'speed_error_mean': round(float(error.mean()), 2) if len(error) else None,
        'speed_error_abs_mean': round(float(np.abs(error).mean()), 2) if len(error) else None,
        'speed_error_abs_p95':
            round(float(np.percentile(np.abs(error), 95)), 2) if len(error) else None,
        'false_opponent_scans': sum(r['false'] for r in rows)}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=35.0)
    parser.add_argument('--raw', help='스캔별 기록을 저장할 JSON 파일')
    args = parser.parse_args()
    rclpy.init()
    node = Recorder()
    waited = node.get_clock().now()
    while node.start is None or not node.rows or node.rows[-1]['t'] < args.seconds:
        rclpy.spin_once(node, timeout_sec=0.1)
        elapsed = (node.get_clock().now() - waited).nanoseconds * 1e-9
        if elapsed > args.seconds + 20.0:
            break
    if not node.rows or node.rows[-1]['t'] <= 1.0:
        raise SystemExit('측정 실패: 상대차가 움직이는지, /opp_obs, /map, /global_waypoints가 나오는지 확인')
    if args.raw:
        with open(args.raw, 'w') as file:
            json.dump(node.rows, file)
    for key, value in summarize(node.rows).items():
        print(f'{key}: {value}')


if __name__ == '__main__':
    main()
