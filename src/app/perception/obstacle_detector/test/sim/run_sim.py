#!/usr/bin/env python3
"""
주행 시뮬을 화면 없이 돌려 검출 결과를 실제 위치와 비교한다.

맵 만들기, 시뮬레이터, 자율주행, 검출기, 상대차, 채점을 한 번에 실행한다.
    python3 run_sim.py --layout left --opponent 1.5
    python3 run_sim.py --suite all --jobs 4 --out ~/sim_results
"""
import argparse
from bisect import bisect_left
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import cv2
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[5]
MAP = REPO / 'resources/maps/kinematic_localization/map.yaml'
RACELINE = REPO / 'resources/raceline/sim_fast/map/global_waypoints.json'
GYM = Path.home() / 'f1tenth_sim'

# 상대차 속도(중앙값) -> (상대차 speed_scale, 내 차 max_speed). 내 차가 들이받지 않는 조합.
OPPONENT = {'1.0': (0.22, 1.0), '1.5': (0.35, 1.5), '2.1': (0.50, 2.2), '2.8': (0.70, 3.6)}
OUTLIERS = ('none', 'speckle', 'ghost', 'dropout', 'yaw', 'jump')

LIDAR_X = 0.27           # 시뮬레이터 라이다 위치 [m]
OPPONENT_CENTER = 0.165  # base_link에서 시뮬 상대차 차체 중심까지 [m]
RANGE_M = 13.0           # 검출기 전방 범위 [m]
NEAR_M = 8.0             # 정지 장애물 검출률을 재는 거리 [m]
MATCH_M = 1.0            # 실제 상대차와 이 거리 안이면 같은 물체 [m]
STOPPED_MPS = 0.3        # 이보다 느리면 박스에 걸려 멈춘 상대차로 보고 검출률에서 뺀다 [m/s]
BOX_MATCH_M = 0.6        # 실제 박스와 이 거리 안이면 같은 물체 [m]

SUITES = {
    'static': [dict(layout=name) for name in
               ('online', 'left', 'right', 'corner', 'dense', 'wall')]
    + [dict(layout='left', ego_speed=3.0), dict(layout='dense', ego_speed=3.0)],
    'opponent': [dict(opponent=v) for v in OPPONENT],
    'both': [dict(layout=name, opponent=v)
             for name in ('left', 'right', 'corner', 'dense') for v in OPPONENT
             if (name, v) != ('dense', '2.8')],  # 상대차가 박스에 부딪혀 맵 밖으로 나감
    'outlier': [dict(layout='left', opponent='1.5', outlier=o) for o in OUTLIERS],
}
SUITES['all'] = [s for name in ('static', 'opponent', 'both', 'outlier') for s in SUITES[name]]


class Track:
    """레이싱 라인과 벽 지도."""

    def __init__(self):
        points = json.loads(RACELINE.read_text())['global_traj_wpnts_iqp']['wpnts']
        self.xy = np.array([(p['x_m'], p['y_m']) for p in points])
        self.s = np.array([p['s_m'] for p in points])
        self.yaw = np.array([p['psi_rad'] for p in points])
        self.length = self.s[-1] + math.dist(self.xy[-1], self.xy[0])
        info = yaml.safe_load(MAP.read_text())
        self.occupied_below = 255 * (1 - info['occupied_thresh'])
        self.resolution, self.origin = info['resolution'], info['origin']
        self.wall = self.read(MAP.parent / info['image'])

    def read(self, image):
        return np.flipud(cv2.imread(str(image), cv2.IMREAD_GRAYSCALE)) < self.occupied_below

    def to_s(self, x, y):
        i = int(np.argmin(np.hypot(self.xy[:, 0] - x, self.xy[:, 1] - y)))
        along = (x - self.xy[i, 0]) * math.cos(self.yaw[i]) + \
            (y - self.xy[i, 1]) * math.sin(self.yaw[i])
        return (self.s[i] + along) % self.length

    def to_xy(self, s, d):
        i = int(np.argmin(np.abs(self.s - s)))
        along, yaw = s - self.s[i], self.yaw[i]
        return (self.xy[i, 0] + along * math.cos(yaw) - d * math.sin(yaw),
                self.xy[i, 1] + along * math.sin(yaw) + d * math.cos(yaw))

    def ahead(self, s_from, s_to):
        return (s_to - s_from + self.length / 2) % self.length - self.length / 2

    def visible(self, start, end, wall=None):
        wall = self.wall if wall is None else wall
        count = int(math.dist(start, end) / 0.02) + 2
        columns = ((np.linspace(start[0], end[0], count) - self.origin[0]) / self.resolution)
        rows = ((np.linspace(start[1], end[1], count) - self.origin[1]) / self.resolution)
        rows, columns = rows.astype(int), columns.astype(int)
        if min(rows.min(), columns.min()) < 0 or \
                rows.max() >= wall.shape[0] or columns.max() >= wall.shape[1]:
            return False  # 충돌로 맵 밖에 나간 차
        return not wall[rows, columns].any()


def corrupt(ranges, kind, frame, rng):
    """/scan에 이상치를 넣는다. 0.5초 조용하고 0.5초 넣기를 반복하는 것은 yaw와 jump."""
    out = np.array(ranges)
    burst = frame % 40 >= 20
    if kind == 'speckle':      # 광선의 1%가 실제보다 짧은 임의 거리
        hit = rng.random(out.size) < 0.01
        out[hit] = np.minimum(out[hit], 30.0) * rng.uniform(0.1, 0.95, hit.sum())
    elif kind == 'ghost':      # 0.25초마다 한 스캔, 폭 0.3 m 가짜 물체 1개
        if frame % 10 == 0:
            distance = rng.uniform(1.5, 6.0)
            width = max(6, int(0.3 / distance / 0.00436))
            start = rng.integers(400, 680 - width)
            if out[start:start + width].min() > distance:
                out[start:start + width] = distance
    elif kind == 'dropout':    # 광선의 30%가 반사 없음
        out[rng.random(out.size) < 0.3] = 65.533
    elif kind == 'yaw' and burst:   # 방향이 2도 틀어짐 (위치추정 오차)
        out = np.roll(out, 8)
    elif kind == 'jump' and frame % 40 == 0:  # 1초마다 한 스캔만 거리가 0.3 m 길어짐
        out = out + 0.3
    return out


def record(args, boxes, track, is_alive):
    """토픽을 받아 스캔별로 실제 위치와 비교한 기록을 만든다."""
    from f110_msgs.msg import ObstacleArray
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan

    rclpy.init()
    node = Node('perception_eval')
    stamp = lambda msg: msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9  # noqa: E731
    poses = {'ego': [], 'opp': []}
    messages = []
    moving = 'opp' if args.opponent else 'ego'
    state = {'start': None, 'frame': 0}
    rng = np.random.default_rng(1)

    def on_odom(msg, name):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        speed = msg.twist.twist.linear.x
        poses[name].append((stamp(msg), p.x, p.y, 2.0 * math.atan2(q.z, q.w), speed))
        if name == moving and state['start'] is None and speed > 0.3:
            state['start'] = stamp(msg)

    def on_obstacles(msg, topic):
        if state['start'] is not None:
            messages.append((stamp(msg), topic, [
                (o.id, o.x_center, o.y_center, o.vs, bool(o.is_visible and o.has_cartesian))
                for o in msg.obstacles]))

    def on_scan(msg):
        msg.ranges = corrupt(msg.ranges, args.outlier, state['frame'], rng).tolist()
        state['frame'] += 1
        scan_pub.publish(msg)

    for name in poses:
        node.create_subscription(
            Odometry, f'/{name}_racecar/odom', lambda m, n=name: on_odom(m, n), 50)
    for topic in ('static_obs', 'confirmed_static_obs', 'opp_obs'):
        node.create_subscription(
            ObstacleArray, f'/{topic}', lambda m, t=topic: on_obstacles(m, t), 50)
    if args.outlier != 'none':
        scan_pub = node.create_publisher(LaserScan, '/scan_outlier', 10)
        node.create_subscription(LaserScan, '/scan', on_scan, 10)

    began = time.time()
    while state['start'] is None or not poses['ego'] or \
            poses['ego'][-1][0] - state['start'] < args.seconds:
        rclpy.spin_once(node, timeout_sec=0.1)
        if not is_alive() or time.time() - began > args.seconds + 60:
            break
    rclpy.shutdown()
    if state['start'] is None or not messages:
        raise RuntimeError('차가 움직이지 않거나 검출 토픽이 나오지 않음')
    return score(args, boxes, track, poses, messages, state['start'])


def score(args, boxes, track, poses, messages, start):
    times = {name: [p[0] for p in rows] for name, rows in poses.items()}

    def pose_at(name, t):
        i = min(bisect_left(times[name], t), len(times[name]) - 1)
        return poses[name][i]

    def shift(pose, distance):
        return pose[1] + distance * math.cos(pose[3]), pose[2] + distance * math.sin(pose[3])

    def true_speed(t):  # 레이싱 라인을 따라 간 거리의 변화율. 검출기의 vs와 같은 정의
        a, b = pose_at('opp', t - 0.05), pose_at('opp', t + 0.05)
        ds = track.ahead(track.to_s(*shift(a, OPPONENT_CENTER)),
                         track.to_s(*shift(b, OPPONENT_CENTER)))
        return ds / max(1e-3, b[0] - a[0])

    boxes_seen, boxes_hit = [0] * len(boxes), [0] * len(boxes)
    first_seen = [None] * len(boxes)
    box_ids, box_errors = [set() for _ in boxes], []
    box_as_opponent, false_static, false_opponent = 0, defaultdict(list), 0
    seen = hit = changes = opponent_as_static = stopped_scans = 0
    last_id, speed_errors, position_errors, raw = None, [], [], []
    static_ids, opponent_ids = set(), set()
    counts = defaultdict(int)

    for t, topic, obstacles in messages:
        # 처음 1초는 동적으로 판정되는 데 필요한 시간이라 뺀다.
        if t - start < 1.0:
            continue
        counts[topic] += 1
        ego = pose_at('ego', t)
        lidar = shift(ego, LIDAR_X)
        ego_s = track.to_s(ego[1], ego[2])
        car = shift(pose_at('opp', t), OPPONENT_CENTER) if args.opponent else None

        def near_box(x, y):
            gaps = [math.dist((x, y), b['xy']) for b in boxes]
            return int(np.argmin(gaps)) if gaps and min(gaps) < BOX_MATCH_M else None

        def near_car(x, y, limit=MATCH_M):
            return car is not None and math.dist((x, y), car) < limit

        measured = [o for o in obstacles if o[4]]
        if topic == 'opp_obs':
            for o in measured:
                box = near_box(o[1], o[2])
                if near_car(o[1], o[2], 2.0):
                    continue
                false_opponent += 1
                box_as_opponent += box is not None
            if car is None:
                continue
            match = next((o for o in measured if near_car(o[1], o[2])), None)
            stopped = pose_at('opp', t)[4] < STOPPED_MPS
            stopped_scans += stopped
            in_view = not stopped and math.dist(lidar, car) < RANGE_M and \
                track.visible(lidar, car, track.wall_and_boxes) and \
                track.ahead(ego_s, track.to_s(*car)) > 0
            seen += in_view
            if match:
                hit += in_view
                changes += last_id is not None and match[0] != last_id
                last_id = match[0]
                opponent_ids.add(match[0])
                if in_view:
                    speed = true_speed(t)
                    speed_errors.append(match[3] - speed)
                    position_errors.append(math.dist(match[1:3], car))
                    raw.append((round(t - start, 3), round(speed, 3), round(match[3], 3)))
        elif topic == 'confirmed_static_obs':
            hits = {}
            for o in measured:
                box = near_box(o[1], o[2])
                if box is None:
                    opponent_as_static += near_car(o[1], o[2])
                    if not near_car(o[1], o[2]):
                        false_static[o[0]].append(o[1:3])
                    continue
                hits[box] = o
                if not near_car(o[1], o[2]):
                    static_ids.add(o[0])
                    box_ids[box].add(o[0])
                    box_errors.append(math.dist(o[1:3], boxes[box]['xy']))
            for i, b in enumerate(boxes):
                gap = math.dist(lidar, b['xy'])
                if i in hits and first_seen[i] is None:
                    first_seen[i] = gap
                if gap < NEAR_M and track.ahead(ego_s, b['s']) > 0.3 and \
                        track.visible(lidar, b['xy']):
                    boxes_seen[i] += 1
                    boxes_hit[i] += i in hits

    mean = lambda v: round(float(np.mean(v)), 2) if len(v) else None  # noqa: E731
    path = np.array([p[1:3] for p in poses['ego'] if p[0] >= start])
    result = {'ego_m': round(float(np.hypot(*np.diff(path, axis=0).T).sum()), 1),
              'scans': counts['opp_obs']}
    if boxes:
        passed = [i for i, n in enumerate(boxes_seen) if n >= 20]
        result.update({
            'boxes_found': f'{sum(boxes_hit[i] > 0 for i in passed)}/{len(passed)}',
            'box_detected_percent': round(
                100 * sum(boxes_hit) / max(1, sum(boxes_seen)), 1),
            'box_first_confirmed_m': mean([v for v in first_seen if v is not None]),
            'box_position_error_m': mean(box_errors),
            'box_max_ids': max((len(ids) for ids in box_ids), default=0),
            'box_as_opponent_scans': box_as_opponent})
    result['false_static_scans'] = sum(len(v) for v in false_static.values())
    result['false_static_at'] = [
        [round(float(c), 2) for c in np.median(v, axis=0)] for v in false_static.values()]
    result['false_opponent_scans'] = false_opponent
    if args.opponent:
        error = np.array(speed_errors)
        result.update({
            'opponent_stopped_percent': round(
                100 * stopped_scans / max(1, counts['opp_obs']), 1),
            'opponent_visible_percent': round(100 * seen / max(1, counts['opp_obs']), 1),
            'opponent_detected_percent': round(100 * hit / max(1, seen), 1),
            'opponent_id_changes': changes,
            'opponent_position_error_m': mean(position_errors),
            'speed_error_mean': mean(error),
            'speed_error_abs_mean': mean(np.abs(error)),
            'speed_error_abs_p95':
                round(float(np.percentile(np.abs(error), 95)), 2) if len(error) else None,
            'opponent_as_static_scans': opponent_as_static,
            'shared_ids': len(static_ids & opponent_ids)})
    if args.raw:
        Path(args.raw).write_text(json.dumps(raw))
    return result


def make_map(layout, folder):
    """장애물을 그려 넣은 맵을 만들고, 장애물의 실제 위치를 돌려준다."""
    sys.path.insert(0, str(REPO / 'src/tools'))
    import bake_obstacles as bake
    boxes = [dict(b) for b in yaml.safe_load((HERE / 'layouts.yaml').read_text())[layout]]
    if not boxes:
        return str(MAP.with_suffix('')), []
    config = {'map_yaml': str(MAP), 'raceline_json': str(RACELINE),
              'output_prefix': str(folder / 'map'), 'obstacles': boxes}
    (folder / 'layout.yaml').write_text(yaml.safe_dump(config))
    subprocess.run([sys.executable, bake.__file__, '--config', folder / 'layout.yaml', '--force'],
                   check=True, stdout=subprocess.DEVNULL)
    line = bake.Raceline(bake.load_waypoints(RACELINE, 'global_traj_wpnts_iqp'))
    for box in boxes:
        pose = line.at(box['s'])
        box['xy'] = (pose['x'] - box['d'] * math.sin(pose['yaw']),
                     pose['y'] + box['d'] * math.cos(pose['yaw']))
    return str(folder / 'map'), boxes


def run_one(args):
    """시뮬 1회. 결과 dict를 돌려준다."""
    folder = Path(args.log or tempfile.mkdtemp(prefix='perception_sim_'))
    folder.mkdir(parents=True, exist_ok=True)
    track = Track()
    map_path, boxes = make_map(args.layout, folder)
    track.wall_and_boxes = track.read(f'{map_path}.png')
    scale, ego_speed = OPPONENT[args.opponent] if args.opponent else (None, 1.5)
    ego_speed = args.ego_speed or ego_speed

    config = yaml.safe_load((GYM / 'f1tenth_gym_ros/config/sim.yaml').read_text())
    config['bridge']['ros__parameters'].update(
        map_path=map_path, num_agent=2 if args.opponent else 1)
    (folder / 'sim.yaml').write_text(yaml.safe_dump(config))

    processes = []

    def start(name, command, workspace=REPO):
        log = open(folder / f'{name}.log', 'w')
        processes.append(subprocess.Popen(
            ['bash', '-c', f'source {workspace}/install/setup.bash; exec {command}'],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True, cwd=REPO))
        return processes[-1]

    try:
        bridge = start('sim', f'{GYM}/install/f1tenth_gym_ros/lib/f1tenth_gym_ros/gym_bridge '
                       f'--ros-args -r __node:=bridge --params-file {folder}/sim.yaml', GYM)
        time.sleep(4)
        stack = start('stack', 'ros2 launch ifac_bringup simulation_stack.launch.py map_name:=map '
                      f'max_speed:={ego_speed} localization:=kicp start_obstacle_detector:=false')
        overrides = ''.join(f' -p {item}' for item in args.set)
        scan = '/scan' if args.outlier == 'none' else '/scan_outlier'
        start('detector', 'ros2 run obstacle_detector obstacle_detector_node --ros-args '
              '-r __node:=obstacle_detector --params-file '
              f'{args.config or HERE.parents[1] / "config/obstacle_detector.yaml"} '
              '-p ego_odom_topic:=/ego_racecar/odom -p map_topic:=/local_planning/reference_map '
              f'-p scan_topic:={scan}{overrides}')
        if args.opponent:
            time.sleep(14)
            subprocess.run(
                ['ros2', 'topic', 'pub', '-t', '2', '-w', '1', '/goal_pose',
                 'geometry_msgs/msg/PoseStamped',
                 '{header: {frame_id: map}, pose: {position: {x: -9.573, y: 2.06}, '
                 'orientation: {z: -0.4006, w: 0.9163}}}'],
                stdout=subprocess.DEVNULL, timeout=30)
            start('opponent', 'ros2 launch new_map_con opponent_simulator.launch.py '
                  f'speed_scale:={scale}')
        return record(args, boxes, track,
                      lambda: bridge.poll() is None and stack.poll() is None)
    finally:
        for sig, wait in ((signal.SIGINT, 4), (signal.SIGTERM, 1), (signal.SIGKILL, 0)):
            for p in reversed(processes):
                try:
                    os.killpg(p.pid, sig)
                except ProcessLookupError:
                    pass
            time.sleep(wait)


def name_of(case):
    name = case.get('layout', 'empty')
    if case.get('opponent'):
        name += f'_opp{case["opponent"]}'
    if case.get('ego_speed'):
        name += f'_ego{case["ego_speed"]}'
    if case.get('outlier', 'none') != 'none':
        name += f'_{case["outlier"]}'
    return name


def run_suite(args):
    """여러 조합을 서로 다른 ROS_DOMAIN_ID에서 동시에 돌린다."""
    out = Path(args.out).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    cases = [(c, i) for c in SUITES[args.suite] for i in range(1, args.repeat + 1)]

    def job(item):
        (case, number), index = item
        name = f'{name_of(case)}_{number}'
        command = [sys.executable, __file__, '--seconds', str(args.seconds),
                   '--log', str(out / name), '--raw', str(out / f'{name}.raw.json')]
        for key, value in case.items():
            command += [f'--{key.replace("_", "-")}', str(value)]
        for item in args.set:
            command += ['--set', item]
        if args.config:
            command += ['--config', args.config]
        env = dict(os.environ, ROS_LOCALHOST_ONLY='1',
                   ROS_DOMAIN_ID=str(args.domain + index % 40))
        time.sleep((index % args.jobs) * 1.5)
        done = subprocess.run(command, env=env, capture_output=True, text=True)
        text = done.stdout.strip().splitlines()
        result = json.loads(text[-1]) if done.returncode == 0 and text else \
            {'error': (done.stderr.strip().splitlines() or ['?'])[-1]}
        (out / f'{name}.json').write_text(json.dumps(result, ensure_ascii=False))
        print(name, json.dumps(result, ensure_ascii=False), flush=True)
        return result

    with ThreadPoolExecutor(args.jobs) as pool:
        results = list(pool.map(job, [(c, i) for i, c in enumerate(cases)]))
    return 1 if any('error' in r for r in results) else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    layouts = list(yaml.safe_load((HERE / 'layouts.yaml').read_text()))
    parser.add_argument('--layout', default='empty', choices=layouts, help='장애물 배치')
    parser.add_argument('--opponent', choices=list(OPPONENT), help='상대차 속도 중앙값 [m/s]')
    parser.add_argument('--ego-speed', type=float, help='내 차 최고 속도 [m/s]')
    parser.add_argument('--outlier', default='none', choices=OUTLIERS, help='넣을 이상치')
    parser.add_argument('--seconds', type=float, default=40.0)
    parser.add_argument('--set', action='append', default=[], metavar='이름:=값',
                        help='검출기 설정 바꾸기. 예: opponent_reid_max_sec:=0.0')
    parser.add_argument('--config', help='다른 검출기 YAML')
    parser.add_argument('--raw', help='스캔별 (시각, 실제 속도, 추정 속도) 저장')
    parser.add_argument('--log', help='로그 폴더')
    parser.add_argument('--suite', choices=list(SUITES), help='정해진 조합을 한꺼번에 실행')
    parser.add_argument('--jobs', type=int, default=2, help='동시에 돌릴 개수')
    parser.add_argument('--repeat', type=int, default=1)
    parser.add_argument('--out', default='sim_results', help='--suite 결과 폴더')
    parser.add_argument('--domain', type=int, default=60, help='--suite의 첫 ROS_DOMAIN_ID (61까지)')
    args = parser.parse_args()
    if args.suite:
        return run_suite(args)
    print(json.dumps(run_one(args), ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
