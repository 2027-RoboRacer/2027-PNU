#!/usr/bin/env python3
"""직진이나 조향을 골라 한 번 달리고, 줄자로 잰 값을 입력하면 vesc.yaml에 넣을 값을 보여 준다.

vesc.yaml은 읽기만 하고 고치지 않는다. 조이스틱 RB를 누르고 있는 동안만 달린다.
"""
import argparse
import ctypes
import math
import os
import re
import signal
import subprocess
import sys

from ament_index_python.packages import (
    get_package_prefix, get_package_share_directory, PackageNotFoundError)
import yaml

OFFSET = 'steering_angle_to_servo_offset'
GAIN = 'steering_angle_to_servo_gain'
GAIN_LEFT = GAIN + '_left'
GAIN_RIGHT = GAIN + '_right'
ERPM = 'speed_to_erpm_gain'
MAX_STRAIGHT_ERROR = 0.15   # [rad] 넘으면 오타나 서보암 문제로 본다
MAX_GAIN_CHANGE = 0.5       # 게인 변화율 한계. 넘으면 오타로 본다


HOLD = ('RB를 누르고 있으면 출발합니다. 줄자 값을 물을 때까지 계속 누르세요. 중간에 떼면 멈추고 측정을 버립니다.\n'
        '(bringup_with_modes로 켰으면 RB 대신 X -> A)')


class CalibrationError(ValueError):
    pass


def find_vesc_yaml(path=''):
    """경로를 주지 않으면 source된 f1tenth_stack의 설정을 쓴다. 심볼릭 링크는 원본까지 따라간다."""
    if not path:
        try:
            path = os.path.join(
                get_package_share_directory('f1tenth_stack'), 'config', 'vesc.yaml')
        except PackageNotFoundError:
            raise CalibrationError(
                'f1tenth_stack을 찾지 못했습니다. ~/f1tenth_ws/install/setup.bash를 source하거나 '
                'vesc.yaml 경로를 직접 주세요')
    path = os.path.realpath(os.path.expanduser(path))
    if not os.path.isfile(path):
        raise CalibrationError(f'파일이 없습니다: {path}')
    return path


def _pattern(key):
    return re.compile(rf'^(\s*{key}\s*:\s*)([^\s#]+)', re.M)


def read_value(text, key):
    values = {float(m.group(2)) for m in _pattern(key).finditer(text)}
    if len(values) > 1:
        raise CalibrationError(f'{key}가 서로 다른 값으로 여러 번 나옵니다: {sorted(values)}')
    return values.pop() if values else None


def read_vesc(path):
    """노드 파라미터 이름으로 읽는다. 게인이 하나뿐인 순정 파일이면 좌우에 같은 값을 쓴다."""
    with open(path, encoding='utf-8') as f:
        text = f.read()
    values = {k: read_value(text, k)
              for k in (OFFSET, GAIN_LEFT, GAIN_RIGHT, 'servo_min', 'servo_max', ERPM)}
    if values[GAIN_LEFT] is None and values[GAIN_RIGHT] is None:
        values[GAIN_LEFT] = values[GAIN_RIGHT] = read_value(text, GAIN)
    missing = [k for k, v in values.items() if v is None]
    if missing:
        raise CalibrationError(f'{path}에 없는 값: {", ".join(missing)}')
    return values


def signed(text):
    """L0.21 -> +0.21, R0.21 -> -0.21."""
    sign = {'L': 1.0, 'R': -1.0}.get(text[:1].upper())
    if sign is None:
        raise ValueError(text)
    return sign * positive(text[1:])


def positive(text):
    value = float(text)
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError(text)
    return value


def compute(vesc, car, distances, drifts, circles):
    """잰 값으로 바뀌는 항목만 돌려준다. 좌회전이 +."""
    new = {}
    if distances:
        ratio = sum(odom / actual for odom, actual in distances) / len(distances)
        new[ERPM] = vesc[ERPM] * ratio

    error = None
    if drifts:
        error = sum(math.atan(car['wheelbase'] * 2.0 * side / (forward ** 2 + side ** 2))
                    for forward, side in drifts) / len(drifts)
        if abs(error) > MAX_STRAIGHT_ERROR:
            raise CalibrationError(
                f'쏠림이 {error:+.3f} rad로 너무 큽니다. 입력값과 서보암을 확인하세요')

    # 원마다 (게인 항목, 그때의 servo, 실제 조향각)
    points = []
    for command, diameter in circles:
        left = command > 0.0
        curvature = math.copysign(2.0 / diameter, command)
        understeer = car['understeer_gradient_left' if left else 'understeer_gradient_right']
        actual = (math.atan(car['wheelbase'] * curvature)
                  + understeer * car['speed'] ** 2 * curvature)
        key = GAIN_LEFT if left else GAIN_RIGHT
        servo = vesc[OFFSET] + vesc[key] * command
        if not vesc['servo_min'] <= servo <= vesc['servo_max']:
            raise CalibrationError(f'{command:+.2f} rad는 servo 한계에 걸리는 각입니다')
        points.append((key, servo, actual))

    # offset은 쏠린 쪽 게인으로, 게인은 offset을 기준으로 구한다. 둘 다 쟀으면 서로 맞을 때까지 반복한다.
    offset = vesc[OFFSET]
    for _ in range(20):
        if error is not None:
            side = GAIN_LEFT if error >= 0.0 else GAIN_RIGHT
            offset = new[OFFSET] = vesc[OFFSET] - new.get(side, vesc[side]) * error
        for key in {k for k, _, _ in points}:
            mine = [(servo, actual) for k, servo, actual in points if k == key]
            new[key] = (sum((servo - offset) * actual for servo, actual in mine)
                        / sum(actual ** 2 for _, actual in mine))
    return new


def check(vesc, new):
    merged = {**vesc, **new}
    if not vesc['servo_min'] < merged[OFFSET] < vesc['servo_max']:
        raise CalibrationError(
            f'새 offset {merged[OFFSET]:.4f}가 servo 범위 밖입니다. 서보암을 다시 끼우세요')
    for key in (GAIN_LEFT, GAIN_RIGHT, ERPM):
        if abs(merged[key] / vesc[key] - 1.0) > MAX_GAIN_CHANGE:
            raise CalibrationError(
                f'{key}가 {vesc[key]}에서 {merged[key]:.4f}로 너무 크게 바뀝니다. 입력값을 확인하세요')


def max_angle(vesc, side):
    """servo가 한계에 닿는 조향각의 크기 [rad]. side: 좌 +1, 우 -1."""
    gain = vesc[GAIN_LEFT] if side > 0 else vesc[GAIN_RIGHT]
    bound = vesc['servo_min'] if gain * side < 0 else vesc['servo_max']
    return side * (bound - vesc[OFFSET]) / gain


def format_result(vesc, new, shared_gain):
    lines = []
    shown = dict(new)
    if shared_gain:   # 순정 파일은 좌우 공용 게인 하나만 쓴다
        sides = [shown.pop(k) for k in (GAIN_LEFT, GAIN_RIGHT) if k in shown]
        if sides:
            shown[GAIN] = sum(sides) / len(sides)
            if len(sides) == 1:
                lines.append('# 한쪽만 잰 값이다. 반대쪽도 재면 좌우 평균을 보여 준다')
    for key, value in shown.items():
        digits = 1 if key == ERPM else 4
        old = vesc[GAIN_LEFT] if key == GAIN else vesc[key]
        lines.append(f'{key}: {value:.{digits}f}  # 기존 {old:.{digits}f}')
    if new.keys() - {ERPM}:
        merged = {**vesc, **new}
        lines.append(f'# 이 값에서 낼 수 있는 최대 조향각: 좌 {math.degrees(max_angle(merged, 1)):.1f}도 / '
                     f'우 {math.degrees(max_angle(merged, -1)):.1f}도')
    return '\n'.join(lines)


def ask(prompt, parse):
    while True:
        try:
            return parse(input(prompt).strip())
        except ValueError:
            print('  다시 입력하세요.')


def die_with_parent(sig):
    """부모가 어떻게 죽든 이 프로세스가 sig를 받게 한다(Linux prctl PR_SET_PDEATHSIG).

    노드만 남으면 RB를 누를 때 차가 혼자 출발한다.
    """
    ctypes.CDLL(None).prctl(1, int(sig))


def stop_process(process):
    """Ctrl-C로 이미 끝나는 중이면 기다리고, 끝나지 않으면 강제로 끝낸다."""
    for stop in (lambda: None, process.terminate, process.kill):
        stop()
        try:
            process.wait(3)
            return
        except subprocess.TimeoutExpired:
            pass


def drive(params_file, vesc, mode, name, value):
    """노드로 한 번 달린다. 휠 거리 [m]를 돌려주고, 끝까지 못 달렸으면 None."""
    values = {**vesc, 'mode': mode, name: float(value)}
    command = [
        os.path.join(get_package_prefix('drive_calibration'), 'lib', 'drive_calibration',
                     'drive_calibration_node'),
        '--ros-args', '-r', '__node:=drive_calibration_node', '--params-file', params_file]
    for key, v in values.items():   # 노드 이름을 붙여야 params-file의 값을 덮어쓴다
        command += ['-p', f'drive_calibration_node:{key}:={v}']
    distance = None
    process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT, text=True,
                               preexec_fn=lambda: die_with_parent(signal.SIGINT))
    try:
        for line in process.stdout:
            print(' ', re.sub(r'^\[(\w+)\] \[[\d.]+\] \[\w+\]: ', '', line.rstrip()))
            match = re.search(r'휠 거리: ([-\d.]+) m', line)
            if match:
                distance = float(match.group(1))
    except KeyboardInterrupt:
        distance = None   # 노드도 같은 Ctrl-C를 받아 정지 명령을 내고 끝난다
    finally:
        stop_process(process)
    return distance


def ask_straight(vesc, params_file):
    target = ask('앞으로 몇 m 갈까요? (5 이상 권장): ', positive)
    print(f'앞쪽 {target + 1.5:.1f} m 이상을 비우고 출발선에 뒤 차축을 맞추세요.')
    print(HOLD)
    odom = drive(params_file, vesc, 'tape_straight', 'target_distance', target)
    if odom is None:
        return None
    actual = ask('줄자로 잰 직진 거리 [m]: ', positive)
    side = ask('옆으로 쏠린 거리 [m] (왼쪽 L0.12, 오른쪽 R0.12, 없음 0, 안 쟀으면 Enter): ',
               lambda t: None if not t else 0.0 if float(t.lstrip('LRlr')) == 0.0 else signed(t))
    # 휘어서 갔으면 바퀴가 지나간 길은 직진 거리보다 길다.
    half = math.atan2(abs(side or 0.0), actual)
    path = math.hypot(actual, side or 0.0) * (half / math.sin(half) if half > 0.0 else 1.0)
    return [(odom, path)], [] if side is None else [(actual, side)], []


def ask_steering(vesc, params_file, wheelbase):
    side = ask('어느 쪽으로 돌까요? (L 왼쪽 / R 오른쪽): ', lambda t: signed(t + '1'))
    limit = math.degrees(max_angle(vesc, side))

    def parse(text):
        value = positive(text)
        if value > limit:
            print(f'  서보 한계 때문에 {limit:.1f}도까지만 됩니다.')
            raise ValueError(text)
        return value
    angle = side * math.radians(ask(f'바퀴를 몇 도 꺾을까요? (최대 {limit:.1f}): ', parse))
    print(f'예상 지름은 약 {2 * wheelbase / math.tan(abs(angle)):.1f} m입니다. '
          '공간을 비우세요.')
    print(HOLD)
    if drive(params_file, vesc, 'tape_steering', 'target_angle', angle) is None:
        return None
    diameter = ask('줄자로 잰 원의 지름 [m] (안쪽·바깥쪽 뒷바퀴 자국 지름의 평균): ', positive)
    return [], [], [(angle, diameter)]


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--vesc-config', default='', help='vesc.yaml 경로 (기본: f1tenth_stack)')
    parser.add_argument('--params-file', default='', help='drive_calibration.yaml 경로')
    args = parser.parse_args(argv)
    params_file = args.params_file or os.path.join(
        get_package_share_directory('drive_calibration'), 'config', 'drive_calibration.yaml')

    die_with_parent(signal.SIGTERM)
    measured, last_vesc = ([], [], []), None
    try:
        path = find_vesc_yaml(args.vesc_config)
        print(f'현재 값을 읽은 파일: {path}')
        with open(params_file, encoding='utf-8') as f:
            car = yaml.safe_load(f)['drive_calibration_node']['ros__parameters']
        while True:
            choice = input('\n1) 직진  2) 조향  q) 종료 : ').strip().lower()
            if choice == 'q':
                return 0
            if choice not in ('1', '2'):
                continue
            vesc = read_vesc(path)
            if last_vesc is not None and vesc != last_vesc:
                print('vesc.yaml이 바뀌어 앞서 잰 값은 버립니다. 차량 bringup을 다시 켰는지 확인하세요.')
                measured = ([], [], [])
            last_vesc = vesc
            new_values = (ask_straight(vesc, params_file) if choice == '1'
                          else ask_steering(vesc, params_file, car['wheelbase']))
            if new_values is None:
                print('끝까지 달리지 못해 이번 측정은 버립니다.')
                continue
            combined = tuple(old + new for old, new in zip(measured, new_values))
            try:
                new = compute(vesc, car, *combined)
                check(vesc, new)
            except CalibrationError as e:
                print(f'이번 측정은 버립니다: {e}')
                continue
            measured = combined
            with open(path, encoding='utf-8') as f:
                shared = read_value(f.read(), GAIN_LEFT) is None
            print(f'\n── vesc.yaml에 직접 넣을 값 (직진 {len(measured[0])}회, 조향 {len(measured[2])}회) ──')
            print(format_result(vesc, new, shared))
    except (CalibrationError, OSError) as e:
        print(f'오류: {e}', file=sys.stderr)
        return 1
    except (KeyboardInterrupt, EOFError):
        print('\n종료합니다.')
        return 0


if __name__ == '__main__':
    sys.exit(main())
