#!/usr/bin/env python3
"""줄자로 잰 값으로 vesc.yaml에 넣을 새 값을 계산해 보여 준다. 파일은 읽기만 하고 고치지 않는다.

  --distance ODOM:실측       출발~정지 거리 [m].          예) --distance 7.52:7.30
  --drift 전진:L|R옆         조향 0으로 갔을 때 쏠린 거리. 예) --drift 7.30:L0.21
  --circle L|R각도:지름      뒤 차축 중앙이 그린 원 [m].   예) --circle L0.25:2.61

각 옵션은 여러 번 써도 되고, 여러 번 잰 값은 함께 평균한다.
"""
import argparse
import math
import os
import re
import sys

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
import yaml

OFFSET = 'steering_angle_to_servo_offset'
GAIN = 'steering_angle_to_servo_gain'
GAIN_LEFT = GAIN + '_left'
GAIN_RIGHT = GAIN + '_right'
ERPM = 'speed_to_erpm_gain'
MAX_STRAIGHT_ERROR = 0.15   # [rad] 넘으면 오타나 서보암 문제로 본다
MAX_GAIN_CHANGE = 0.5       # 게인 변화율 한계. 넘으면 오타로 본다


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
                'f1tenth_stack을 찾지 못했습니다. ~/f1tenth_ws/install/setup.zsh를 source하거나 '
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


def pair(first, second):
    def parse(text):
        a, b = text.split(':')
        return first(a), second(b)
    return parse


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
    return merged


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--vesc-config', default='', help='vesc.yaml 경로 (기본: f1tenth_stack)')
    parser.add_argument('--params-file', default='', help='drive_calibration.yaml 경로')
    parser.add_argument('--distance', action='append', default=[], type=pair(positive, positive))
    parser.add_argument('--drift', action='append', default=[], type=pair(positive, signed))
    parser.add_argument('--circle', action='append', default=[], type=pair(signed, positive))
    args = parser.parse_args(argv)
    if not (args.distance or args.drift or args.circle):
        parser.error('--distance, --drift, --circle 중 하나 이상을 주세요')

    try:
        path = find_vesc_yaml(args.vesc_config)
        vesc = read_vesc(path)
        params = args.params_file or os.path.join(
            get_package_share_directory('drive_calibration'), 'config', 'drive_calibration.yaml')
        with open(params, encoding='utf-8') as f:
            car = yaml.safe_load(f)['drive_calibration_node']['ros__parameters']
        new = compute(vesc, car, args.distance, args.drift, args.circle)
        merged = check(vesc, new)
    except (CalibrationError, OSError) as e:
        print(f'오류: {e}', file=sys.stderr)
        return 1

    print(f'현재 값을 읽은 파일: {path}')
    for key, value in new.items():
        digits = 1 if key == ERPM else 4
        print(f'{key}: {value:.{digits}f}  # 기존 {vesc[key]:.{digits}f}')
    if GAIN_LEFT in new and GAIN_RIGHT in new:
        print(f'# vesc.yaml에 공용 {GAIN} 하나만 있으면 평균: '
              f'{(new[GAIN_LEFT] + new[GAIN_RIGHT]) / 2.0:.4f}')
    if OFFSET in new or GAIN_LEFT in new or GAIN_RIGHT in new:
        limits = {}
        for name, key, sign in (('좌', GAIN_LEFT, 1), ('우', GAIN_RIGHT, -1)):
            bound = 'servo_min' if merged[key] * sign < 0 else 'servo_max'
            limits[name] = sign * (vesc[bound] - merged[OFFSET]) / merged[key]
        print(f'# 낼 수 있는 최대 조향각: 좌 {limits["좌"]:.3f} / 우 {limits["우"]:.3f} rad')
    return 0


if __name__ == '__main__':
    sys.exit(main())
