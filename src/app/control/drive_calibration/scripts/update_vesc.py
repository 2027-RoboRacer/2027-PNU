#!/usr/bin/env python3
"""직접 잰 값이나 측정 결과 파일로 새 값을 계산해 vesc.yaml을 고친다.

  --distance ODOM:실측       출발~정지 거리 [m].          예) --distance 7.52:7.30
  --drift 전진:L|R옆         조향 0으로 갔을 때 쏠린 거리. 예) --drift 7.30:L0.21
  --circle L|R각도:지름      뒤 차축 중앙이 그린 원 [m].   예) --circle L0.25:2.61
  --result 파일              drive_calibration_node 결과 파일

각 옵션은 여러 번 써도 되고, 여러 번 잰 값은 함께 평균한다. 바꾸기 전에 물어보고 백업을 남긴다.
"""
import argparse
from datetime import datetime
import math
import os
import re
import shutil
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


def read_result(path, vesc):
    """노드 결과 파일. 측정 뒤 vesc.yaml이 바뀌었으면 옛 결과이므로 거부한다."""
    new = {}
    with open(path, encoding='utf-8') as f:
        for m in re.finditer(r'^(\w+): (\S+)  # 기존 (\S+)$', f.read(), re.M):
            key, value, old = m.group(1), float(m.group(2)), float(m.group(3))
            # 파일에는 반올림된 값이 적힌다.
            if key not in vesc or abs(vesc[key] - old) > (0.1 if key == ERPM else 1e-4):
                raise CalibrationError(
                    f'측정 때의 {key}({old})가 지금 vesc.yaml({vesc.get(key)})과 다릅니다. '
                    '이미 적용했거나 오래된 결과입니다')
            new[key] = value
    if not new:
        raise CalibrationError(f'적용할 값이 없는 결과 파일입니다: {path}')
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


def edit_text(text, new):
    """값만 바꾸고 주석과 배치는 그대로 둔다. [(항목, 기존, 새 값)]도 함께 돌려준다."""
    new = dict(new)
    if read_value(text, GAIN_LEFT) is None and (GAIN_LEFT in new or GAIN_RIGHT in new):
        sides = [new.pop(k) for k in (GAIN_LEFT, GAIN_RIGHT) if k in new]
        if len(sides) < 2:
            raise CalibrationError(
                f'이 파일은 좌우 공용 {GAIN} 하나만 씁니다. 좌우 원을 모두 재서 함께 입력하세요')
        new[GAIN] = sum(sides) / 2.0
    changes = []
    for key, value in new.items():
        shown = f'{value:.1f}' if key == ERPM else f'{value:.4f}'
        changes.append((key, read_value(text, key), float(shown)))
        text = _pattern(key).sub(lambda m: m.group(1) + shown, text)
    yaml.safe_load(text)
    return text, changes


def write_with_backup(path, text):
    backup = f'{path}.bak.{datetime.now():%Y%m%d_%H%M%S_%f}'
    shutil.copy2(path, backup)
    temporary = path + '.tmp'
    shutil.copy2(path, temporary)
    with open(temporary, 'w', encoding='utf-8') as f:
        f.write(text)
    os.replace(temporary, path)
    return backup


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--vesc-config', default='', help='vesc.yaml 경로 (기본: f1tenth_stack)')
    parser.add_argument('--params-file', default='', help='drive_calibration.yaml 경로')
    parser.add_argument('--distance', action='append', default=[], type=pair(positive, positive))
    parser.add_argument('--drift', action='append', default=[], type=pair(positive, signed))
    parser.add_argument('--circle', action='append', default=[], type=pair(signed, positive))
    parser.add_argument('--result', default='')
    parser.add_argument('--yes', action='store_true', help='묻지 않고 적용')
    args = parser.parse_args(argv)
    measured = args.distance or args.drift or args.circle
    if bool(measured) == bool(args.result):
        parser.error('직접 잰 값(--distance/--drift/--circle)이나 --result 중 하나를 주세요')

    try:
        path = find_vesc_yaml(args.vesc_config)
        vesc = read_vesc(path)
        if args.result:
            new = read_result(os.path.expanduser(args.result), vesc)
        else:
            params = args.params_file or os.path.join(
                get_package_share_directory('drive_calibration'),
                'config', 'drive_calibration.yaml')
            with open(params, encoding='utf-8') as f:
                car = yaml.safe_load(f)['drive_calibration_node']['ros__parameters']
            new = compute(vesc, car, args.distance, args.drift, args.circle)
        merged = check(vesc, new)
        with open(path, encoding='utf-8') as f:
            text, changes = edit_text(f.read(), new)
    except (CalibrationError, OSError) as e:
        print(f'오류: {e}', file=sys.stderr)
        return 1

    print(f'파일: {path}')
    for key, old, value in changes:
        print(f'  {key}: {old} -> {value}')
    if OFFSET in new or GAIN_LEFT in new or GAIN_RIGHT in new:
        limits = {}
        for name, key, sign in (('좌', GAIN_LEFT, 1), ('우', GAIN_RIGHT, -1)):
            bound = 'servo_min' if merged[key] * sign < 0 else 'servo_max'
            limits[name] = sign * (vesc[bound] - merged[OFFSET]) / merged[key]
        print(f'  낼 수 있는 최대 조향각: 좌 {limits["좌"]:.3f} / 우 {limits["우"]:.3f} rad')
    if not args.yes and input('적용할까요? [y/N]: ').strip().lower() != 'y':
        print('바꾸지 않았습니다.')
        return 0

    print(f'백업: {write_with_backup(path, text)}')
    print('적용했습니다. 차량 bringup을 다시 켜야 반영됩니다.')
    if f'{os.sep}install{os.sep}' in path:
        print('주의: 설치 폴더의 사본을 고쳤습니다. f1tenth_ws를 다시 빌드하면 사라지니 '
              'src의 vesc.yaml도 같은 값으로 고치세요.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
