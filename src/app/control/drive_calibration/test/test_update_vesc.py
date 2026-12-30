import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
import update_vesc as uv  # noqa: E402

CAR = {'wheelbase': 0.33, 'speed': 1.0,
       'understeer_gradient_left': 0.014, 'understeer_gradient_right': 0.019}
PARAMS = str(Path(__file__).parents[1] / 'config' / 'drive_calibration.yaml')

PAIR = """/**:
  ros__parameters:
    # speed_to_erpm_gain: 9999.0  옛 값
    speed_to_erpm_gain: 4420.0   # 타이어 교체 후
    speed_to_erpm_offset: 0.0
    steering_angle_to_servo_gain: -0.4463
    steering_angle_to_servo_gain_left: -0.5785
    steering_angle_to_servo_gain_right: -0.4702
    steering_angle_to_servo_offset: 0.49
    servo_min: 0.23
    servo_max: 0.66
"""
SINGLE = '\n'.join(line for line in PAIR.splitlines() if '_left' not in line and '_right' not in line)


def write(tmp_path, text):
    path = tmp_path / 'vesc.yaml'
    path.write_text(text)
    return path


def run(path, *args):
    return uv.main(['--vesc-config', str(path), '--params-file', PARAMS, '--yes', *args])


def test_reads_pair_and_single_gain(tmp_path):
    values = uv.read_vesc(write(tmp_path, PAIR))
    assert (values[uv.GAIN_LEFT], values[uv.GAIN_RIGHT], values[uv.ERPM]) == (-0.5785, -0.4702, 4420)
    values = uv.read_vesc(write(tmp_path, SINGLE))
    assert values[uv.GAIN_LEFT] == values[uv.GAIN_RIGHT] == -0.4463


def test_missing_or_conflicting_values_are_rejected(tmp_path):
    with pytest.raises(uv.CalibrationError):
        uv.read_vesc(write(tmp_path, PAIR.replace('    servo_min: 0.23\n', '')))
    with pytest.raises(uv.CalibrationError):
        uv.read_vesc(write(tmp_path, PAIR + '    servo_min: 0.15\n'))


def test_distance_changes_only_the_value(tmp_path):
    path = write(tmp_path, PAIR)
    assert run(path, '--distance', '7.50:7.30', '--distance', '7.50:7.30') == 0
    expected = f'{4420 * 7.5 / 7.3:.1f}'
    assert path.read_text() == PAIR.replace('gain: 4420.0', f'gain: {expected}')
    backup, = tmp_path.glob('vesc.yaml.bak.*')
    assert backup.read_text() == PAIR


def test_measurements_recover_true_map(tmp_path):
    """참 중립·게인이 다른 차를 줄자로 쟀을 때 참값이 나오는지."""
    true_offset, true_left, true_right = 0.503, -0.65, -0.44
    vesc = uv.read_vesc(write(tmp_path, PAIR))
    error = (0.49 - true_offset) / true_left
    kappa = math.tan(error) / 0.33
    theta = kappa * 7.0
    drift = (math.sin(theta) / kappa, (1 - math.cos(theta)) / kappa)

    circles = []
    for command in (0.15, 0.35, -0.15, -0.35):
        servo = 0.49 + (-0.5785 if command > 0 else -0.4702) * command
        delta = abs((servo - true_offset) / (true_left if command > 0 else true_right))
        k_us = 0.014 if command > 0 else 0.019
        curvature = 0.0
        for _ in range(50):
            curvature = math.tan(delta - k_us * curvature) / 0.33
        circles.append((command, 2.0 / curvature))
    new = uv.compute(vesc, CAR, [], [drift], circles)
    assert new[uv.OFFSET] == pytest.approx(true_offset, abs=1e-4)
    assert new[uv.GAIN_LEFT] == pytest.approx(true_left, rel=1e-3)
    assert new[uv.GAIN_RIGHT] == pytest.approx(true_right, rel=1e-3)


def test_drift_direction():
    vesc = {uv.OFFSET: 0.49, uv.GAIN_LEFT: -0.5, uv.GAIN_RIGHT: -0.5}
    left = uv.pair(uv.positive, uv.signed)('7.0:L0.2')
    right = uv.pair(uv.positive, uv.signed)('7.0:R0.2')
    assert uv.compute(vesc, CAR, [], [left], [])[uv.OFFSET] > 0.49
    assert uv.compute(vesc, CAR, [], [right], [])[uv.OFFSET] < 0.49


def test_single_gain_needs_both_sides(tmp_path):
    path = write(tmp_path, SINGLE)
    assert run(path, '--circle', 'L0.25:2.7') == 1
    assert path.read_text() == SINGLE
    assert run(path, '--circle', 'L0.25:2.7', '--circle', 'R0.25:2.7') == 0
    assert '_left' not in path.read_text()


@pytest.mark.parametrize('args', [
    ['--distance', '7.5:0.73'],    # 소수점 오타
    ['--drift', '1.0:L0.9'],
    ['--circle', 'L0.25:26.1'],
])
def test_implausible_input_changes_nothing(tmp_path, args):
    path = write(tmp_path, PAIR)
    assert run(path, *args) == 1
    assert path.read_text() == PAIR
    assert not list(tmp_path.glob('*.bak.*'))


def test_result_file_applies_once(tmp_path):
    path = write(tmp_path, PAIR)
    result = tmp_path / 'straight.yaml'
    result.write_text('# 설명\nsteering_angle_to_servo_offset: 0.5047  # 기존 0.4900\n'
                      'speed_to_erpm_gain: 4561.3  # 기존 4420.0\n')
    assert run(path, '--result', str(result)) == 0
    assert uv.read_vesc(path)[uv.OFFSET] == 0.5047
    assert run(path, '--result', str(result)) == 1


def test_answering_no_changes_nothing(tmp_path, monkeypatch):
    path = write(tmp_path, PAIR)
    monkeypatch.setattr('builtins.input', lambda _: '')
    assert uv.main(['--vesc-config', str(path), '--params-file', PARAMS,
                    '--distance', '7.5:7.3']) == 0
    assert path.read_text() == PAIR
