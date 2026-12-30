import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
import calibrate as uv  # noqa: E402

CAR = {'wheelbase': 0.33, 'speed': 1.0,
       'understeer_gradient_left': 0.014, 'understeer_gradient_right': 0.019}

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


def test_result_text_for_pair_and_shared_gain():
    vesc = {uv.OFFSET: 0.49, uv.GAIN_LEFT: -0.5, uv.GAIN_RIGHT: -0.5, uv.ERPM: 4420.0,
            'servo_min': 0.23, 'servo_max': 0.66}
    new = {uv.ERPM: 4500.04, uv.GAIN_LEFT: -0.6, uv.GAIN_RIGHT: -0.5}
    text = uv.format_result(vesc, new, shared_gain=False)
    assert f'{uv.ERPM}: 4500.0  # 기존 4420.0' in text
    assert f'{uv.GAIN_LEFT}: -0.6000  # 기존 -0.5000' in text
    text = uv.format_result(vesc, new, shared_gain=True)
    assert f'{uv.GAIN}: -0.5500  # 기존 -0.5000' in text
    assert uv.GAIN_LEFT not in text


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
    left, right = (7.0, uv.signed('L0.2')), (7.0, uv.signed('R0.2'))
    assert uv.compute(vesc, CAR, [], [left], [])[uv.OFFSET] > 0.49
    assert uv.compute(vesc, CAR, [], [right], [])[uv.OFFSET] < 0.49


@pytest.mark.parametrize('measured', [
    ([(7.5, 0.73)], [], []),    # 소수점 오타
    ([], [(1.0, 0.9)], []),
    ([], [], [(0.25, 26.1)]),
])
def test_implausible_input_is_rejected(tmp_path, measured):
    vesc = uv.read_vesc(write(tmp_path, PAIR))
    with pytest.raises(uv.CalibrationError):
        uv.check(vesc, uv.compute(vesc, CAR, *measured))
