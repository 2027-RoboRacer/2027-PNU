"""참값을 아는 가상 차량을 노드에 물려, 추천값이 참값으로 돌아오는지와 안전 정지를 확인한다."""
import math
import os
from pathlib import Path
import random
import re
import signal
import subprocess
import sys
import time

from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, String

L = 0.33
K_US = {1: 0.014, -1: 0.019}
CONFIG = {'offset': 0.49, 1: -0.5785, -1: -0.4702}
DT = 0.02


class VirtualCar:
    """f1tenth_stack + 차량. servo 변환은 CONFIG로, 실제 바퀴는 true_map으로 움직인다.

    stock이면 순정 bringup처럼 RB(engaged)를 누른 동안만 잠금 해제를 보내고, 아니면 /drive_mode를 보낸다.
    """

    def __init__(self, true_map=None, distance_ratio=1.0, engaged=False, stock=True, odom_sign=1.0):
        self.true_map = true_map or CONFIG
        self.odom_sign = odom_sign    # 0이면 속도 피드백이 죽은 차
        self.distance_ratio = distance_ratio  # 휠 odom / 실제 거리
        self.rng = random.Random(1)
        self.x = self.y = self.yaw = self.v = 0.0
        self.max_v = 0.0
        self.cmd = (0.0, 0.0)
        self.engaged = engaged
        self.front = 20.0
        self.tick = 0
        self.node = rclpy.create_node('virtual_car')
        qos = qos_profile_sensor_data
        self.odom = self.node.create_publisher(Odometry, '/odom', qos)
        self.pose = self.node.create_publisher(Odometry, '/pf/pose/odom', qos)
        self.imu = self.node.create_publisher(Imu, '/sensors/imu/raw', qos)
        self.scan = self.node.create_publisher(LaserScan, '/scan', qos)
        self.deadman = self.node.create_publisher(Bool, '/autonomous_unlock', 10)
        self.mode = None if stock else self.node.create_publisher(String, '/drive_mode', 10)
        self.node.create_subscription(AckermannDriveStamped, '/drive', self.on_drive, 10)
        self.node.create_timer(DT, self.step)

    def on_drive(self, msg):
        self.cmd = (msg.drive.speed, msg.drive.steering_angle)

    def curvature(self, v):
        side = 1 if self.cmd[1] >= 0 else -1
        servo = min(0.66, max(0.23, CONFIG['offset'] + CONFIG[side] * self.cmd[1]))
        true_side = 1 if servo <= self.true_map['offset'] else -1
        delta = (servo - self.true_map['offset']) / self.true_map[true_side]
        kappa = 0.0
        for _ in range(20):
            kappa = math.tan(delta - K_US[true_side] * v * v * kappa) / L
        return kappa

    def step(self):
        target = self.cmd[0] if self.engaged else 0.0
        self.v += max(-4.0 * DT, min(4.0 * DT, target - self.v))
        self.max_v = max(self.max_v, self.v)
        v_true = self.v / self.distance_ratio
        rate = self.curvature(v_true) * v_true
        self.yaw += rate * DT
        self.x += v_true * math.cos(self.yaw) * DT
        self.y += v_true * math.sin(self.yaw) * DT

        odom = Odometry()
        odom.twist.twist.linear.x = self.odom_sign * self.v
        self.odom.publish(odom)
        pose = Odometry()
        pose.pose.pose.position.x = self.x + self.rng.gauss(0, 0.005)
        pose.pose.pose.position.y = self.y + self.rng.gauss(0, 0.005)
        self.pose.publish(pose)
        imu = Imu()
        imu.angular_velocity.z = math.degrees(rate) + 0.5 + self.rng.gauss(0, 0.058)
        self.imu.publish(imu)
        scan = LaserScan(angle_min=-1.0, angle_max=1.0, angle_increment=0.1, range_min=0.02,
                         range_max=30.0, ranges=[self.front] * 21)
        self.scan.publish(scan)
        self.tick += 1
        if self.mode:
            self.mode.publish(String(data='autonomous' if self.engaged else 'manual'))
        elif self.engaged and self.tick % 3 == 0:
            self.deadman.publish(Bool(data=False))

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def spin_until(self, condition, timeout):
        end = time.monotonic() + timeout
        while not condition() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)
        return condition()

    def one_run(self):
        """해제 -> 체결 -> 출발 -> 정지까지."""
        self.engaged = False
        self.spin(0.8)
        self.engaged = True
        assert self.spin_until(lambda: self.v > 0.95, 10), '출발하지 않음'
        assert self.spin_until(lambda: self.v < 0.01, 30), '정지하지 않음'


@pytest.fixture
def session(tmp_path):
    os.environ['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 100)
    rclpy.init()
    started = []

    def start(mode, extra=None, **car_args):
        params = {
            'mode': mode, 'speed': 2.0, 'straight_distance': 4.0, 'straight_runs': 2,
            'steering_angles': '[0.15, 0.35]', 'circle_turns': 0.5, 'still_time': 0.6,
            'settle_time': 0.4, 'result_directory': tmp_path,
            'steering_angle_to_servo_offset': CONFIG['offset'],
            'steering_angle_to_servo_gain_left': CONFIG[1],
            'steering_angle_to_servo_gain_right': CONFIG[-1],
            'servo_min': 0.23, 'servo_max': 0.66, 'speed_to_erpm_gain': 4420.0,
            **(extra or {}),
        }
        args = [os.environ['NODE_BINARY'], '--ros-args']
        for key, value in params.items():
            args += ['-p', f'{key}:={value}']
        car = VirtualCar(**car_args)
        started.append((subprocess.Popen(args), car))
        assert car.spin_until(lambda: car.node.count_publishers('/drive') == 1, 10)
        car.spin(1.0)
        return car

    yield start
    for process, car in started:
        process.terminate()
        process.wait(10)
        car.node.destroy_node()
    rclpy.shutdown()


def result(tmp_path, key):
    files = list(tmp_path.glob('*.yaml'))
    assert len(files) == 1
    return float(re.search(rf'^{key}: (\S+)', files[0].read_text(), re.M).group(1))


def test_straight_recovers_offset_and_distance_scale(session, tmp_path):
    true_map = {**CONFIG, 'offset': 0.505}
    car = session('straight', true_map=true_map, distance_ratio=1.03)
    car.one_run()
    car.one_run()
    assert result(tmp_path, 'steering_angle_to_servo_offset') == pytest.approx(0.505, abs=0.001)
    assert result(tmp_path, 'speed_to_erpm_gain') == pytest.approx(4420 * 1.03, rel=0.01)


def test_reversed_odom_with_sign_parameter(session, tmp_path):
    car = session('straight', extra={'odom_speed_sign': -1.0}, odom_sign=-1.0,
                  true_map={**CONFIG, 'offset': 0.505}, distance_ratio=1.03)
    car.one_run()
    car.one_run()
    assert result(tmp_path, 'steering_angle_to_servo_offset') == pytest.approx(0.505, abs=0.001)
    assert result(tmp_path, 'speed_to_erpm_gain') == pytest.approx(4420 * 1.03, rel=0.01)


@pytest.mark.parametrize('odom_sign, limit', [(-1.0, 0.6), (0.0, 2.5)])
def test_stops_soon_without_forward_speed_feedback(session, odom_sign, limit):
    """속도가 음수이거나 0으로 읽히면 목표 거리와 상관없이 곧 멈춘다."""
    car = session('tape_straight', extra={'target_distance': 5.0, 'speed': 1.0},
                  odom_sign=odom_sign)
    car.engaged = True
    assert car.spin_until(lambda: car.v > 0.4, 10)
    assert car.spin_until(lambda: car.v < 0.01, 5)
    assert 0.0 < car.x < limit


def test_steering_recovers_left_and_right_gains(session, tmp_path):
    car = session('steering', true_map={**CONFIG, 1: -0.68, -1: -0.43})
    for _ in range(4):
        car.one_run()
    assert result(tmp_path, 'steering_angle_to_servo_gain_left') == pytest.approx(-0.68, rel=0.015)
    assert result(tmp_path, 'steering_angle_to_servo_gain_right') == pytest.approx(-0.43, rel=0.015)


def test_stops_for_obstacle_and_needs_reengage(session, tmp_path):
    car = session('straight')
    car.spin(0.3)
    car.engaged = True
    assert car.spin_until(lambda: car.v > 1.0, 10)
    car.front = 0.5
    assert car.spin_until(lambda: car.v < 0.01, 2)
    car.front = 20.0
    car.max_v = 0.0
    car.spin(2.0)
    assert car.max_v == 0.0
    assert not list(tmp_path.glob('*.yaml'))


@pytest.mark.parametrize('stock', [True, False])
def test_needs_release_if_already_engaged_at_startup(session, stock):
    car = session('straight', engaged=True, stock=stock)
    car.spin(2.5)
    assert car.max_v == 0.0
    car.engaged = False
    car.spin(0.8)
    car.engaged = True
    assert car.spin_until(lambda: car.v > 1.0, 10)


def test_release_stops_and_discards_the_run(session, tmp_path):
    car = session('straight')
    car.engaged = True
    assert car.spin_until(lambda: car.v > 1.0, 10)
    car.engaged = False
    assert car.spin_until(lambda: car.v < 0.01 and car.cmd[0] == 0.0, 2)
    assert not list(tmp_path.glob('*.yaml'))


def test_drive_mode_overrides_rb(session):
    """bringup_with_modes: /drive_mode가 있으면 RB로는 출발하지 않고 모드로 출발한다."""
    car = session('straight', stock=False)
    for _ in range(50):
        car.deadman.publish(Bool(data=False))
        car.spin(0.05)
    assert car.cmd[0] == 0.0
    car.engaged = True
    assert car.spin_until(lambda: car.v > 1.0, 10)


def test_does_not_move_with_another_drive_publisher(session):
    car = session('straight')
    car.node.create_publisher(AckermannDriveStamped, '/drive', 10)
    car.spin(0.5)
    car.engaged = True
    car.spin(2.5)
    assert car.max_v == 0.0


@pytest.mark.parametrize('sig', [signal.SIGKILL, signal.SIGHUP])
def test_node_stops_and_exits_when_front_end_dies(tmp_path, sig):
    """calibrate.py만 죽어도 노드가 정지 명령을 내고 끝난다. 남으면 RB로 차가 출발한다."""
    vesc = tmp_path / 'vesc.yaml'
    vesc.write_text('speed_to_erpm_gain: 4420.0\nsteering_angle_to_servo_offset: 0.49\n'
                    'steering_angle_to_servo_gain: -0.5785\nservo_min: 0.23\nservo_max: 0.66\n')
    os.environ['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 100)
    rclpy.init()
    car = VirtualCar(odom_sign=-1.0)
    process = subprocess.Popen(
        [sys.executable, str(Path(__file__).parents[1] / 'scripts' / 'calibrate.py'),
         '--vesc-config', str(vesc)], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, text=True)
    try:
        process.stdin.write('1\n20\n')
        process.stdin.flush()
        assert car.spin_until(lambda: car.node.count_publishers('/drive') == 1, 15)
        car.spin(1.0)
        car.engaged = True
        assert car.spin_until(lambda: car.v > 0.95, 10)
        process.send_signal(sig)
        process.wait(5)
        assert car.spin_until(lambda: car.cmd[0] == 0.0, 1)
        assert car.spin_until(lambda: car.node.count_publishers('/drive') == 0, 5)
    finally:
        process.kill()
        car.node.destroy_node()
        rclpy.shutdown()


def test_interactive_tape_calibration(tmp_path):
    """calibrate.py에 사람처럼 입력한다: 직진 -> 줄자 값 -> 좌 조향 -> 지름 -> 종료."""
    true_map = {**CONFIG, 'offset': 0.500, 1: -0.68}
    vesc = tmp_path / 'vesc.yaml'
    vesc.write_text('speed_to_erpm_gain: 4420.0\nsteering_angle_to_servo_offset: 0.49\n'
                    'steering_angle_to_servo_gain_left: -0.5785\n'
                    'steering_angle_to_servo_gain_right: -0.4702\n'
                    'servo_min: 0.23\nservo_max: 0.66\n')
    before = vesc.read_text()
    os.environ['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 100)
    rclpy.init()
    # 기본 설정 파일(odom_speed_sign: -1.0)을 그대로 쓰므로 실차처럼 속도가 음수로 나온다.
    car = VirtualCar(true_map=true_map, distance_ratio=1.03, odom_sign=-1.0)
    log = open(tmp_path / 'log', 'w+')
    process = subprocess.Popen(
        [sys.executable, '-u', str(Path(__file__).parents[1] / 'scripts' / 'calibrate.py'),
         '--vesc-config', str(vesc)], stdin=subprocess.PIPE, stdout=log, stderr=log, text=True)

    def type_line(text):
        process.stdin.write(text + '\n')
        process.stdin.flush()

    def shown(text):
        return text in Path(log.name).read_text()

    try:
        type_line('1')
        type_line('5')
        assert car.spin_until(lambda: car.node.count_publishers('/drive') == 1, 15)
        car.spin(0.8)
        car.engaged = True
        assert car.spin_until(lambda: car.v > 0.95, 10)
        assert car.spin_until(lambda: car.cmd[0] == 0.0, 30)
        car.spin(0.1)
        car.engaged = False    # 멈추는 중에 RB를 놓아도 결과가 나와야 한다
        assert car.spin_until(lambda: shown('줄자로 잰 직진 거리'), 10), Path(log.name).read_text()
        assert math.hypot(car.x, car.y) == pytest.approx(5.0 / 1.03, abs=0.25)
        type_line(f'{car.x:.3f}')
        type_line(f'L{car.y:.3f}')

        car.engaged = False
        type_line('2')
        type_line('L')
        type_line('99')    # 한계를 넘는 각은 다시 묻는다
        type_line('20')
        assert car.spin_until(lambda: car.node.count_publishers('/drive') == 1, 15)
        car.spin(0.5)
        car.one_run()
        assert car.spin_until(lambda: shown('줄자로 잰 원의 지름'), 10)
        car.cmd = (1.0, math.radians(20))
        type_line(f'{2.0 / car.curvature(1.0 / 1.03):.3f}')
        type_line('q')
        assert process.wait(10) == 0
        text = Path(log.name).read_text()
        print(text)
        final = text[text.rindex('── vesc.yaml'):]

        def value(key):
            return float(re.search(rf'^{key}: (\S+)', final, re.M).group(1))
        assert value('speed_to_erpm_gain') == pytest.approx(4420 * 1.03, rel=0.005)
        assert value('steering_angle_to_servo_offset') == pytest.approx(0.500, abs=0.001)
        assert value('steering_angle_to_servo_gain_left') == pytest.approx(-0.68, rel=0.015)
        assert vesc.read_text() == before
    finally:
        process.kill()
        log.close()
        car.node.destroy_node()
        rclpy.shutdown()
