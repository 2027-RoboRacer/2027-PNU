# drive_calibration 사용법

차를 직접 짧게 주행시켜 직진 중립, 속도 게인, 좌우 조향 게인을 구하고, `vesc.yaml`에 넣을 새 값을
알려 준다. 현재 값은 젯슨 `vesc.yaml`에서 읽기만 한다. **`vesc.yaml`은 사람이 직접 고친다.**

| 방법 | 기준 | 쓰는 때 |
|---|---|---|
| `calibrate.py` (3번) | 줄자 | 기본. 거리나 각도를 골라 한 번씩 달리고 잰 값을 입력한다 |
| `drive_calibration.launch.py` (4번) | 자이로, 위치추정(MCL) | 줄자 없이 여러 번 자동으로 잴 때 |

## 1. 준비

1. 서보암과 타이로드가 풀리지 않았는지, 바퀴가 눈으로 보기에 곧은지 확인한다. 크게 틀어졌으면
   offset이 아니라 서보암 위치부터 고친다. offset을 옮긴 만큼 한쪽 최대 조향각이 줄어든다.
2. 처음에는 바퀴를 띄우고 RB를 누르면 돌고 떼면 멈추는지 확인한다. RB를 떼면 mux가 명령을 끊을 뿐
   정지 명령을 보내지 않으므로, VESC 타임아웃까지 더 굴러갈 수 있다. 얼마나 더 도는지 꼭 본다. 급하면
   스틱을 놓은 채 LB를 눌러 수동 정지(속도 0) 명령을 보낸다. 이것도 바퀴를 띄우고 먼저 확인한다.
3. 공간을 비운다. 직진은 `입력한 거리 + 1.5 m` 이상, 조향은 `원의 지름 + 2.5 m` 정도의 정사각형이다.

   | 조향각 | 8.6도 | 11.5도 | 15도 | 20도 |
   |---|---|---|---|---|
   | 원의 지름 | 약 4.4 m | 약 3.3 m | 약 2.5 m | 약 1.8 m |

## 2. 빌드와 bringup

```bash
cd ~/2027-PNU
source /opt/ros/humble/setup.bash
source ~/f1tenth_ws/install/setup.bash
colcon build --symlink-install --packages-select drive_calibration
source install/setup.bash
```

젯슨은 bash 기준이다. zsh면 `setup.zsh`를 쓴다. 터미널 1에서 평소처럼 차량을 켠다. **`f1tenth_control`은 끈다.** `/drive` 발행자가
둘이면 출발하지 않는다.

```bash
ros2 launch f1tenth_stack bringup_launch.py
```

조이스틱과 mux 설정은 그대로 쓴다. 순정 설정은 RB를 누르는 동안만 `/drive`를 통과시키며
(`/autonomous_unlock`), 이 프로그램도 같은 신호를 보고 RB를 누르는 동안만 달린다.
`drive_mode_manager`의 `bringup_with_modes`로 켰으면 `/drive_mode`가 있으므로 RB 대신 X, A를 따른다.

## 3. 줄자로 캘리브레이션 (calibrate.py)

터미널 2에서 실행한다.

```bash
ros2 run drive_calibration calibrate.py
```

`현재 값을 읽은 파일:`이 bringup이 실제로 쓰는 파일인지 확인한다. 다르면 `--vesc-config <경로>`를 준다.

### 3-1. 직진

1. `1`을 고르고 갈 거리(m)를 입력한다. 가속과 정지를 포함한 총거리다. 5 m 이상을 권한다.
2. 출발선에 뒤 차축을 맞추고 차를 기준선과 나란히 세운다. 1도 틀어지면 7 m에서 약 0.12 m가 어긋난다.
3. RB를 누르고 있는다. 2초 뒤 출발해 스스로 멈춘다. 줄자 값을 물을 때까지 계속 누른다. 중간에 떼면 멈추고
   그 측정은 버리므로, 출발선에 다시 세우고 RB를 누른다.
4. 줄자로 잰 직진 거리를 입력한다.
5. 옆으로 쏠린 거리를 입력한다. 왼쪽 0.12 m면 `L0.12`, 오른쪽이면 `R0.12`, 쏠리지 않았으면 `0`이다.
   재지 않았으면 Enter를 누른다. 이때는 속도 게인만 나오고 offset은 나오지 않는다.

### 3-2. 조향

1. `2`를 고르고 방향(`L`/`R`)과 바퀴를 꺾을 각도(도)를 입력한다.
2. RB를 누르고 있으면 한 바퀴를 넘게 돌고 멈춘다. 도는 양은 설정 파일의 `circle_turns`다.
3. 원의 지름을 입력한다. 뒤 차축 중앙 기준이므로 안쪽과 바깥쪽 뒷바퀴 자국 지름의 평균을 쓴다.

왼쪽과 오른쪽을 모두 잰다.

### 3-3. 결과

달릴 때마다 지금까지 잰 값을 평균해 보여 준다. 여러 번 잴수록 정확하다.

```yaml
speed_to_erpm_gain: 4553.2  # 기존 4420.0
steering_angle_to_servo_offset: 0.4915  # 기존 0.4900
```

입력 실수로 보이는 값(게인이 50% 넘게 바뀜, offset이 servo 범위 밖)은 버리고 다시 재게 한다.

## 4. 센서로 자동 측정 (launch)

```bash
ros2 launch drive_calibration drive_calibration.launch.py mode:=straight   # 직진 4회(왕복 2회)
ros2 launch drive_calibration drive_calibration.launch.py mode:=steering   # 0.15/0.25/0.35 rad 좌우 6회
```

1. `straight`에서 속도 게인도 구하려면 위치추정(MCL)을 켜고 초기 위치를 맞춘다. 없으면 offset만 나온다.
2. 한 번 달릴 때마다 RB를 뗐다가(0.5초 이상) 다시 누르고 있는다. 직진은 매번 차를 반대 방향으로 돌려 세운다.
3. 결과는 화면과 `~/.f1tenth/calibration/<모드>_<시각>.yaml`에 나온다.
4. `straight` 값을 적용한 뒤 `steering`을 한다. 이 방법의 조향 계산은 휠 속도와 offset이 맞다고 가정한다.
5. 다른 `vesc.yaml`을 읽게 하려면 `vesc_config:=<경로>`를 준다.

## 5. vesc.yaml 고치기

1. 원본을 복사해 둔다: `cp vesc.yaml vesc.yaml.bak`
2. 결과에서 `#`로 시작하지 않는 줄의 숫자를 `vesc.yaml`의 같은 이름에 옮겨 적는다. 좌우 공용
   `steering_angle_to_servo_gain` 하나만 있는 파일이면 `calibrate.py`는 그 이름으로 평균을 보여 준다.
3. `f1tenth_ws`를 `--symlink-install` 없이 빌드했으면 `src`의 파일을 고친 뒤 다시 빌드한다.
4. bringup을 다시 켜고 한 번 더 재서 새 값과 기존 값의 차이가 거의 없는지 확인한다.

값을 적용했으면 다음도 함께 처리한다.

- 출력된 최대 조향각이 `control_real.launch.py`의 `max_steering_left/right`,
  `local_planning.yaml`의 `control_max_steering_left/right_rad`보다 작으면 두 곳을 그 값 이하로 낮춘다.
  최대 조향각이 더 크게 나와도 기계 간섭 한계(약 0.41 rad)를 넘겨 올리지 않는다.
- offset이나 게인을 바꿨으면 학습된 트림을 지운다: `rm ~/.f1tenth/steering_trim.yaml`
- 제어기의 `steering_reach_ratio`는 현재 값 1.0(보상 없음)을 그대로 둔다. 조향 게인이 이미 도달각 손실을
  보상하므로, 1.0보다 낮추면 같은 손실을 두 번 보상해 과조향이 된다.
- `speed_to_erpm_gain`이 커지면 같은 명령에 실제로 더 빨라진다. `max_speed`를 낮춰 다시 확인한다.

## 6. 동작 원리

- 줄자 방식: 속도 게인은 `기존 × 휠 거리 / 실제 거리`, 쏠림의 곡률은 `2 × 옆 / (직진² + 옆²)`, 원의
  곡률은 `2 / 지름`이다. 곡률에서 조향각을 구하는 식부터는 센서 방식과 같다.
- 센서 방식: 정지 상태에서 자이로 평균을 영점으로 뺀 뒤, 측정 구간의 회전량과 휠 거리를 적분한다.
- 곡률 `κ = 회전량 / 거리`에서 실제 조향각 `atan(L·κ) + K_us·v²·κ`를 구한다. `control_map_node`와
  같은 모델이다. `K_us`(0.014 / 0.019)는 2026 차에서 잰 값이고 2027 차에서는 아직 재지 않았다. 1.0 m/s,
  0.35 rad에서 조향 게인을 약 4~6% 좌우하며, `speed`를 낮추면 속도의 제곱으로 줄어든다.
- offset은 조향 0에서 나온 실제 조향각만큼 옮기고, 게인은 좌우 각각 최소제곱으로 맞춘다.
- 거리 스케일은 같은 구간의 휠 거리와 위치추정 이동거리의 비율이다. 가속과 정지 구간은 제외한다.
- 요레이트는 `/odom`이 아닌 IMU 원본을 쓴다. `/odom`은 IMU가 끊기면 조향 명령으로 요레이트를
  합성하므로 잴 대상을 기준으로 쓰는 셈이 된다.
- IMU는 자이로 z축만 쓴다. 수평으로 틀어져 달린 것(정면을 안 보는 것)은 결과에 영향이 없다. 앞뒤나
  옆으로 기울어졌으면 요레이트가 `cos(기울기)`배로 작게 나온다(5도에 0.4%, 10도에 1.5%).

## 7. 토픽

| 방향 | 토픽 | 메시지 | 용도 |
|---|---|---|---|
| 발행 | `/drive` | `ackermann_msgs/AckermannDriveStamped` | 시험 주행 명령(자율 체결 중에만) |
| 구독 | `/odom` | `nav_msgs/Odometry` | 휠 속도 |
| 구독 | `/sensors/imu/raw` | `sensor_msgs/Imu` | 요레이트(deg/s) |
| 구독 | `/pf/pose/odom` | `nav_msgs/Odometry` | 거리 기준(선택) |
| 구독 | `/scan` | `sensor_msgs/LaserScan` | 전방 장애물 정지 |
| 구독 | `/autonomous_unlock` | `std_msgs/Bool` | RB를 누른 동안 `false`(순정 bringup) |
| 구독 | `/drive_mode` | `std_msgs/String` | 발행자가 있으면 RB 대신 이 모드를 따른다 |

## 8. 주요 파라미터

전체 목록과 설명은 `config/drive_calibration.yaml`에 있다. 다른 파일을 쓰려면
`params_file:=<경로>`를 준다.

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| `speed` | 1.0 | 측정 속도 [m/s], 최대 2.0 |
| `straight_distance` / `straight_runs` | 5.0 / 4 | 자동 측정의 구간 길이 [m]와 횟수 |
| `steering_angles` | 0.15, 0.25, 0.35 | 조향 측정각 [rad] |
| `circle_turns` | 1.0 | 원을 도는 바퀴 수 |
| `target_distance` / `target_angle` | 5.0 / 0.25 | `calibrate.py`가 입력값으로 덮어쓴다 |
| `imu_angular_scale` | 0.01745 | IMU가 rad/s로 나오면 1.0 |
| `odom_speed_sign` | 1.0 | 바퀴가 앞으로 도는데 `/odom` 속도가 음수인 차만 -1.0. 2027 차는 `vesc_to_odom`을 고쳐 1.0이 맞다. 바퀴가 뒤로 돌면 이 값이 아니라 모터 방향을 고친다 |
| `launch_timeout` | 2.0 | 휠 속도가 오르지 않을 때 멈추기까지의 시간 [s] |
| `obstacle_stop_distance` | 1.0 | 전방 정지 거리 [m]. 전방 ±20°만 본다 |

## 9. 멈추거나 출발하지 않을 때

| 메시지 | 조치 |
|---|---|
| `/drive에 다른 발행자가 있습니다` | `f1tenth_control`을 끈다 |
| `RB를 1초쯤 완전히 뗐다가…` | 켤 때 이미 눌려 있었거나 너무 짧게 뗐다. 완전히 뗀 뒤 다시 누른다 |
| Ctrl-C에 `^C`도 안 찍힘 | 터미널이나 SSH가 멈춘 것이다. **RB를 누르지 말고** 다른 터미널에서 `pkill -INT -f drive_calibration_node`로 끈다 |
| 아무 반응이 없음 | RB를 누른 채 `ros2 topic hz /autonomous_unlock`이 약 20 Hz인지 확인한다 |
| `IMU` / `odom` / `scan이 끊겼습니다` | `ros2 topic hz`로 해당 토픽을 확인한다 |
| `전방 장애물이 가깝습니다` | 공간을 더 확보한다 |
| `휠 속도가 음수입니다` | 바퀴가 도는 방향을 보고 `odom_speed_sign`(앞) 또는 모터 방향(뒤)을 확인한다 |
| `휠 속도가 오르지 않습니다` | 바퀴가 도는지, `/odom` 속도가 바뀌는지 확인한다 |
| `목표 속도에 도달하지 못했습니다` | 모터 출발 상태와 배터리를 확인한다 |
| `명령 … rad에 실제 … rad로 계산됐습니다` | `imu_angular_scale`의 단위와 부호, 서보암을 확인한다 |

어떤 이유로든 멈춘 측정은 버려지고, RB를 뗐다가 다시 누르면 같은 측정부터 이어서 한다.

## 10. 시험

```bash
colcon test --packages-select drive_calibration && colcon test-result --verbose
```

`test_virtual_car.py`는 참값을 아는 가상 차량으로 실제 노드를 끝까지 돌려, 추천값이 참값으로
돌아오는지와 안전 정지를 확인한다.
