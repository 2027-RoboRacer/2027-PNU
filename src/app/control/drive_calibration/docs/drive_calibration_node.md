# drive_calibration_node 사용법

차를 직접 짧게 주행시켜 직진 중립, 거리 스케일, 좌우 조향 게인을 재는 노드다. 현재 값은 젯슨
`vesc.yaml`에서 직접 읽는다. 새 값은 `update_vesc.py`로 `vesc.yaml`에 적용한다. 노드가 센서로 잰
결과를 적용할 수도 있고, 줄자로 직접 잰 값을 넣어 계산할 수도 있다.

| 모드 | 주행 | 추천하는 값 |
|---|---|---|
| `straight` | 조향 0으로 5 m 직진 4회(왕복 2회) | `steering_angle_to_servo_offset`, `speed_to_erpm_gain` |
| `steering` | 0.15 / 0.25 / 0.35 rad로 좌우 원 주행 | `steering_angle_to_servo_gain_left`, `_right` |

**`straight`를 먼저 하고 값을 적용한 뒤 `steering`을 한다.** 조향 계산은 offset과 휠 속도가 맞다고
가정하므로 순서를 바꾸면 게인이 틀어진다.

## 1. 준비

1. 서보암과 타이로드가 풀리지 않았는지, 바퀴가 눈으로 보기에 곧은지 확인한다. 크게 틀어졌으면
   offset이 아니라 서보암 위치부터 고친다. offset을 옮긴 만큼 한쪽 최대 조향각이 줄어든다.
2. `source ~/f1tenth_ws/install/setup.zsh`를 한다. 그러면 `f1tenth_stack`의 `config/vesc.yaml`을 자동으로
   찾는다. 시작할 때 `기준값을 읽은 파일:`에 나오는 경로가 실제로 bringup이 쓰는 파일인지 확인한다.
   다른 파일이면 노드에는 `vesc_config:=<경로>`, 적용할 때는 `--vesc-config <경로>`를 준다.
3. 공간을 확보한다. `straight`는 앞으로 약 9 m, `steering`은 가장 큰 원의 지름이 약 4.4 m이므로
   여유를 포함해 약 7 m × 7 m가 필요하다. 좁으면 `steering_angles`에서 0.15를 빼거나 키운다.
4. E-stop을 바로 누를 수 있는 사람이 옆에 있어야 한다.

## 2. 빌드

```bash
cd ~/2027-PNU
source /opt/ros/humble/setup.zsh
colcon build --symlink-install --packages-select drive_calibration
source install/setup.zsh
```

## 3. 직진 측정

1. `ros2 launch drive_mode_manager bringup_with_modes.launch.py`로 차량과 조이스틱을 켠다(`f110` 대신).
   **`f1tenth_control`은 끈다.** `/drive` 발행자가 둘이면 출발하지 않는다.
2. 거리 스케일도 재려면 위치추정(MCL)을 켜고 초기 위치를 맞춘다. 없으면 offset만 나온다.
3. 수동(자율 해제) 상태에서 실행한다.

   ```bash
   ros2 launch drive_calibration drive_calibration.launch.py mode:=straight
   ```

4. 차를 세우고 X(수동), A(자율) 순서로 눌러 자율을 체결한다. B는 비상정지다. 2초 동안 자이로 영점을 잡은 뒤 출발해 스스로 멈춘다.
   **체결 한 번에 한 번만 달린다.**
5. 자율을 해제하고 차를 반대 방향으로 돌려 놓은 뒤 다시 체결한다. 화면의 안내대로 4회 반복한다.
6. 5번의 방법으로 값을 적용하고 bringup을 다시 켠다.
7. 한 번 더 재서 쏠림이 주행 간 편차 수준으로 줄었는지 확인한다.

## 4. 조향 측정

```bash
ros2 launch drive_calibration drive_calibration.launch.py mode:=steering
```

각도마다 좌, 우 순서로 한 바퀴씩 총 6회 달린다. 매번 자율을 해제했다가 다시 체결한다.
끝나면 5번의 방법으로 적용한다.

## 5. 결과 적용

결과는 `~/.f1tenth/calibration/<모드>_<시각>.yaml`에 저장된다. 아래는 가상 차량 시험 출력의 일부다.

```yaml
# 직진 쏠림: 좌 0.0254 rad (1.4531도), 주행 간 편차 0.0001 rad
steering_angle_to_servo_offset: 0.5047  # 기존 0.4900
# 이 값을 적용했을 때 낼 수 있는 최대 조향각: 좌 0.475 / 우 0.330 rad
speed_to_erpm_gain: 4561.3  # 기존 4420.0
```

### 5-1. 센서로 잰 결과를 적용

```bash
ros2 run drive_calibration update_vesc.py --result ~/.f1tenth/calibration/<결과 파일>.yaml
```

측정한 뒤에 `vesc.yaml`이 바뀌었으면 오래된 결과로 보고 거부한다. 같은 결과를 두 번 적용할 수 없다.

### 5-2. 직접 잰 값을 적용

뒤 차축 중앙을 기준으로 잰다. 주행은 위와 똑같이 하고, 센서 결과 대신 줄자로 잰 값을 넣는다.

| 재는 것 | 옵션 | 예시의 뜻 |
|---|---|---|
| 실제 이동거리 | `--distance 7.52:7.30` | 화면의 `출발부터 정지까지 휠 거리` 7.52 m, 줄자 7.30 m |
| 옆으로 쏠린 거리 | `--drift 7.30:L0.21` | 앞으로 7.30 m 가는 동안 왼쪽으로 0.21 m. 오른쪽은 `R0.21` |
| 원의 지름 | `--circle L0.25:2.61` | 좌 0.25 rad 원의 지름 2.61 m. 우회전은 `R0.25:2.61` |

```bash
# 직진 측정 뒤. 여러 번 잰 값은 옵션을 반복하면 평균한다
ros2 run drive_calibration update_vesc.py \
  --distance 7.52:7.30 --distance 7.49:7.28 --drift 7.30:L0.21 --drift 7.28:L0.19

# 적용하고 bringup을 다시 켠 뒤, 조향 측정
ros2 run drive_calibration update_vesc.py --circle L0.25:2.61 --circle R0.25:2.75
```

- 쏠림은 출발할 때 차가 기준선과 나란해야 맞다. 1도 틀어지면 7 m에서 약 0.12 m가 어긋난다.
- 원의 지름은 안쪽과 바깥쪽 뒷바퀴 자국 지름의 평균을 쓴다.
- 한 번에 넣는 값은 모두 같은 `vesc.yaml`로 달린 측정이어야 한다.

### 5-3. 공통 동작

- 기존 값과 새 값을 보여 주고 `y`를 입력해야 바꾼다. 원본은 옆에 `vesc.yaml.bak.<시각>`으로 남긴다.
- 해당 숫자만 바꾸고 주석과 다른 값은 그대로 둔다. 적용한 뒤 bringup을 다시 켜야 반영된다.
- 새 offset이 servo 범위를 벗어나거나 게인이 50% 넘게 바뀌면 입력 실수로 보고 바꾸지 않는다.
- `vesc.yaml`에 좌우 공용 `steering_angle_to_servo_gain` 하나만 있으면 좌우 평균을 쓴다.
- 되돌리려면 백업 파일을 `vesc.yaml`로 복사한다.

값을 적용했으면 다음도 함께 처리한다.

- 출력된 최대 조향각이 `control_real.launch.py`의 `max_steering_left/right`,
  `local_planning.yaml`의 `control_max_steering_left/right_rad`보다 작으면 두 곳을 그 값 이하로 낮춘다.
  최대 조향각이 더 크게 나와도 기계 간섭 한계(약 0.41 rad)를 넘겨 올리지 않는다.
- offset이나 게인을 바꿨으면 학습된 트림을 지운다: `rm ~/.f1tenth/steering_trim.yaml`
- 조향 게인을 바꿨으면 제어기의 `steering_reach_ratio`(현재 0.85)도 다시 본다. 둘 다 도달각 손실을
  보상하므로 같이 두면 과조향이 될 수 있다.
- `speed_to_erpm_gain`이 커지면 같은 명령에 실제로 더 빨라진다. `max_speed`를 낮춰 다시 확인한다.

## 6. 동작 원리

- 정지 상태에서 자이로 평균을 영점으로 뺀 뒤, 측정 구간의 회전량과 휠 거리를 적분한다.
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
| 구독 | `/drive_mode` | `std_msgs/String` | 자율 체결 상태 |

## 8. 주요 파라미터

전체 목록과 설명은 `config/drive_calibration.yaml`에 있다. 다른 파일을 쓰려면
`params_file:=<경로>`를 준다.

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| `speed` | 1.0 | 측정 속도 [m/s], 최대 2.0 |
| `straight_distance` / `straight_runs` | 5.0 / 4 | 직진 측정 거리 [m]와 횟수 |
| `steering_angles` | 0.15, 0.25, 0.35 | 조향 측정각 [rad] |
| `imu_angular_scale` | 0.01745 | IMU가 rad/s로 나오면 1.0 |
| `obstacle_stop_distance` | 1.0 | 전방 정지 거리 [m]. 전방 ±20°만 본다 |

## 9. 멈추거나 출발하지 않을 때

| 메시지 | 조치 |
|---|---|
| `/drive에 다른 발행자가 있습니다` | `f1tenth_control`을 끈다 |
| 아무 반응이 없음 | `/drive_mode`가 발행되는지 확인하고, 자율을 한 번 해제했다가 체결한다 |
| `IMU` / `odom` / `scan이 끊겼습니다` | `ros2 topic hz`로 해당 토픽을 확인한다 |
| `전방 장애물이 가깝습니다` | 공간을 더 확보한다 |
| `목표 속도에 도달하지 못했습니다` | 모터 출발 상태와 배터리를 확인한다 |
| `명령 … rad에 실제 … rad로 계산됐습니다` | `imu_angular_scale`의 단위와 부호, 서보암을 확인한다 |

어떤 이유로든 멈춘 측정은 버려지고, 다시 체결하면 같은 측정부터 이어서 한다.

## 10. 시험

```bash
colcon test --packages-select drive_calibration && colcon test-result --verbose
```

`test_virtual_car.py`는 참값을 아는 가상 차량으로 실제 노드를 끝까지 돌려, 추천값이 참값으로
돌아오는지와 안전 정지를 확인한다.
