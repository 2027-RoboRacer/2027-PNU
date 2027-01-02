# particle_filter 노드 문서

## 1. 목적

라이다 스캔과 점유격자 맵으로 차의 위치를 추정한다. 이 저장소의 유일한 위치추정 노드다.

## 2. 동작 원리

1. odom 메시지마다 차의 이동량을 다시 계산한다. 거리는 odom에서, 회전은 IMU 회전 속도를 적분해서 얻는다(아래 2.1).
2. 스캔 시각에 맞춰 이 이동량을 보간한다. 0.1초 넘게 밀린 스캔은 버린다.
3. 유효 파티클이 50% 아래면 재추출한다.
4. 위의 이동량만큼 파티클 2,000개를 옮기고, 이동량에 비례한 노이즈를 더한다.
5. 빔 73개의 예상 거리를 미리 계산한 표(range_libc GiantLUT)에서 읽는다.
6. 실제 거리와 비교해 가중치를 준다. 벽보다 짧게 찍힌 빔은 장애물로 보고 제외한다.
7. 보정이 0.30 m 또는 0.35 rad를 넘으면 거부한다. 연속 거부 10번째에는 받아들인다.
8. 보정은 최대 15 Hz, 포즈 발행은 odom 주기로 한다. 보정 사이에는 1번의 이동량으로 포즈를 이어 간다.

바퀴 미끄러짐은 위의 이동량과 연속 스캔의 이동량을 비교해 감지하고, 감지되면 파티클 노이즈를 키운다.

### 2.1 거리는 odom, 회전은 IMU

VESC의 `/odom`은 회전을 재지 않는다. 서보에 보낸 조향 명령과 속도로 계산하는데, 실제 차는 명령보다
약 0.2초 늦게 돈다. 2027-01-02의 5.0 m/s 주행 녹화 2개에서 `/odom`은 실제보다 22~26% 더 돌았다고
계산했고, IMU 적분은 0.2% 안에서 맞았다. 거리는 `/odom`이 3% 안에서 맞았다.

그래서 `include/particle_filter_cpp/gyro_odometry.hpp`가 odom 메시지마다 다음과 같이 계산한다.

1. 직전 odom 메시지부터 움직인 거리를 `/odom`에서 얻는다.
2. 같은 구간의 회전을 IMU 회전 속도(z축)의 적분에서 얻는다.
3. IMU가 그 구간을 덮지 못하면(0.06초 넘게 끊김, 아직 수신 전) 그 구간만 `/odom`의 회전을 쓴다.

IMU가 전혀 없으면(gym 시뮬) 모든 구간에서 `/odom`의 회전을 쓰므로 이전과 똑같이 동작한다.
켜고 끄는 파라미터는 없다. IMU 없이 실차를 돌려야 하면 `imu_topic`을 발행되지 않는 이름으로 바꾼다.

같은 녹화를 이 노드에 재생한 결과(라이다만으로 맞춘 자세 기준, 0.5 m/s 이상 구간)는 다음과 같다.

| | 이전 (odom 회전) | 지금 (IMU 회전) |
|---|---|---|
| `/pf/pose/odom` 방향 오차 RMS (녹화 1 / 2) | 3.8° / 3.8° | 0.9° / 1.4° |
| 옆 방향 위치 오차 95% (녹화 1 / 2) | 4.8 / 8.0 cm | 3.3 / 6.2 cm |
| 주행 중 DEGRADED 횟수 (녹화 1 / 2) | 92 / 160 | 28 / 117 |

`map -> odom` TF는 VESC가 내는 `odom -> base_link`와 곱했을 때 `/pf/pose/odom`과 같아지도록 매번 다시
계산한다. `/pf/pose/odom`의 `twist.angular.z`도 IMU 회전 속도다(IMU가 없으면 `/odom`의 값).

## 3. 초기화와 안전 동작

- `/global_waypoints` 첫 점으로 한 번 자동 초기화한다. 스캔과 맵이 잘 맞는다고 확인될 때까지
  포즈를 발행하지 않으며, 맞지 않으면 초기화를 버리고 `/initialpose`를 기다린다.
- `/initialpose`(RViz 2D Pose Estimate)는 항상 자동 초기화보다 우선한다.
- 주행 중 품질이 LOST가 되면 보정을 멈추고 0.5초 뒤 포즈 발행도 멈춘다. 컨트롤러의 odom
  워치독이 차를 세우게 하려는 것이다(`quality_gate_enabled: true`).

## 4. 토픽

| 방향 | 토픽 | 타입 |
|---|---|---|
| 구독 | `/scan` | `sensor_msgs/LaserScan` |
| 구독 | `/odom` (거리와 속도) | `nav_msgs/Odometry` |
| 구독 | `/sensors/imu/raw` (deg/s, g. 회전) | `sensor_msgs/Imu` |
| 구독 | `/global_waypoints` | `f110_msgs/WpntArray` |
| 구독 | `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` |
| 발행 | `/pf/pose/odom` | `nav_msgs/Odometry` |
| 발행 | `map -> odom` | TF |
| 발행 | `/map` (mcl_map_server) | `nav_msgs/OccupancyGrid` |
| 발행 | `/pf/localization_quality`, `/pf/localization_ready` | `std_msgs/String`, `std_msgs/Bool` |
| 발행 | `/pf/viz/particles` | `geometry_msgs/PoseArray` |

`base_link -> laser` TF가 필요하다.

## 5. 주요 파라미터 (`config/mcl.yaml`)

| 파라미터 | 값 | 설명 |
|---|---|---|
| `max_particles` | 2000 | 파티클 수 |
| `sigma_hit` | 8.0 | 거리 허용 오차. **픽셀 단위**라 맵 해상도가 바뀌면 같이 바꾼다 (0.025 m 맵에서 0.20 m) |
| `max_update_rate_hz` | 15.0 | 보정 주기 상한 |
| `auto_init_from_waypoints` | true | 스타트라인 자동 초기화 |
| `quality_gate_enabled` | true | LOST일 때 포즈 발행 중단 |
| `imu_topic`, `imu_angular_velocity_scale` | `/sensors/imu/raw`, 0.01745 | 회전을 얻는 IMU와 rad/s로 바꾸는 배율(2.1) |
| `max_imu_interp_gap_sec` | 0.06 | IMU가 이보다 길게 끊기면 그 구간은 `/odom`의 회전을 쓴다 |
| `scan_match_enabled` | true | 미끄러짐 감지. IMU가 없으면 회복 판정을 못 하므로 시뮬에서는 false |

## 6. 실행

```bash
# 실차
ros2 launch particle_filter_cpp mcl.launch.py map_name:=map
# gym 시뮬
./bringup/sim/run.sh mcl
```

확인:

```bash
ros2 topic echo /pf/localization_quality --once   # OK
ros2 topic hz /pf/pose/odom                       # odom 주기
```

## 7. IFAC_2026 원본과 다른 점

- range_libc를 `third_party/`에 포함했고, 맵은 `resources/maps/<지도 이름>/`을 쓴다.
- 자동 초기화와 그 검증을 추가했다. 초기 위치가 정해지기 전에는 포즈를 발행하지 않는다.
- 센서 구독을 best-effort로 바꿔 발행 측 QoS와 관계없이 받는다.
- 맵 서버 이름을 `mcl_map_server`로 바꿔 gym 시뮬의 `map_server`와 겹치지 않게 했다.
- `sigma_hit` 4 → 8, `quality_gate_enabled` false → true.
- 차의 이동량을 odom 거리와 IMU 회전으로 다시 계산한다(2.1). 원본은 `/odom`의 회전을 그대로 썼다.

## 8. 새 차에 올리기 전 실측할 항목

차체 치수와 라이다 x, y는 2026-12-28에 실측했다([차량 제원](../../../../../docs/vehicle/miru_2027.md)).
나머지는 아직 다른 차의 값이다. 아래를 이 차에서 확인하기 전에는 자율주행을 켜지 않는다.

| 항목 | 고칠 곳 | 확인 방법 |
|---|---|---|
| 라이다 TF 입력 | 센서 bringup의 `base_link -> laser` TF (이 저장소 밖 `~/f1tenth_ws`) | 실측값 **x=0.295, y=0.000**을 넣고 `ros2 run tf2_ros tf2_echo base_link laser`로 확인한다 |
| 라이다 yaw·높이 | 위와 같은 TF | 미측정. 직선 벽과 나란히 세우고 RViz에서 `/scan`이 벽과 평행한지 본다 |
| 라이다 빔 수 | `mcl.yaml`의 `angle_step` | 15는 1,081빔 기준이다. 빔 수 ÷ `angle_step`이 약 70이 되게 한다. `ros2 topic echo /scan --once --no-arr` |
| 라이다 유효 거리 | `mcl.yaml`의 `max_range` (정수 m) | 센서 사양이 10 m보다 짧으면 줄인다 |
| 속도 환산 | VESC 설정의 `speed_to_erpm_gain` (저장소 밖) | 정해진 직선 거리를 밀거나 저속 주행해 `/odom` 이동 거리와 비교한다 |
| 조향 중립·환산 | VESC 설정의 `steering_angle_to_servo_*` (저장소 밖) | 조향 0으로 직진하는지 본다 |
| 휠베이스 | VESC odom 설정 (저장소 밖) | 실측 0.330 m. 저장소 안의 값은 이미 0.33이다. VESC 쪽 `wheelbase`도 같은지 확인한다 |
| IMU 단위·방향 | `mcl.yaml`의 `imu_topic`, `imu_*_scale` | 정지 시 가속도 z가 1이면 g, 9.8이면 m/s²이다. 왼쪽 회전에서 yaw rate가 양수여야 한다. **이 값으로 차의 회전을 계산하므로(2.1) 틀리면 위치추정이 틀어진다.** 미로 차는 2027-01-02에 확인했다 |
| 토픽·프레임 이름 | launch 인자와 `mcl.yaml` | `ros2 topic list`, `ros2 run tf2_tools view_frames` |
| 맵과 레이스라인 | `resources/maps/<지도 이름>/`, `resources/raceline/real/<경로 이름>/` | 달릴 트랙에서 새로 만든다. 해상도가 바뀌면 `sigma_hit = 0.20 / 해상도`로 바꾼다 |

`local_planning`의 벽 필터도 같은 `<지도 이름>.yaml`을 읽는다. `local_planning.launch.py`에 같은
`map_name`을 준다.

IMU를 아직 확인하지 못했다면 `imu_topic`을 발행되지 않는 이름으로 바꾸고 `scan_match_enabled:=false`로 켠다.
그러면 회전도 `/odom`에서 얻는다.
