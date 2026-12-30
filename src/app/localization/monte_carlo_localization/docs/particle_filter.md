# particle_filter 노드 문서

## 1. 목적

라이다 스캔과 점유격자 맵으로 차의 위치를 추정한다. `kinematic_localization`과 출력이 같아서
planning·control 노드를 고치지 않고 바꿔 켤 수 있다.

## 2. 동작 원리

1. 스캔 가운데 광선을 잰 시각에 맞춰 odom을 보간한다. 0.1초 넘게 밀린 스캔은 버린다.
   스캔 하나를 한 순간에 잰 것으로 다루기 때문에 첫 광선보다 가운데 시각이 알맞다.
   계산식은 `헤더 시각 + (광선 수 - 1) × time_increment / 2`이고, UST-10LX에서는 헤더 + 9.375 ms다.
2. 유효 파티클이 50% 아래면 재추출한다.
3. odom 이동량만큼 파티클 2,000개를 옮기고, 이동량에 비례한 노이즈를 더한다.
4. 빔 73개의 예상 거리를 미리 계산한 표(range_libc GiantLUT)에서 읽는다.
5. 실제 거리와 비교해 가중치를 준다. 벽보다 짧게 찍힌 빔은 장애물로 보고 제외한다.
6. 보정이 0.30 m 또는 0.35 rad를 넘으면 거부한다. 연속 거부 10번째에는 받아들인다.
7. 보정은 최대 15 Hz, 포즈 발행은 odom 주기로 한다.

바퀴 미끄러짐은 odom·IMU·연속 스캔의 이동량을 비교해 감지하고, 감지되면 파티클 노이즈를 키운다.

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
| 구독 | `/odom` | `nav_msgs/Odometry` |
| 구독 | `/sensors/imu/raw` (deg/s, g) | `sensor_msgs/Imu` |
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
| `use_scan_center_time` | true | 스캔 가운데 시각 사용. false면 헤더 시각을 그대로 쓴다. 아래 주의 참고 |
| `auto_init_from_waypoints` | true | 스타트라인 자동 초기화 |
| `quality_gate_enabled` | true | LOST일 때 포즈 발행 중단 |
| `scan_match_enabled` | true | 미끄러짐 감지. IMU가 없으면 회복 판정을 못 하므로 시뮬에서는 false |

⚠️ `use_scan_center_time`은 `/scan` 헤더가 **첫 광선 시각**일 때만 맞다. 라이다 드라이버의
`default_user_latency`를 보정하기 전의 실차에서는 false로 둔다. 헤더가 늦은 상태에서 켜면 오차가 커지고,
`Scan arrived before its last ray` 경고가 5초마다 나온다. gym 시뮬은 `time_increment`가 0이라 값에 관계없이
결과가 같다.

광선마다 시각이 다른 가상 스캔으로 트랙을 평균 4.3 m/s, 최고 6.0 m/s로 돌린 결과다(odom 오차 없음).

| `/scan` 헤더 | `use_scan_center_time` | 진행 방향 평균 오차 | 위치 오차 RMS | yaw 오차 RMS |
|---|---|---|---|---|
| 첫 광선 시각 | **true** | -0.3 cm | 3.0 cm | 0.45° |
| 첫 광선 시각 | false | +4.1 cm | 5.3 cm | 1.15° |
| 22.5 ms 늦음 (보정 전 실차 추정) | true | -9.8 cm | 10.3 cm | 1.89° |
| 22.5 ms 늦음 (보정 전 실차 추정) | false | -5.9 cm | 6.5 cm | 1.10° |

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

- range_libc를 `third_party/`에 포함했고, 맵은 `resources/maps/kinematic_localization/`을 쓴다.
- 자동 초기화와 그 검증을 추가했다. 초기 위치가 정해지기 전에는 포즈를 발행하지 않는다.
- 센서 구독을 best-effort로 바꿔 발행 측 QoS와 관계없이 받는다.
- 맵 서버 이름을 `mcl_map_server`로 바꿔 gym 시뮬의 `map_server`와 겹치지 않게 했다.
- `sigma_hit` 4 → 8, `quality_gate_enabled` false → true.
- 스캔 시각으로 헤더 대신 가운데 광선 시각을 쓴다(`use_scan_center_time`).

## 8. 새 차에 올리기 전 실측할 항목

차체 치수와 라이다 x, y는 2026-12-28에 실측했다([차량 제원](../../../../../docs/vehicle/miru_2027.md)).
나머지는 아직 다른 차의 값이다. 아래를 이 차에서 확인하기 전에는 자율주행을 켜지 않는다.

| 항목 | 고칠 곳 | 확인 방법 |
|---|---|---|
| 라이다 TF 입력 | 센서 bringup의 `base_link -> laser` TF (이 저장소 밖 `~/f1tenth_ws`) | 실측값 **x=0.295, y=0.000**을 넣고 `ros2 run tf2_ros tf2_echo base_link laser`로 확인한다 |
| 라이다 yaw·높이 | 위와 같은 TF | 미측정. 직선 벽과 나란히 세우고 RViz에서 `/scan`이 벽과 평행한지 본다 |
| 라이다 헤더 시각 | `sensors.yaml`의 `default_user_latency` (저장소 밖) | 첫 광선 시각으로 맞춘 뒤 `use_scan_center_time`을 켠다. [합의안](../../../../../인터페이스_통일항목_합의안.md) 8.3절 |
| 라이다 빔 수 | `mcl.yaml`의 `angle_step` | 15는 1,081빔 기준이다. 빔 수 ÷ `angle_step`이 약 70이 되게 한다. `ros2 topic echo /scan --once --no-arr` |
| 라이다 유효 거리 | `mcl.yaml`의 `max_range` (정수 m) | 센서 사양이 10 m보다 짧으면 줄인다 |
| 속도 환산 | VESC 설정의 `speed_to_erpm_gain` (저장소 밖) | 정해진 직선 거리를 밀거나 저속 주행해 `/odom` 이동 거리와 비교한다 |
| 조향 중립·환산 | VESC 설정의 `steering_angle_to_servo_*` (저장소 밖) | 조향 0으로 직진하는지 본다 |
| 휠베이스 | VESC odom 설정 (저장소 밖) | 실측 0.330 m. 저장소 안의 값은 이미 0.33이다. VESC 쪽 `wheelbase`도 같은지 확인한다 |
| IMU 단위·방향 | `mcl.yaml`의 `imu_topic`, `imu_*_scale` | 정지 시 가속도 z가 1이면 g, 9.8이면 m/s²이다. 왼쪽 회전에서 yaw rate가 양수여야 한다 |
| 토픽·프레임 이름 | launch 인자와 `mcl.yaml` | `ros2 topic list`, `ros2 run tf2_tools view_frames` |
| 맵과 레이스라인 | `resources/maps/kinematic_localization/`, `resources/raceline/` | 달릴 트랙에서 새로 만든다. 해상도가 바뀌면 `sigma_hit = 0.20 / 해상도`로 바꾼다 |

⚠️ `local_planning`의 벽 필터는 `map_kissmap_render.yaml`을 따로 읽는다. 새 맵을 쓰면 이 파일도
같은 좌표계로 다시 만들어야 한다.

IMU를 아직 확인하지 못했다면 `scan_match_enabled:=false`로 켠다.
