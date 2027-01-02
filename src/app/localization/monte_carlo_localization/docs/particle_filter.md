# particle_filter 노드 문서

## 1. 목적

라이다 스캔과 점유격자 맵으로 차의 위치를 추정한다. 이 저장소의 유일한 위치추정 노드다.

## 2. 동작 원리

1. odom 메시지마다 차의 이동량을 다시 계산한다. 거리는 IMU 가속도를, 회전은 IMU 회전 속도를 적분해서 얻는다(아래 2.1).
2. 스캔 시각에 맞춰 이 이동량을 보간한다. 0.1초 넘게 밀린 스캔은 버린다.
3. 유효 파티클이 50% 아래면 재추출한다.
4. 위의 이동량만큼 파티클 2,000개를 옮기고, 이동량에 비례한 노이즈를 더한다.
5. 빔 73개의 예상 거리를 미리 계산한 표(range_libc GiantLUT)에서 읽는다.
6. 실제 거리와 비교해 가중치를 준다. 벽보다 짧게 찍힌 빔은 장애물로 보고 제외한다.
7. 보정이 0.30 m 또는 0.35 rad를 넘으면 거부한다. 연속 거부 10번째에는 받아들인다.
8. 보정은 최대 15 Hz, 포즈 발행은 odom 주기로 한다. 보정 사이에는 1번의 이동량으로 포즈를 이어 간다.

바퀴 미끄러짐은 위의 이동량과 연속 스캔의 이동량을 비교해 감지하고, 감지되면 파티클 노이즈를 키운다.

### 2.1 거리와 회전 모두 IMU

차의 이동량은 `include/particle_filter_cpp/imu_odometry.hpp`가 IMU만으로 계산한다. `/odom`은 이동량의
원본이 아니고 아래에 적은 보조 역할만 한다.

**회전.** IMU 회전 속도(z축)를 적분한다. VESC의 `/odom`은 회전을 재지 않고 조향 명령과 속도로 계산하는데,
2027-01-02의 5.0 m/s 주행 녹화에서 실제보다 22~26% 더 돌았다고 계산했다. IMU 적분은 0.2% 안에서 맞았다.

**거리.** IMU 앞뒤 가속도(x축)를 한 번 적분해 속도를, 또 한 번 적분해 거리를 얻는다. 가속도 적분은
가만히 두면 속도가 계속 흘러가므로 다음 두 가지로 속도를 잡는다.

1. 라이다 보정. 보정이 받아들여질 때마다 보정의 앞뒤 방향 크기를 보정 간격으로 나눠 "속도가 얼마나
   틀렸는지"를 구한다. 그 값의 `imu_speed_correction_gain`만큼 속도를 바로 고치고,
   `imu_bias_correction_gain`만큼 가속도 영점을 고친다.
2. 정지. 바퀴, IMU, 스캔이 모두 멈췄다고 판단하는 동안(기존 정지 유지 조건) 속도를 0으로 두고, 그때의
   가속도 값을 `imu_still_bias_gain`의 비율로 영점에 반영한다.

이 차의 IMU는 x축이 뒤를 향한다. 그래서 `imu_forward_acceleration_sign`이 -1이다.
**부호가 틀리면 라이다 보정이 속도 오차를 키우는 쪽으로 작동해 곧바로 LOST가 된다.**

**`/odom`이 아직 하는 일.** IMU만으로는 할 수 없어서 남겨 둔 것들이다.

- 포즈를 발행하는 시각과 주기(odom 메시지마다 한 번).
- IMU가 덮지 못하는 구간(0.06초 넘게 끊김, 아직 수신 전)의 이동량. IMU가 전혀 없는 gym 시뮬은 모든
  구간이 여기에 해당해 `/odom`만으로 동작한다.
- 노드를 켠 순간과 IMU가 끊겼다 돌아온 순간의 시작 속도. 가속도만으로는 이미 달리는 차의 속도를 알 수 없다.
- 정지 판단과 저속 판단(정지 유지, LOST 때 발행 중단 조건).
- `/pf/pose/odom`의 `twist.linear.x`. 컨트롤러가 읽는 속도라서 바꾸지 않았다.

켜고 끄는 파라미터는 없다. IMU 없이 실차를 돌려야 하면 `imu_topic`을 발행되지 않는 이름으로 바꾼다.

**한계.** 거리를 맞추는 것은 결국 라이다다. 앞뒤 방향을 잡아 줄 형상이 없는 긴 직선에서는 속도 오차를
고칠 근거가 약해진다. 보정 세기가 너무 약하면 발산한다(녹화 재생에서 0.05는 LOST, 0.15는 정상).

2027-01-02의 5.0 m/s 녹화 4개를 이 노드에 재생한 결과다. 기준은 라이다만으로 맞춘 자세이고 0.5 m/s 이상
구간만 셌다. 녹화마다 한 번씩 재생했고, 재생할 때마다 값이 조금씩 달라진다.

| 녹화 | 거리 원본 | 방향 RMS | 옆 95% | 앞뒤 RMS / 95% / 최대 | 주행 거리 (기준) | DEGRADED | LOST |
|---|---|---|---|---|---|---|---|
| testmap2 19:11 | odom | 0.96° | 3.3 cm | 4.6 / 9.2 / 16.5 cm | 140.9 m (140.7) | 85 | 0 |
| | IMU | 0.95° | 3.3 cm | 5.1 / 10.1 / 17.1 cm | 140.8 m | 29 | 0 |
| testmap2 20:16 | odom | 1.42° | 6.3 cm | 10.2 / 24.5 / 42.4 cm | 180.3 m (181.7) | 114 | 0 |
| | IMU | 1.44° | 6.5 cm | 9.9 / 22.0 / 44.8 cm | 180.1 m | 119 | 0 |
| track 21:19 | odom | 1.07° | 3.6 cm | 5.7 / 10.7 / 29.9 cm | 179.2 m (178.8) | 35 | 0 |
| | IMU | 1.03° | 3.6 cm | 6.8 / 13.4 / 30.6 cm | 179.1 m | 40 | 0 |
| track 21:25 | odom | 1.02° | 4.1 cm | 6.6 / 11.6 / 31.1 cm | 134.4 m (134.1) | 43 | 0 |
| | IMU | 0.98° | 4.4 cm | 8.4 / 17.1 / 33.5 cm | 134.3 m | 56 | 0 |

방향과 옆 방향은 같고, 앞뒤 방향 위치 오차는 4개 중 3개에서 IMU 쪽이 1~5 cm 더 크다.

`map -> odom` TF는 VESC가 내는 `odom -> base_link`와 곱했을 때 `/pf/pose/odom`과 같아지도록 매번 다시
계산한다. `/pf/pose/odom`의 `twist.angular.z`는 IMU 회전 속도다(IMU가 없으면 `/odom`의 값).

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
| 구독 | `/odom` (발행 시각, 속도, IMU가 없을 때의 이동량) | `nav_msgs/Odometry` |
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
| `imu_topic`, `imu_angular_velocity_scale` | `/sensors/imu/raw`, 0.01745 | 이동량을 얻는 IMU와 rad/s로 바꾸는 배율(2.1) |
| `imu_linear_acceleration_scale`, `imu_forward_acceleration_sign` | 9.80665, -1 | 가속도를 m/s²로 바꾸는 배율과 앞 방향 부호(2.1) |
| `imu_speed_correction_gain`, `imu_bias_correction_gain` | 0.15, 0.05 | 라이다 보정으로 속도와 가속도 영점을 고치는 세기(2.1) |
| `imu_still_bias_gain` | 0.02 | 정지 중 가속도 영점을 다시 배우는 비율 |
| `max_imu_interp_gap_sec` | 0.06 | IMU가 이보다 길게 끊기면 그 구간은 `/odom`의 이동량을 쓴다 |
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
- 차의 이동량을 IMU 가속도와 회전 속도로 다시 계산한다(2.1). 원본은 `/odom`의 이동량을 그대로 썼다.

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
| IMU 단위·방향 | `mcl.yaml`의 `imu_topic`, `imu_*_scale` | 정지 시 가속도 z가 1이면 g, 9.8이면 m/s²이다. 왼쪽 회전에서 yaw rate가 양수여야 한다. 앞으로 가속할 때 가속도 x가 음수이면 `imu_forward_acceleration_sign`은 -1, 양수이면 1이다. **이 값으로 차의 이동량을 계산하므로(2.1) 틀리면 위치추정이 틀어진다.** 미로 차는 2027-01-02에 확인했다 |
| 토픽·프레임 이름 | launch 인자와 `mcl.yaml` | `ros2 topic list`, `ros2 run tf2_tools view_frames` |
| 맵과 레이스라인 | `resources/maps/<지도 이름>/`, `resources/raceline/real/<경로 이름>/` | 달릴 트랙에서 새로 만든다. 해상도가 바뀌면 `sigma_hit = 0.20 / 해상도`로 바꾼다 |

`local_planning`의 벽 필터도 같은 `<지도 이름>.yaml`을 읽는다. `local_planning.launch.py`에 같은
`map_name`을 준다.

IMU를 아직 확인하지 못했다면 `imu_topic`을 발행되지 않는 이름으로 바꾸고 `scan_match_enabled:=false`로 켠다.
그러면 이동량을 모두 `/odom`에서 얻는다.
