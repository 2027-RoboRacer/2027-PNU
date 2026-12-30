# lattice_planner_node

## 목적

전역 경로를 따라가다가 정적 장애물이 나오면 옆으로 비켜 지나가는 로컬 플래너다. 시뮬 통합 launch의
기본 플래너이며, `local_planning`(p3) + `state_machine`이 하던 회피, 미리 감속, 상대차 따라가기(크루즈)
판단을 이 노드 하나가 맡는다.

## 동작 원리

1. 전역 경로를 0.5 m 간격 스테이션으로 나누고, 각 스테이션에서 경로로부터 옆으로 벗어날 거리 `d`를
   2.5 cm 격자로 둔다.
2. 차 위치부터 12 m 앞까지 `d`의 순서를 동적계획(DP)으로 고른다. 비용은 전역 경로에서 벗어난 정도,
   기울기, 휘어짐, 장애물과의 거리, 직전 계획과의 차이의 합이다.
3. 장애물·벽과 겹치거나 조향 한계 곡률을 넘는 이동은 후보에서 뺀다.
4. 길이 없으면 여유를 100 → 66 → 33 → 0 %로 줄여 다시 찾는다. 차체 크기는 줄이지 않는다.
5. 그래도 없으면 갈 수 있는 끝에서 `stop_buffer_m` 앞에 속도 0을 넣는다.
6. 곡률·장애물 주변·감속 한계에 맞춰 속도를 정하고, 닫힌 루프 전체를 `/local_waypoints`로 낸다.

7. 아직 확정되지 않은 물체(`/static_obs`)가 경로를 막고 있으면 피하지는 않고 그 앞에서
   `caution_speed_mps`까지 줄인다. 상대차가 "아직 모름"일 때 빠르게 다가가는 것도 이것이 막는다.
8. 상대차(`/opp_obs`)가 앞에 있으면 `/state`로 CRUISE를 낸다(아래 "크루즈 판단").

20 Hz로 매번 다시 계획한다. 정지 여부를 따로 기억하는 상태가 없어서, 길이 생기면 다음 주기에 바로
출발한다.

## 크루즈 판단

상대차가 앞쪽 반 바퀴 안에 있고 다음 중 하나면 CRUISE를 낸다.

- 앞범퍼에서 상대차 중심까지 `interference_distance_m` 이내
- 더 멀어도 현재 계획 경로를 막고 있음(두 차의 반폭 + `interference_lateral_margin_m`)

CRUISE는 회피보다 우선한다. 경로는 상태와 상관없이 같고, 속도만 `cruise_controller`가 제한하기 때문이다.
진입은 상대차가 실제로 보일 때만 하고, 놓친 뒤에는 `cruise_hold_sec` 동안 유지한다. 그동안
`cruise_controller`는 `blind_trailing_speed`로 달리므로 가려진 상대차 쪽으로 가속하지 않는다.
대신 상대차가 정말 없어졌을 때 재가속이 그만큼 늦다.

## 구간별 속도

전역 경로를 `speed_zone_starts_m`의 거리(s)로 나누고, 구간마다 속도에 `speed_zone_<번호>`를 곱한다.
기본값은 모두 1.0이라 원래 속도 그대로다.

```
전역 경로 속도 × 구간 배율 → 코너 상한 → 장애물 감속 → 정지 → 감속 거리 맞추기
```

배율을 먼저 곱하므로 구간을 빠르게 해도 코너·장애물·정지 상한을 넘지 않는다. 이미 코너 상한에 걸린
곳은 배율을 올려도 빨라지지 않는다. 시뮬에서 모든 구간을 1.5로 올렸을 때 빨라진 곳은 긴
직선(1번 구간, 평균 5.8 → 6.3 m/s)뿐이었다. 느린 구간 앞에서는 `decel_mps2`에 맞춰 미리 줄인다.
최고 속도는 제어의 `max_speed`가 따로 제한한다.

주행 중에 RViz에서 바꾸기:

```bash
rviz2 -d $(ros2 pkg prefix lattice_planner)/share/lattice_planner/rviz/speed_zones.rviz
```

위쪽 도구에서 `Interact`를 고른 뒤,

- **노란 공을 위아래로 끌기**: 높을수록 빠르다. 0.05 단위이고 마우스를 놓을 때 적용된다. 끄는 동안은
  글자 끝에 `?`가 붙는다.
- **노란 공을 오른쪽 클릭**: 배율을 골라 바로 적용한다. "모든 구간 x1.0"으로 한 번에 되돌린다.

막대와 선은 빨강이 느림, 흰색이 그대로, 초록이 빠름이다. 위에서 똑바로 내려다보는 시점에서는 끌 수
없으므로 비스듬한 시점을 쓴다.

같은 화면에 경로 점마다 가는 **속도 막대**(1 m/s당 10 cm)와 2 m 간격의 숫자(m/s)가 나온다. 구간 배율,
코너 상한, 장애물 감속이 모두 반영된 `/local_waypoints`의 속도다. 크루즈로 상대차에 맞춰 줄이는 속도와
제어의 `max_speed`는 그 뒤에 적용되므로 막대에 나타나지 않는다. 트랙 경계, 검출된 장애물과 상대차도 보인다.

명령으로 바꾸기(0.1~1.5, 정수 대신 `1.0`처럼 소수로 쓴다). RViz의 막대도 함께 움직인다.

```bash
ros2 param set /lattice_planner_node speed_zone_3 0.5
```

이렇게 바꾼 값은 노드를 끄면 사라진다. 계속 쓰려면 실차는 `config/lattice_planner.yaml`, 시뮬은
`ifac_bringup/config/sim_lattice_planner.yaml`에 적고 다시 빌드한다. 두 라인은 길이가 달라 구간 경계가
따로 있다. **라인을 다시 만들면 경계도 고쳐야 한다.**

## 토픽

| 방향 | 토픽 | 타입 |
|---|---|---|
| 구독 | `/global_waypoints` | `f110_msgs/WpntArray` (transient_local) |
| 구독 | `/car_state/frenet/odom` | `nav_msgs/Odometry` (x=s, y=d, yaw=경로 대비 헤딩 오차) |
| 구독 | `/confirmed_static_obs` | `f110_msgs/ObstacleArray` |
| 구독 | `/static_obs` | `f110_msgs/ObstacleArray` (감속만) |
| 구독 | `/opp_obs` | `f110_msgs/ObstacleArray` (크루즈 판단) |
| 발행 | `/local_waypoints` | `f110_msgs/WpntArray` |
| 발행 | `/local_waypoints/path` | `nav_msgs/Path` (RViz용) |
| 발행 | `/speed_zones/markers` | `visualization_msgs/MarkerArray` (구간 표시, RViz용) |
| 발행 | `/local_waypoints/speed_markers` | `visualization_msgs/MarkerArray` (점별 속도 막대, 보는 쪽이 있을 때만 5 Hz) |
| 양방향 | `/speed_zones/{update,feedback}` | `visualization_msgs/InteractiveMarker*` (RViz에서 배율 조절) |
| 발행 | `/state` | `f110_msgs/StateMachine` (GLOBAL, AVOID, CRUISE) |

`state_machine`도 `/local_waypoints`와 `/state`를 발행하므로 **두 노드를 같이 켜면 안 된다.**

## 파라미터

`config/lattice_planner.yaml`에 있다. 자주 만질 값은 다음과 같다.

| 이름 | 기본 | 설명 |
|---|---|---|
| `obstacle_margin_m` | 0.15 | 차체 옆면과 장애물 사이 기본 여유 |
| `comfort_clearance_m` | 0.30 | 자리가 있을 때 유지하려는 거리 |
| `max_curvature_radpm` | 1.25 | 조향 한계(1.317)보다 작아야 한다 |
| `obstacle_speed_mps` | 2.0 | 장애물 옆을 지날 때 속도 상한 |
| `stop_buffer_m` | 1.0 | 막혔을 때 남기는 거리 |
| `front_length_m` / `rear_length_m` | 0.455 / 0.095 | `base_link`에서 앞·뒤 범퍼까지. 시뮬은 `ifac_bringup/config/sim_lattice_planner.yaml`이 0.29로 덮어쓴다 |
| `caution_speed_mps` | 2.8 | 확정되지 않은 물체 앞에서의 속도 상한 |
| `interference_distance_m` | 4.0 | 이 안이면 크루즈. `cruise_controller`의 `trailing_gap`(3.0) 이상이어야 한다 |
| `cruise_hold_sec` | 1.5 | 상대차를 놓친 뒤 크루즈를 유지하는 시간 |
| `speed_zone_starts_m` | 9개 구간 | 구간 시작 거리(s). 첫 값은 0. 주행 중에는 바꿀 수 없다 |
| `speed_zone_0` ~ `speed_zone_8` | 1.0 | 구간 속도 배율(0.1~1.5). 주행 중 변경 가능 |
| `allow_cruise_transition` | true | false면 크루즈를 내지 않는다 |

위치가 `odom_timeout_sec`, 장애물 토픽이 `obstacle_timeout_sec`보다 오래 끊기면 속도 0을 낸다.

## 실행

```bash
# 전체 스택 (기본값이 lattice)
ros2 launch ifac_bringup simulation_stack.launch.py map_name:=map

# 플래너 + 장애물 검출기 (실차)
ros2 launch lattice_planner lattice_planner.launch.py

# 플래너 + 장애물 검출기 (시뮬)
ros2 launch lattice_planner lattice_planner.launch.py simulator:=true \
  override_params_file:=$(ros2 pkg prefix ifac_bringup)/share/ifac_bringup/config/sim_lattice_planner.yaml
```

검출기를 따로 켤 때는 `start_obstacle_detector:=false`를 준다.

## 한계

- 상대차 추월은 하지 않고 따라간다. 속도 조절은 `f1tenth_control`의 cruise controller가 맡는다.
- 후진하지 않는다. 장애물 바로 앞에 놓여 조향만으로 못 빠져나오면 멈춰 있다.
- 실차에서는 아직 시험하지 않았다. `run_real.sh`는 이 노드만 켠다. 이전 플래너(p3)는 주석 처리해 두었다.
