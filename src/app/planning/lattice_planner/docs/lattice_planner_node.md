# lattice_planner_node

## 목적

전역 경로를 따라가다가 정적 장애물이 나오면 옆으로 비켜 지나가는 로컬 플래너다. 시뮬 통합 launch의
기본 플래너이며, `local_planning` + `state_machine` 조합 대신 쓴다.

## 동작 원리

1. 전역 경로를 0.5 m 간격 스테이션으로 나누고, 각 스테이션에서 경로로부터 옆으로 벗어날 거리 `d`를
   2.5 cm 격자로 둔다.
2. 차 위치부터 12 m 앞까지 `d`의 순서를 동적계획(DP)으로 고른다. 비용은 전역 경로에서 벗어난 정도,
   기울기, 휘어짐, 장애물과의 거리, 직전 계획과의 차이의 합이다.
3. 장애물·벽과 겹치거나 조향 한계 곡률을 넘는 이동은 후보에서 뺀다.
4. 길이 없으면 여유를 100 → 66 → 33 → 0 %로 줄여 다시 찾는다. 차체 크기는 줄이지 않는다.
5. 그래도 없으면 갈 수 있는 끝에서 `stop_buffer_m` 앞에 속도 0을 넣는다.
6. 곡률·장애물 주변·감속 한계에 맞춰 속도를 정하고, 닫힌 루프 전체를 `/local_waypoints`로 낸다.

7. 상대차(`/opp_obs`)가 방금 고른 경로 위, `cruise_distance_m` 안쪽 앞에 있으면 `/state`를 CRUISE로
   낸다. 경로는 바꾸지 않는다(추월하지 않음). CRUISE 동안 `f1tenth_control`의
   `cruise_controller_node`가 상대차와의 간격에 맞춰 속도 상한을 건다. 들어갈 때는 즉시, 나올 때는
   `cruise_exit_cycles`번 연속으로 상대차가 없어야 한다.

20 Hz로 매번 다시 계획한다. 정지 여부를 따로 기억하는 상태가 없어서, 길이 생기면 다음 주기에 바로
출발한다.

## 토픽

| 방향 | 토픽 | 타입 |
|---|---|---|
| 구독 | `/global_waypoints` | `f110_msgs/WpntArray` (transient_local) |
| 구독 | `/car_state/frenet/odom` | `nav_msgs/Odometry` (x=s, y=d, yaw=경로 대비 헤딩 오차) |
| 구독 | `/confirmed_static_obs` | `f110_msgs/ObstacleArray` |
| 구독 | `/opp_obs` | `f110_msgs/ObstacleArray` (상대차, 추종용) |
| 발행 | `/local_waypoints` | `f110_msgs/WpntArray` |
| 발행 | `/local_waypoints/path` | `nav_msgs/Path` (RViz용) |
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
| `cruise_distance_m` | 8.0 | 이 거리 안 앞쪽에 상대차가 있으면 CRUISE. cruise의 `trailing_gap`보다 커야 한다 |
| `cruise_lateral_margin_m` | 0.20 | 경로와 상대차 사이 횡방향 여유. 이보다 가까우면 같은 차선 |
| `cruise_exit_cycles` | 10 | 연속으로 이만큼 상대차가 없어야 CRUISE 해제 (0.5 s) |
| `opponent_timeout_sec` | 0.3 | 상대차 검출이 이보다 오래 끊기면 없는 것으로 본다 |

위치가 `odom_timeout_sec`, 장애물 토픽이 `obstacle_timeout_sec`보다 오래 끊기면 속도 0을 낸다.

## 실행

```bash
# 전체 스택 (기본값이 lattice)
ros2 launch ifac_bringup simulation_stack.launch.py map_name:=map

# 노드만
ros2 launch lattice_planner lattice_planner.launch.py
```

## 한계

- 상대차 추월은 하지 않는다. 이 노드는 CRUISE 상태만 내고, 감속과 간격 유지는 `f1tenth_control`의
  cruise controller가 맡는다. 따라서 control을 `cruise_enable:=true`(기본)로 띄워야 한다.
- 후진하지 않는다. 장애물 바로 앞에 놓여 조향만으로 못 빠져나오면 멈춰 있다.
- 실차에서는 아직 시험하지 않았다. 실차 launch는 이 노드를 쓰지 않는다.
