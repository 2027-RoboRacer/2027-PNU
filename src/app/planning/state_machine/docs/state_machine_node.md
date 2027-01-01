# state_machine_node

## 1. 노드 목적

`state_machine_node`는 주행 상태 결정과 최종 waypoint 선택을 한 프로세스에서 수행합니다.
글로벌 주행(`GLOBAL`), 정적 장애물 회피(`AVOID`), 상대차 추종(`CRUISE`) 상태를
결정해 `/state`로 발행하고, 결정된 상태에 맞는 경로를 `/local_waypoints`와
`/local_waypoints/path`로 발행합니다.

별도 `wpnt_publisher` 노드는 사용하지 않습니다.

## 2. 동작 원리

1. `local_planning`의 경로(`/avoid_waypoints`)를 받으면 **어떤 상태든 그대로** `/local_waypoints`로 내보냅니다.
   이 경로에는 장애물 회피, 구간별 속도, 정지가 이미 들어 있습니다.
2. `publish_rate_hz` 타이머에서 상태를 정해 `/state`로 발행합니다.

### 2.1 상태

| 상태 | 조건 (위가 우선) |
|---|---|
| `CRUISE` | 앞쪽 반 바퀴 안의 상대차가 `interference_distance_m` 안에 있거나, 내 길을 막을 확률이 `interference_p_on` 이상 |
| `AVOID` | `local_planning`이 회피 중(`ot_line`이 `handoff_ot_line`과 다름) |
| `GLOBAL` | 그 밖 |

`CRUISE`는 속도 상한만 더하고 경로는 바꾸지 않으므로, 회피 중에 상대차가 있어도 회피는 계속됩니다.
진입은 상대차가 실제로 보일 때 바로 하고, 이탈은 간섭 없음이 1.5초(`cruise_exit_*` 30/30, 20 Hz) 이어져야 합니다.

### 2.2 경로가 없을 때

| 상황 | 동작 |
|---|---|
| `local_planning`이 켜져 있는데 경로가 아직 없거나 `avoid_path_timeout_sec` 넘게 끊김 | 발행을 멈춤 → 제어가 안전 정지 |
| `local_planning`이 처음부터 없음 | 전역 경로를 그대로 발행. **장애물을 피하지 않으며** 5초마다 경고 |

## 3. 토픽과 메시지

| 구분 | 기본 토픽 | 메시지 | QoS/역할 |
|---|---|---|---|
| 구독 | `/global_waypoints` | `f110_msgs/msg/WpntArray` | Reliable + Transient Local, 글로벌 경로 |
| 구독 | `/avoid_waypoints` | `f110_msgs/msg/OTWpntArray` | Reliable + Volatile, `local_planning`이 만든 경로 |
| 구독 | `/opp_obs` | `f110_msgs/msg/ObstacleArray` | Reliable + Volatile, 동적 상대차 간섭 여부 |
| 구독 | `/car_state/frenet/odom` | `nav_msgs/msg/Odometry` | Reliable + Volatile, 위치·발행 트리거 |
| 발행 | `/state` | `f110_msgs/msg/StateMachine` | Reliable + Transient Local, FSM 상태 |
| 발행 | `/local_waypoints` | `f110_msgs/msg/WpntArray` | Reliable + Volatile, 제어 입력 경로 |
| 발행 | `/local_waypoints/path` | `nav_msgs/msg/Path` | Reliable + Volatile, RViz 시각화 |

상태 값은 `GLOBAL=0`, `AVOID=1`, `CRUISE=2`입니다.

## 4. 주요 파라미터

운영 파라미터 파일은 `config/state_machine.yaml`입니다.

| 파라미터 | YAML 값 | 설명 |
|---|---:|---|
| `publish_rate_hz` | `20.0` | FSM 평가와 `/state` heartbeat 주기 |
| `allow_cruise_transition` | `true` | `/opp_obs` 기반 CRUISE 진입 허용 |
| `cruise_exit_window_size` | `30` | CRUISE 이탈 확인 창 (20 Hz 평가 횟수) |
| `cruise_exit_min_hits` | `30` | 이탈에 필요한 "간섭 없음" 횟수 |
| `avoid_path_timeout_sec` | `0.5` | 플래너 경로가 이보다 오래 끊기면 발행 중단 |
| `opponent_stale_timeout_sec` | `0.3` | `/opp_obs`가 이 시간 이상 끊기면 간섭 해제 |
| `interference_distance_m` | `4.0` | 🟢 **2026-08-25부터 다시 살아있는 파라미터.** OR 결합의 (a) 경로: 종방향 gap(ego 앞범퍼~상대 중심) 상한 [m]. `cruise_controller`의 목표 간격(`trailing_gap`) 이상이어야 한다 — 작으면 cruise가 유지하려는 간격에서 간섭 없음으로 판정해 CRUISE 이탈/재진입 리밋사이클이 생긴다(현재 `trailing_gap` 3.0 < 4.0으로 충족). |
| `interference_horizon_sec` | `1.0` | 횡방향(`d`) 등속 시간전파 지평 [s] |
| `interference_p_on` | `0.5` | OR 결합의 (b) 경로 진입 임계, `p_lat`(횡방향 겹침 확률)에 적용 (실측 프레임에서만 평가) |
| `interference_p_off` | `0.25` | (b) 경로 해제 임계, `p_lat`에 적용 (`0 <= p_off < p_on <= 1`) |
| `interference_ego_half_width_m` | `0.16` | ego 차체 반폭 [m] |
| `interference_lateral_margin_m` | `0.36` | 차폭 밖 추가 횡 여유 [m]. ⚠️ 0.40 이상 금지(다른 라인 오진입 실측 급증) — 40cm 요청을 0.36으로 절충(`config/state_machine.yaml` 주석 참고) |
| `interference_ego_front_offset_m` | `0.25` | 🟢 2026-08-25부터 다시 살아있는 파라미터 — (a) 경로의 ego 앞범퍼 오프셋 |
| `global_publisher_warn_timeout_sec` | `5.0` | 정적 GLOBAL 발행자 침묵 경고 시간 |
| `frenet_stale_timeout_sec` | `0.5` | 모든 local 출력의 Frenet freshness 제한 |
| `invalid_local_path_policy` | `global_fallback` | local 전용 경로 무효 시 정책 |
| `handoff_ot_line` | `raceline_global_handoff` | GLOBAL 복귀의 전제가 되는 플래너 표식 |

파라미터는 기동 시 한 번
읽으므로 값을 바꾼 뒤 노드를 재시작해야 합니다.

## 5. 빌드와 실행

Ubuntu 24.04와 ROS 2 Humble 환경에서 다음 순서로 실행합니다.

```bash
cd ~/2026_IFAC
source /opt/ros/humble/setup.zsh
colcon build --symlink-install --packages-select state_machine
source install/setup.zsh
ros2 launch state_machine state_machine.launch.py
```

다른 파라미터 파일을 사용하려면 다음과 같이 지정합니다.

```bash
ros2 launch state_machine state_machine.launch.py \
  params_file:=/absolute/path/to/state_machine.yaml
```

## 6. 단계별 확인

1. `/global_waypoints`, `/car_state/frenet/odom`, `/opp_obs`가 수신되는지 확인합니다.
2. `/state`가 `publish_rate_hz`와 같은 주기로 발행되는지 확인합니다.
3. `/local_waypoints`가 `/avoid_waypoints`와 같은 주기로 발행되는지 확인합니다.
4. `/local_waypoints` publisher가 `state_machine_node` 하나인지 확인합니다.
5. 바퀴를 띄우고 `local_planning`을 끄면 `/local_waypoints`가 멈추고 차가 정지하는지 확인합니다.

```bash
ros2 topic echo /state --once
ros2 topic echo /local_waypoints --once
ros2 topic hz /state
ros2 topic hz /local_waypoints
ros2 topic info -v /local_waypoints
```
