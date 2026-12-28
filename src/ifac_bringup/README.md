# ifac_bringup

외부 gym 브리지를 제외한 IFAC 자율주행 스택을 순서대로 시작하는 통합 launch 패키지다.

## 실행 순서

1. 별도 워크스페이스에서 `f1tenth_gym_ros`를 실행한다.
2. 이 워크스페이스를 빌드하고 source한다.
3. 맵과 `resources/raceline/<map_name>/global_waypoints.json`이 준비됐는지 확인한다.
4. 아래 명령으로 위치추정 → 차를 출발선에 배치 → 글로벌 → 인지·로컬 플래너 → 제어를 시작한다.

```bash
source /opt/ros/humble/setup.zsh
source install/setup.zsh
ros2 launch ifac_bringup simulation_stack.launch.py map_name:=map
```

gym은 차를 (0, 0)에 만들지만 위치추정은 출발선으로 자동 초기화하고 그 틀린 위치를 통과시킨다.
그래서 launch가 `/drive`를 0으로 덮고 `/initialpose`로 차를 출발선에 옮긴 뒤에만 나머지를 켠다.
gym 브리지가 없으면 여기서 기다린다. 같은 `ROS_DOMAIN_ID`에서 스택을 또 켜면 오류로 종료된다.

`planner`는 `lattice`(기본, `lattice_planner`) 또는 `p3`(`local_planning` + `state_machine`)다.

주요 인자는 `map_name`, `planner`, `use_sim_time`, `start_obstacle_detector`, `start_control`,
`with_opponent`이다. 현재 gym 브리지는 `/clock`을 발행하지 않으므로 기본값은
`use_sim_time:=false`다. 위치추정에는 시뮬레이터 인터페이스인
`/ego_racecar/odom`, `ego_racecar/base_link`가 자동으로 적용된다. 제어 없이 토픽만
확인하려면 `start_control:=false`를 사용한다.

## 시뮬 전용 값

실차 launch에는 적용되지 않는다.

| 값 | 기본 | 바꾸는 곳 | 이유 |
|---|---|---|---|
| `max_speed` | `1.5` m/s | launch 인자 | 3 m/s 근처에서는 헤어핀을 계획보다 안쪽으로 돌아 장애물에 닿고, 2 m/s에서는 헤어핀 장애물 앞에 멈춘 채 못 빠져나올 때가 있다 |
| `localization_match_distance` | `0.5` m | launch 인자 | 맵에 없는 장애물이 정합에 섞여 위치가 1 m 이상 틀어지는 것을 막는다 |
| `safety_margin_m` (`planner:=p3`) | `0.15` m | `config/sim_local_planning.yaml` | 0.08에서는 장애물 여유가 1~7 cm뿐이거나 접촉한다 |

`start_control:=false`로 띄우고 제어를 따로 실행할 때는 속도 상한을 직접 넘긴다.

```bash
ros2 launch f1tenth_control control_sim.launch.py max_speed:=1.5
```

launch 시작 시 `/drive`, `/initialpose`를 한 번 발행하는 것 외에는 토픽을 직접 다루지 않는다. 실제 메시지 타입과 파라미터는 포함된 각
패키지의 문서를 따른다.
