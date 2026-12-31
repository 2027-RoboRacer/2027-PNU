# ifac_bringup

외부 gym 브리지를 제외한 IFAC 자율주행 스택을 순서대로 시작하는 통합 launch 패키지다.

## 실행 순서

1. 별도 워크스페이스에서 `f1tenth_gym_ros`를 실행한다.
2. 이 워크스페이스를 빌드하고 source한다.
3. 지도 `resources/maps/maps/<map_name>/<map_name>.yaml`과 전역 경로
   `resources/raceline/sim_raceline/<map_name>_raceline/global_waypoints.json`이 준비됐는지 확인한다.
4. 아래 명령으로 위치추정 → 차를 출발선에 배치 → 글로벌 → 인지·로컬 플래너 → 제어를 시작한다.

```bash
source /opt/ros/humble/setup.zsh
source install/setup.zsh
ros2 launch ifac_bringup simulation_stack.launch.py map_name:=map
```

gym은 차를 (0, 0)에 만들지만 위치추정은 출발선으로 자동 초기화하고 그 틀린 위치를 통과시킨다.
그래서 launch가 `/drive`를 0으로 덮고 `/initialpose`로 차를 출발선에 옮긴 뒤에만 나머지를 켠다.
gym 브리지가 없으면 여기서 기다린다. 같은 `ROS_DOMAIN_ID`에서 스택을 또 켜면 오류로 종료된다.

위치추정은 MCL(`particle_filter_cpp`)이다.

`planner`는 `lattice`(기본, `lattice_planner`) 또는 `p3`(`local_planning` + `state_machine`)다. 둘 다 장애물
회피와 상대차 크루즈를 하며, 장애물 검출기도 고른 쪽 launch가 함께 켠다.

주요 인자는 `map_name`, `raceline`, `planner`, `use_sim_time`, `start_obstacle_detector`, `start_control`,
`with_opponent`이다. `raceline`은 `resources/raceline/sim_raceline/` 아래 폴더 이름이며, 비우면 `<map_name>_raceline`을 읽는다. 현재 gym 브리지는 `/clock`을 발행하지 않으므로 기본값은
`use_sim_time:=false`다. 위치추정에는 시뮬레이터 인터페이스인
`/ego_racecar/odom`, `ego_racecar/base_link`가 자동으로 적용된다. 제어 없이 토픽만
확인하려면 `start_control:=false`를 사용한다.

## 새 맵으로 시뮬 돌리기

```bash
export F1SIM_WS=~/f1tenth_sim                        # 시뮬레이터 폴더. 기본값은 ~/sim_ws
bringup/sim/new_map.py mytrack ~/maps/mytrack.yaml   # 맵을 넣고 경로를 만든 뒤 시뮬레이터를 이 맵으로 바꾼다
bringup/sim/new_map.py mytrack                       # 전에 만든 맵으로 바꾼다 (경로가 없으면 만든다)
bringup/sim/new_map.py mytrack --raceline mytrack_v2 # 다른 버전의 경로로 바꾼다
bringup/sim/new_map.py map                           # 기본 트랙으로 돌아간다
```

맵은 `resources/maps/maps/<이름>/<이름>.png`, `<이름>.yaml`로, 전역 경로는 `resources/raceline/sim_raceline/<이름>_raceline/`에
두고, 위치추정·장애물 검출·전역 경로·gym이 모두 이 두 폴더를 읽는다. 다시 빌드할 필요는 없고 gym과 스택을 껐다 켜면 된다. 이미지는 PNG, PGM, JPG를
받는다. 스크립트는 `sim.yaml`에서 맵과 두 차의 시작 위치만 고치고, 처음 고칠 때 `sim.yaml.bak`을 남긴다.

- 주행하기 전에 함께 만들어지는 `debug_overlay.png`에서 경로가 트랙을 제대로 도는지 본다. 방향이 반대면
  `--force --reverse`로 다시 만든다.
- 이 라인은 최고 9 m/s로 만든 시뮬 전용이다. 실차에 쓰지 않는다.
- `bringup/sim/open_sim.sh`는 설치된 패키지 share의 맵을 읽으므로 맵을 넣은 뒤 `colcon build`를 다시 해야 한다.

## 시뮬 전용 값

실차 launch에는 적용되지 않는다.

| 값 | 기본 | 바꾸는 곳 | 이유 |
|---|---|---|---|
| `raceline_dir` | `resources/raceline/sim_raceline` | launch 인자 | 전역 경로 폴더들의 상위 폴더. 여기 든 경로는 목표 속도 최대 8.7 m/s인 시뮬용 라인이다 |
| `maps_dir` | `resources/maps/maps` | launch 인자 | 지도 폴더들의 상위 폴더 |
| `max_speed` | `9.0` m/s | launch 인자 | 40초 주행 2회에서 접촉은 없었으나 헤어핀 장애물과의 간격이 4~13 cm이고, 6번 중 1번은 그 앞에서 거의 멈췄다. 여유가 필요하면 `1.5`(14 cm) |
| `min_speed` | `2.0` m/s | launch 인자 | 코너 감속의 하한. 3 이상이면 헤어핀 장애물 앞에서 거의 멈추거나 갇힌다 |
| `half_width_m`, `front_length_m`, `rear_length_m` | `0.155`, `0.29`, `0.29` m | `config/sim_lattice_planner.yaml` | gym은 차 위치를 차체 중심으로 보고 충돌을 검사한다. 실차 값과 다르다 |
| `safety_margin_m` (p3, 사용 안 함) | `0.15` m | `config/sim_local_planning.yaml` | 0.08에서는 장애물 여유가 1~7 cm뿐이거나 접촉한다 |

`start_control:=false`로 띄우고 제어를 따로 실행할 때는 속도를 직접 넘긴다.

```bash
ros2 launch f1tenth_control control_sim.launch.py max_speed:=9.0 min_speed:=2.0
```

launch 시작 시 `/drive`, `/initialpose`를 한 번 발행하는 것 외에는 토픽을 직접 다루지 않는다. 실제 메시지 타입과 파라미터는 포함된 각
패키지의 문서를 따른다.
