# 2027 RoboRacer PNU

소형 자율주행차 레이싱 대회 RoboRacer(구 F1TENTH)에 출전하는 PNU 팀의 ROS 2 자율주행 스택이다.
라이다로 위치를 추정하고, 미리 만든 레이싱 라인을 따라 달리면서 장애물을 피하고 상대차에 반응한다.

- **대회:** 2027년 1월 17일
- **환경:** Ubuntu 22.04, ROS 2 Humble
- **언어:** 주행 노드는 C++, launch와 보조 도구는 Python
- **메시지:** `f110_msgs`와 ROS 2 표준 메시지
- **시뮬레이터:** 별도 워크스페이스의 [`f1tenth_gym_ros`](https://github.com/f1tenth/f1tenth_gym_ros)
- **차량 제원:** [docs/vehicle/miru_2027.md](docs/vehicle/miru_2027.md)

## 전체 흐름

```mermaid
flowchart LR
  MAP[(트랙 지도)] --> GEN[오프라인 경로 생성기]
  GEN --> GP[Global planning]
  MAP --> LOC[Localization]
  SENSOR[라이다 · odom · IMU] --> LOC
  SENSOR --> PER[Perception]
  LOC -->|"/pf/pose/odom"| GP
  LOC -->|"/pf/pose/odom"| PER
  LOC -->|"/pf/pose/odom"| CTRL
  GP -->|"/global_waypoints"| PER
  GP -->|"/global_waypoints<br/>/car_state/frenet/odom"| LP[Local planning]
  PER -->|"정적 장애물"| LP
  PER -->|"/opp_obs 상대차"| CTRL
  LP -->|"/local_waypoints<br/>/state"| CTRL[Control]
  CTRL -->|"/drive"| CAR[실차 / 시뮬레이터]
```

| 파트 | 하는 일 |
|---|---|
| Localization | 지도와 라이다를 맞춰 차의 현재 위치를 구한다. 기본은 MCL(파티클 필터)이다 |
| Perception | 라이다에서 정적 장애물과 상대차를 찾아 추적한다 |
| Global planning | 지도에서 만든 레이싱 라인을 발행하고, 차의 위치를 라인 기준(Frenet)으로 바꾼다 |
| Local planning | 장애물을 피하는 경로를 만들고, 제어기가 따라갈 경로를 고른다 |
| Control | 경로를 조향과 속도 명령으로 바꾸고, 상대차 앞에서 감속한다 |

파트 사이의 좌표계, 토픽, 정지 규칙은 [팀 인터페이스 합의안](인터페이스_통일항목_합의안.md)을 따른다.

## 구조

```text
2027-PNU/
├── bringup/
│   ├── sim/                       # 시뮬레이션 실행 스크립트와 Terminator 레이아웃
│   └── real/                      # 실차 실행 스크립트와 설정
├── resources/
│   ├── maps/<지도 이름>/     # 트랙 지도 (<지도 이름>.png, <지도 이름>.yaml)
│   └── raceline/<경로 이름>/      # 생성한 전역 경로(시뮬용 sim/만 Git에 포함)
├── src/
│   ├── ifac_bringup/              # 시뮬 통합 launch 패키지
│   ├── app/
│   │   ├── localization/          # MCL
│   │   ├── perception/            # 장애물·상대차 검출
│   │   ├── planning/              # 경로 생성기, global/local planning, state machine
│   │   └── control/               # 주행 제어, 조이스틱 주행 모드, 캘리브레이션, 시뮬 상대차
│   ├── rte/                       # f110_msgs 공용 메시지
│   └── tools/                     # 랩 계측, 장애물 지도, rosbag 분석 도구
├── third_party/                   # 외부 소스·라이브러리
├── install_scripts/               # 의존성 설치 스크립트
├── docs/                          # 구조 가이드, 차량 제원, 보고서
└── 인터페이스_통일항목_합의안.md      # 파트 사이의 공통 기준
```

폴더별 역할과 의존 방향은 [구조 가이드](docs/guide/structure.md)를 참고한다.
`ifac_bringup`처럼 `ifac`가 들어간 이름은 가져온 코드의 이름을 그대로 쓰는 것이다.

## 주요 패키지

| 파트 | 패키지 | 역할 | 문서 |
|---|---|---|---|
| Localization | `particle_filter_cpp` | MCL 위치추정. `/pf/pose/odom`, `map → odom` TF, `/map` | [문서](src/app/localization/monte_carlo_localization/docs/particle_filter.md) |
| Perception | `obstacle_detector` | 정적 장애물 `/static_obs`, `/confirmed_static_obs`와 상대차 `/opp_obs` 검출 | [문서](src/app/perception/obstacle_detector/docs/obstacle_detector_node.md) |
| Global planning | `offline_trajectory_generator` | 지도에서 레이싱 라인 생성(ROS 패키지가 아닌 도구) | [문서](src/app/planning/offline_trajectory_generator/README.md) |
| Global planning | `global_planning` | `/global_waypoints` 발행, Frenet 위치 계산 | [문서](src/app/planning/global_planning/docs/global_trajectory_publisher_node.md) |
| Local planning | `local_planning` | 정적 장애물을 피하는 경로 생성, 구간별 속도(lattice) | [문서](src/app/planning/local_planning/docs/local_planning_node.md) |
| Local planning | `state_machine` | 주행 상태(평소·회피·크루즈) 판단, `/state`와 `/local_waypoints` 발행 | [문서](src/app/planning/state_machine/docs/state_machine_node.md) |
| Control | `f1tenth_control` | 조향·속도 제어, 상대차 추종, `/drive` 발행 | [문서](src/app/control/f1tenth_control/README.md) |
| Control | `drive_mode_manager` | 실차 조이스틱의 수동·자율·비상정지 전환 | [문서](src/app/control/drive_mode_manager/docs/drive_mode_manager.md) |
| Control | `drive_calibration` | 직진 중립·속도 게인·좌우 조향 게인을 실차로 재서 `vesc.yaml`에 넣을 값을 계산 | [문서](src/app/control/drive_calibration/docs/drive_calibration_node.md) |
| Control | `new_map_con` | 시뮬 상대차 주행, 이전 제어기 | [문서](src/app/control/new_map_con/docs/map_controller_node.md) |
| 공통 | `f110_msgs` | 공용 메시지 | [정의](src/rte/f110_msgs/) |
| 공통 | `ifac_bringup` | 시뮬 통합 launch | [문서](src/ifac_bringup/README.md) |
| 공통 | `lap_referee`, `lap_timer` | 랩 판정과 랩타임 계측 | [문서](src/tools/README.md) |
| 공통 | `rosbag_analyzer` | rosbag을 브라우저에서 자동 분석(ROS 패키지가 아닌 도구) | [문서](src/tools/rosbag_analyzer/README.md) |

`local_planning`은 경로를 만들고 `state_machine`은 상태를 정해 `/local_waypoints`로 내보내므로 **둘을 함께 켠다.**
`state_machine`만 켜면 장애물 회피 없이 전역 경로만 따라간다.

## 빌드

ROS 2 Humble을 먼저 설치한 뒤 저장소를 받는다. 아래 명령은 zsh 기준이며, bash에서는 `setup.zsh`를
`setup.bash`로 바꾼다.

```bash
git clone https://github.com/2027-RoboRacer/2027-PNU.git ~/2027-PNU
cd ~/2027-PNU
./install_scripts/install_humble_dependencies.sh   # 처음 한 번
```

ROS 패키지를 빌드한다.

```bash
cd ~/2027-PNU
source /opt/ros/humble/setup.zsh
colcon build --symlink-install
source install/setup.zsh
```

전역 경로 생성기는 ROS 패키지가 아니므로 따로 빌드한다.

```bash
cmake -S src/app/planning/offline_trajectory_generator \
  -B src/app/planning/offline_trajectory_generator/build \
  -DCMAKE_BUILD_TYPE=Release
cmake --build src/app/planning/offline_trajectory_generator/build
```

## 전역 경로 생성

전역 경로는 주행 중에 만들지 않는다. 생성기가 지도를 읽어
`resources/raceline/real/<map_name>/global_waypoints.json`을 만들고, `global_planning`이 시작할 때 한 번 읽는다.
시뮬용 경로는 `resources/raceline/sim/<map_name>/`에 따로 두며 저장소에 들어 있으므로, 시뮬만 돌릴 때는 이 단계를 건너뛴다.
폴더 구조와 명령어 전체는 [지도와 전역 경로 가이드](docs/guide/maps_and_racelines.md)에 있다.

저장소 루트에서 실행한다. 다른 트랙이면 세 곳의 `map`을 그 트랙 이름으로 바꾼다.

```bash
src/app/planning/offline_trajectory_generator/bin/generate_global_trajectory \
  --map-yaml resources/maps/map/map.yaml \
  --output-dir resources/raceline/real/map \
  --waypoint-step 0.25 --raceline-smooth-sigma 3 \
  --velocity-limits-csv \
    src/app/planning/offline_trajectory_generator/config/velocity_limits.csv
```

- **`--waypoint-step 0.25 --raceline-smooth-sigma 3`을 빼지 않는다.** 빼면 기본 지도에서 최대 곡률이
  1.2에서 5.5 rad/m로 커져 차가 돌 수 없는 경로가 되고, 로컬 플래너가 장애물 앞에서 멈춘다.
- **목표 속도:** 최대 4.0 m/s가 기본이며 `--max-speed`로 바꾼다.
- **화면에서 조정:** `python3 src/app/planning/offline_trajectory_generator/trajectory_gui.py`
- **시뮬에서 새 지도 쓰기:** `bringup/sim/new_map.py` 하나로 끝난다([사용법](src/ifac_bringup/README.md#새-맵으로-시뮬-돌리기)).
- **새 지도를 추가했을 때:** `resources/maps/<지도 이름>/`에 `<지도 이름>.png`, `<지도 이름>.yaml`을 넣는다.
  시뮬(`simulation_stack.launch.py`)은 이 폴더를 바로 읽고, 실차 launch는 `colcon build`를 다시 해야 읽는다.
- **경로를 바꿨을 때:** `global_planning`을 다시 시작한다.
- **경로를 여러 버전 둘 때:** `--output-dir resources/raceline/real/<버전 이름>`으로 만들고 launch에 `raceline:=<버전 이름>`을 붙인다.
- **실차에 쓰지 않는 경로:** `resources/raceline/sim/` 아래는 목표 속도가 최대 8.7 m/s인 시뮬용 경로다. 실차는 이 폴더를 읽지 않는다.

생성한 경로는 Git에서 제외되므로 차에는 따로 복사한다.

## 시뮬레이션 실행

### 1. 시뮬레이터 지도 맞추기

`f1tenth_gym_ros`의 `config/sim.yaml`에서 `map_path`를 이 저장소의 지도로 바꾼다. 확장자 없이 절대경로로 적는다.

```yaml
map_path: /home/<사용자>/2027-PNU/resources/maps/map/map
map_img_ext: .png
num_agent: 1        # 상대차를 넣으려면 2
```

장애물이 있는 트랙은 [장애물 지도 도구](src/tools/README.md)로 만든 `resources/maps/map_obstacles/map_obstacles`를
쓴다. 이때도 아래 주행 코드의 `map_name`은 `map`이다.

### 2. 실행

**터미널 1: 시뮬레이터**

```bash
source /opt/ros/humble/setup.zsh
source <시뮬레이터 워크스페이스>/install/setup.zsh
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

**터미널 2: 주행 코드**

```bash
cd ~/2027-PNU
source /opt/ros/humble/setup.zsh
source install/setup.zsh
ros2 launch ifac_bringup simulation_stack.launch.py map_name:=map
```

차를 출발선으로 옮긴 뒤 자동으로 출발하므로 초기 위치를 찍지 않아도 된다. 끌 때는 터미널 2, 터미널 1 순서로
`Ctrl+C`를 누른다.

### 3. 자주 쓰는 옵션

터미널 2의 launch 명령 뒤에 붙인다.

| 옵션 | 뜻 |
|---|---|
| `max_speed:=1.5` | 속도 상한. 기본값은 9.0 m/s |
| `with_opponent:=true` | 상대차 추가. `sim.yaml`의 `num_agent: 2`가 필요하다 |
| `raceline:=<폴더 이름>` | 경로 폴더(시뮬은 `resources/raceline/sim/`, 실차는 `resources/raceline/`) 아래 다른 버전의 전역 경로 사용. 기본값은 `<map_name>` |
| `start_control:=false` | 차를 움직이지 않고 토픽만 확인 |

시뮬에서는 검출기와 제어기가 시뮬레이터의 실제 위치를 쓴다. 따라서 시뮬 주행이 성공해도 위치추정이
검증된 것은 아니다.

노드를 창마다 따로 띄우는 Terminator 실행기(`bringup/sim/open_sim.sh`)도 있다. 기본 지도는 `map`이고
`SIM_MAP_NAME`으로 바꾼다.
자세한 내용은 [시뮬레이션 가이드](bringup/sim/README.md)를 참고한다.

## 실차 실행

라이다, VESC, 조이스틱 드라이버(`f1tenth_stack`)와 `base_link → laser` TF는 이 저장소가 아니라 차의
`~/f1tenth_ws`에 있다. 달릴 트랙의 지도와 전역 경로도 먼저 차에 있어야 한다. **저장소의 `map`은 이전 팀의 트랙이므로**
아래 명령의 `map`을 우리 트랙의 지도 이름으로 바꾼다.

각 터미널에서 먼저 환경을 불러온다.

```bash
cd ~/2027-PNU
source /opt/ros/humble/setup.zsh
source ~/f1tenth_ws/install/setup.zsh
source install/setup.zsh
```

터미널마다 하나씩, 위에서부터 실행한다. 장애물 회피 없이 전역 경로만 따라가는 구성이다.

```bash
ros2 launch drive_mode_manager bringup_with_modes.launch.py            # 1. 센서, VESC, 조이스틱
ros2 launch particle_filter_cpp mcl.launch.py map_name:=map            # 2. 위치추정
ros2 launch global_planning global_planning.launch.py map_name:=map    # 3. 전역 경로
ros2 launch state_machine state_machine.launch.py                      # 4. 주행 상태
ros2 launch f1tenth_control control_real.launch.py max_speed:=1.5      # 5. 제어
```

장애물 회피까지 쓰려면 4번 앞에 `ros2 launch local_planning local_planning.launch.py map_name:=map`을 함께 켠다(실차 미검증).
검출기는 위치추정과 같은 지도(`<map_name>.yaml`)를 벽 지도로 읽는다.

| 버튼 | 동작 |
|---|---|
| X | 수동 주행. 비상정지도 이 버튼으로 푼다 |
| A | 자율 주행. 수동 상태에서만 들어간다 |
| B | 비상정지 |

- 켜면 항상 비상정지 상태에서 시작한다. 버튼 번호는 조이스틱 모드에 따라 다르므로 바퀴를 띄운 채 먼저 확인한다.
- 출발 전에 RViz에서 라이다 점과 벽이 겹치는지, `/pf/localization_quality`가 `OK`인지 확인한다.
- IMU의 단위와 방향을 확인하기 전에는 2번에 `scan_match_enabled:=false`를 붙인다.
- `max_speed`를 빼면 제어기의 속도 상한이 9.0 m/s가 된다.
- 새 차에서 측정해야 할 값은 [차량 제원](docs/vehicle/miru_2027.md)과
  [MCL 문서 8장](src/app/localization/monte_carlo_localization/docs/particle_filter.md)에 있다.

지도 만들기와 rosbag 녹화는 [실차 가이드](bringup/real/README.md)를 참고한다. 이 가이드와
`bringup/real/`의 스크립트는 이전 차의 접속 주소와 `~/2026_IFAC` 경로를 쓰므로 그대로 실행하지 않는다.

## 데이터 규칙

| 데이터 | 위치 |
|---|---|
| 지도 | `resources/maps/<지도 이름>/<지도 이름>.png`, `.yaml` |
| 생성한 전역 경로 | `resources/raceline/real/<지도 이름>/` 또는 `resources/raceline/real/<버전 이름>/` (Git 제외) |
| 시뮬용 전역 경로 | `resources/raceline/sim/<지도 이름>/` (Git 포함, 시뮬용 속도) |
| 여러 패키지가 쓰는 외부 코드 | `third_party/` |
| 한 패키지만 쓰는 외부 코드 | 그 패키지의 `vendor/` 또는 `third_party/` |

## 협업 방법

모든 변경은 `integration`에 먼저 합치고, 실차 주행까지 성공한 코드만 `main`에 넣는다.
두 브랜치 모두 직접 푸시하지 않고 PR로 합친다.

| 브랜치 | 역할 | 들어오는 PR |
|---|---|---|
| `main` | 실차 주행까지 성공한 코드 | `integration`에서만 |
| `integration` | 모든 파트의 변경을 모아 실차로 확인하는 코드 | 각자의 작업 브랜치 |

1. **시작:** 최신 `integration`을 받은 뒤 새 브랜치를 만든다. 브랜치 하나에는 한 가지 작업만 담는다.

   ```bash
   git switch integration
   git pull
   git switch -c <브랜치 이름>
   ```

2. **작업:** 자기 브랜치에 자주 커밋하고 푸시한다.
3. **PR 직전:** 그사이 바뀐 `integration`을 자기 브랜치에 합친다. 충돌이 나면 `integration`이 아니라 자기 브랜치에서 해결한다.
   충돌이 없어도 합친 뒤 빌드와 시뮬을 다시 확인한다.

   ```bash
   git fetch origin
   git merge origin/integration
   ```

4. **PR:** 합칠 브랜치(base)를 `integration`으로 고른다. GitHub의 기본값은 `main`이므로 꼭 바꾼다.
   제목 맨 앞에 요청한 사람의 파트를 대괄호로 적는다. AI를 공용으로 쓰면 PR이 모두 같은 계정으로 올라가기
   때문이다. `[Localization]`, `[Perception]`, `[Global Planning]`, `[Local Planning]`, `[Control]` 중 하나를 쓴다.
   예: `[Localization] MCL 초기 위치 검증 추가`
   AI는 채팅 제목을 보고 파트를 판단하고, 그래도 모르면 PR을 올리기 전에 물어본다.

   본문에는 바꾼 것, 이유, 확인한 방법을 적는다. 필요한 승인을 받고 자동 검사를 통과하면 병합한다.
   승인 뒤에 새로 푸시하면 승인이 취소되므로 다시 받아야 한다.

5. **자동 검사:** PR을 올리거나 새로 푸시하면, 그리고 `integration`이나 `main`에 병합되면 GitHub가
   ROS 2 Humble에서 전체 빌드와 단위 테스트를 돌린다.
   PR 아래쪽 `build-and-test`가 빨간색이면 눌러서 실패한 단계를 보고 고친다.
   원래 실패하던 테스트는 [목록](.github/known_test_failures.txt)에 있어 검사를 막지 않는다. 그 테스트를 고쳤으면
   목록에서 지운다. 시뮬과 실차 주행은 검사하지 않으므로 따로 확인한다.

6. **`main`에 넣기:** `integration`의 코드로 실차 주행에 성공하면 `integration`에서 `main`으로 PR을 올린다.
   본문에 주행한 커밋과 결과를 적는다. 주행한 뒤 `integration`에 들어온 커밋이 있으면 그 코드로 다시 주행한다.
   팀원 2명이 승인하면 "Create a merge commit"으로 병합한다. squash나 rebase로 병합하면 두 브랜치의 기록이 갈라진다.

다른 파트에 영향을 주는 토픽, 좌표계, 정지 규칙을 바꿀 때는
[인터페이스 합의안](인터페이스_통일항목_합의안.md)도 같은 PR에서 고친다.

AI 도구(Claude, Codex 등)가 따를 규칙은 [AGENTS.md](AGENTS.md)에 있다. 규칙을 바꿀 때는 이 파일만 고친다.

## 코드 출처와 우리 팀의 변경

이 저장소는 멘토 팀의 2026 IFAC F1TENTH 코드를 커밋 기록까지 그대로 가져와 그 위에서 개발한다.
**2026년 12월 27일 이후의 커밋이 우리 팀의 작업이다.** 그 전의 커밋과 문서에 있는 실차 측정값, 주행 기록은
이전 팀과 이전 차의 것이다.

| 파트 | 우리 팀이 바꾼 것 |
|---|---|
| Localization | 위치추정을 Kinematic-ICP에서 MCL로 교체하고 Kinematic-ICP 코드는 삭제 |
| Perception | 느린 상대차 검출, 가려졌다 나타난 상대차의 ID 유지와 빠른 재검출, 박스를 상대차로 착각하는 문제 개선 |
| Global planning | 차의 조향 한계를 지키는 경로 생성 방식(`--optimizer feasible`)과 장애물 지도 추가 |
| Local planning | `local_planning` 추가, 시뮬 정적 장애물 충돌 수정, 벽 검사에 실측 차체 위치 반영 |
| Control | 조이스틱 주행 모드와 비상정지(`drive_mode_manager`) 추가 |
| 공통 | 새 차의 실측 치수 반영, 시뮬 출발 위치 자동 설정, 팀 인터페이스 합의안 작성 |

- MCL은 [Sangbum-K/IFAC_2026](https://github.com/Sangbum-K/IFAC_2026)에서 가져와 자동 초기화를 더하고
  안전 설정을 바꿨다. 바꾼 내용은 [MCL 문서 7장](src/app/localization/monte_carlo_localization/docs/particle_filter.md)에 있다.
- 외부 라이브러리의 라이선스는 `third_party/`와 각 패키지의 `vendor/`, `third_party/`에 있다.
