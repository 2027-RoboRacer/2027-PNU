# 지도와 전역 경로 가이드

지도와 전역 경로(raceline)를 어디에 두고, 어떻게 만들고, 어떻게 불러오는지 정리한 문서다.
모든 명령은 저장소 루트에서 실행한다.

## 0. 먼저 읽기: 바뀐 것과 받은 뒤 할 일

### 받은 뒤 할 일

```bash
git pull
rm -rf build/kinematic_localization install/kinematic_localization   # 지운 패키지의 빌드 흔적
colcon build --packages-up-to ifac_bringup --cmake-args -DCMAKE_BUILD_TYPE=Release
bringup/sim/new_map.py map        # 시뮬레이터 sim.yaml의 지도 경로를 새 위치로 맞춘다
```

실차용 지도와 경로를 따로 갖고 있었다면 새 위치로 옮긴다(3, 4절). 젯슨도 같은 순서로 한다.

### 바뀐 것 요약

| 항목 | 이전 | 지금 |
|---|---|---|
| 지도 위치 | 패키지별 폴더 여러 곳 | `resources/maps/maps/<이름>/<이름>.png`, `.yaml` 한 곳 |
| 시뮬용 경로 | `resources/raceline/sim_fast/<이름>/` | `resources/raceline/sim_raceline/<이름>_raceline/` |
| 실차용 경로 | `resources/raceline/<이름>/` | `resources/raceline/<이름>_raceline/` |
| 경로 버전 고르기 | 없음 | launch 인자 `raceline:=<폴더 이름>`, 실차 스크립트는 `F1_RACELINE` |
| 위치추정 | MCL(기본) 또는 Kinematic-ICP | MCL만. `kinematic_localization` 패키지 삭제 |
| 검출기 벽 지도 | `map_kissmap_render.yaml` 고정 | 위치추정과 같은 지도. `lattice_planner.launch.py`에 `map_name` 인자 추가 |

### 없어진 인자와 옵션

아래를 스크립트나 alias에 써 두었다면 지운다. 남겨 두면 launch가 오류로 멈추거나 무시된다.

| 없어진 것 | 대신 |
|---|---|
| `simulation_stack.launch.py`의 `localization:=kicp`, `localization_match_distance:=` | 없음 (항상 MCL) |
| `F1_LOCALIZATION=kicp` (`run_real.sh`, `bringup/sim/run.sh`) | 없음 (항상 MCL) |
| `ros2 launch kinematic_localization ...`, `pgm_to_kissmap.py`, `.kissmap` 파일 | 없음. 지도는 `.png`와 `.yaml`만 있으면 된다 |
| 검출기 시뮬 테스트 `run_sim.py --localization` | 없음 |
| 경로 생성기 `forza_common.py`의 `--map-kissmap`, `--kissmap-*` | `--map-yaml` |
| `resources/maps/new_map_con/base_track.*` | `new_map_con` 기본 CSV는 `resources/raceline/sim_raceline/map_raceline/global_waypoints.csv` |
| `third_party`의 `kinematic-icp`, `kiss-icp`, `sophus`, `robin-map` | 없음 (Kinematic-ICP 전용이었다) |

### 명령어가 바뀐 곳

| 하는 일 | 이전 | 지금 |
|---|---|---|
| 경로 생성기의 지도 인자 | `--map-yaml resources/maps/kinematic_localization/map.yaml` | `--map-yaml resources/maps/maps/map/map.yaml` |
| 경로 생성기의 출력 폴더 | `--output-dir resources/raceline/map` | 생략하면 `resources/raceline/map_raceline` |
| 시뮬레이터 `sim.yaml`의 `map_path` | `.../resources/maps/kinematic_localization/map` | `.../resources/maps/maps/map/map` (`new_map.py`가 고쳐 준다) |
| 지도 추가 후 빌드 | `particle_filter_cpp`, `kinematic_localization` | `particle_filter_cpp`만 |
| 시뮬 기본 지도 (`SIM_MAP_NAME`) | `ifac_track` | `map` |

실행 명령 자체(`ros2 launch ifac_bringup simulation_stack.launch.py map_name:=map`)는 그대로다.

## 1. 폴더 구조

```text
resources/
├── maps/maps/
│   ├── map/
│   │   ├── map.png
│   │   └── map.yaml
│   └── Spielberg_map/
│       ├── Spielberg_map.png
│       └── Spielberg_map.yaml
└── raceline/
    ├── sim_raceline/            # 시뮬용 경로 (Git 포함, 실차는 읽지 않음)
    │   └── map_raceline/
    │       ├── centerline.csv
    │       ├── global_waypoints.csv
    │       ├── global_waypoints.json
    │       └── metadata.json
    └── <경로 이름>/             # 실차용 경로 (Git 제외, 트랙에서 직접 생성)
```

규칙은 두 가지다.

1. **지도:** `resources/maps/maps/<지도 이름>/` 폴더 하나에 `<지도 이름>.png`와 `<지도 이름>.yaml`을 넣는다.
   폴더 이름, 두 파일 이름, yaml 안의 `image:` 값이 모두 같은 이름이어야 한다.
2. **전역 경로:** 폴더 하나가 경로 한 버전이다. 시뮬용은 `resources/raceline/sim_raceline/<경로 이름>/`,
   실차용은 `resources/raceline/<경로 이름>/`에 둔다. 시뮬용 경로는 속도가 빨라서 실차가 실수로 읽지 않게 나눴다.
   기본 경로 이름은 `<지도 이름>_raceline`이다. 같은 지도에 다른 버전을 두려면 폴더 이름만 다르게 만든다.

실행할 때는 `map_name`으로 지도를, `raceline`으로 경로 버전을 고른다. `raceline`을 생략하면
`<map_name>_raceline`을 읽는다.

## 2. 바뀐 경로 한눈에 보기

| 내용 | 이전 | 지금 |
|---|---|---|
| 기본 지도 | `resources/maps/kinematic_localization/map.{png,yaml}` | `resources/maps/maps/map/map.{png,yaml}` |
| Spielberg 지도 | `resources/maps/spielberg_gen/Spielberg_map.{png,yaml}` | `resources/maps/maps/Spielberg_map/Spielberg_map.{png,yaml}` |
| 기본 지도의 전역 경로 | `resources/raceline/sim_fast/map/` | `resources/raceline/sim_raceline/map_raceline/` |
| 생성기 기본 출력 폴더 | `resources/raceline/<지도 이름>/` | `resources/raceline/<지도 이름>_raceline/` |
| `new_map.py`가 만드는 지도 | `resources/raceline/sim_fast/<이름>/map.{png,yaml}` | `resources/maps/maps/<이름>/<이름>.{png,yaml}` |
| `new_map.py`가 만드는 경로 | `resources/raceline/sim_fast/<이름>/` | `resources/raceline/sim_raceline/<이름>_raceline/` |
| 검출기 벽 지도 | `map_kissmap_render.yaml` (고정) | 위치추정과 같은 `<지도 이름>.yaml` |
| 장애물 지도 도구 출력 | `resources/maps/kinematic_localization/map_obstacles.*` | `resources/maps/maps/map_obstacles/map_obstacles.*` |

지운 것: `resources/maps/` 아래의 `kinematic_localization/`, `monte_carlo_localization/`, `new_map_con/`,
`spielberg_gen/`, `README.md`와 `resources/raceline/sim_fast/`. 지운 파일은 Git 기록에 남아 있다.

## 3. 새 지도 넣기

SLAM으로 만든 지도가 `~/slam_toolbox/mytrack.yaml`, `mytrack.png`라고 하자.

### 3.1 시뮬에서 쓸 때: `new_map.py` 하나로 끝낸다

```bash
export F1SIM_WS=~/f1tenth_sim                           # 시뮬레이터 폴더. 기본값은 ~/sim_ws
bringup/sim/new_map.py mytrack ~/slam_toolbox/mytrack.yaml
```

이 명령이 하는 일은 다음과 같다.

1. 지도를 `resources/maps/maps/mytrack/mytrack.png`, `mytrack.yaml`로 복사한다(PGM, JPG는 PNG로 바꾼다).
2. 시뮬용 전역 경로를 `resources/raceline/sim_raceline/mytrack_raceline/`에 만든다.
3. 시뮬레이터 `sim.yaml`의 지도와 출발 위치를 이 지도로 바꾼다.

미리 생성기를 빌드해 둬야 한다(4.1절).

### 3.2 손으로 넣을 때

```bash
mkdir -p resources/maps/maps/mytrack
cp ~/slam_toolbox/mytrack.png ~/slam_toolbox/mytrack.yaml resources/maps/maps/mytrack/
```

yaml의 `image:`가 `mytrack.png`인지 확인한다. 이미 넣어 둔 지도의 경로만 만들려면 지도 이름만 준다.

```bash
bringup/sim/new_map.py Spielberg_map        # 경로가 없으면 Spielberg_map_raceline을 만든다
```

### 3.3 다시 빌드해야 하는 경우

| 실행 방법 | 지도를 읽는 곳 | 지도 추가 후 `colcon build` |
|---|---|---|
| `simulation_stack.launch.py` | `resources/maps/maps/` (소스) | 필요 없음 |
| `mcl.launch.py`, `lattice_planner.launch.py`를 따로 실행 (실차, `open_sim.sh`) | 설치된 패키지 share의 `maps/` | **필요** |

전역 경로는 어느 경우에도 소스 폴더(`resources/raceline/`)에서 바로 읽으므로 빌드가 필요 없다.

```bash
colcon build --packages-select particle_filter_cpp
```

## 4. 전역 경로 만들기

### 4.1 생성기 빌드 (처음 한 번)

```bash
cmake -S src/app/planning/offline_trajectory_generator \
  -B src/app/planning/offline_trajectory_generator/build \
  -DCMAKE_BUILD_TYPE=Release
cmake --build src/app/planning/offline_trajectory_generator/build
```

### 4.2 명령줄로 만들기

이전 명령:

```bash
src/app/planning/offline_trajectory_generator/bin/generate_global_trajectory \
  --map-yaml resources/maps/kinematic_localization/map.yaml \
  --output-dir resources/raceline/map \
  --waypoint-step 0.25 --raceline-smooth-sigma 3 \
  --velocity-limits-csv src/app/planning/offline_trajectory_generator/config/velocity_limits.csv
```

지금 명령:

```bash
src/app/planning/offline_trajectory_generator/bin/generate_global_trajectory \
  --map-yaml resources/maps/maps/map/map.yaml \
  --output-dir resources/raceline/map_raceline \
  --waypoint-step 0.25 --raceline-smooth-sigma 3 \
  --velocity-limits-csv src/app/planning/offline_trajectory_generator/config/velocity_limits.csv
```

- `--output-dir`을 생략하면 `resources/raceline/<지도 이름>_raceline/`에 만든다(실차가 읽는 위치).
- 시뮬용으로 만들 때는 `--output-dir resources/raceline/sim_raceline/<경로 이름>`을 주거나 `new_map.py`를 쓴다.
- `--waypoint-step 0.25 --raceline-smooth-sigma 3`은 빼지 않는다. 빼면 차가 돌 수 없는 곡률이 나온다.
- 목표 속도는 `--max-speed`(기본 4.0 m/s), `--min-speed`로 바꾼다.

### 4.3 같은 지도에 여러 버전 만들기

`--output-dir`의 폴더 이름만 다르게 준다. 이름은 자유롭게 정한다.

```bash
src/app/planning/offline_trajectory_generator/bin/generate_global_trajectory \
  --map-yaml resources/maps/maps/map/map.yaml \
  --output-dir resources/raceline/map_slow \
  --waypoint-step 0.25 --raceline-smooth-sigma 3 --max-speed 3 \
  --velocity-limits-csv src/app/planning/offline_trajectory_generator/config/velocity_limits.csv
```

### 4.4 화면에서 만들기

```bash
python3 src/app/planning/offline_trajectory_generator/trajectory_gui.py
```

기본 지도는 `resources/maps/maps/map/map.yaml`이고, Output을 비워 두면 `resources/raceline/<지도 이름>_raceline/`에
저장한다. 다른 버전으로 저장하려면 Output에 `resources/raceline/<버전 이름>`을 적는다.

## 5. 불러와서 실행하기

### 5.1 시뮬레이션

터미널 두 개를 쓴다. gym을 먼저 켜고, RViz 창이 뜬 뒤 스택을 켠다.

```bash
# 터미널 A: 시뮬레이터 지도를 맞추고 gym 실행
bringup/sim/new_map.py map
source ~/sim_ws/install/setup.bash          # 시뮬레이터 폴더는 사람마다 다르다
ros2 launch f1tenth_gym_ros gym_bridge_launch.py

# 터미널 B: 스택 실행
source install/setup.bash
ros2 launch ifac_bringup simulation_stack.launch.py map_name:=map
```

`map_name`과 `raceline`으로 지도와 경로를 고른다.

```bash
# 같은 지도, 다른 버전의 경로 (resources/raceline/sim_raceline/map_slow)
ros2 launch ifac_bringup simulation_stack.launch.py map_name:=map raceline:=map_slow

# 다른 지도 (resources/maps/maps/Spielberg_map, resources/raceline/sim_raceline/Spielberg_map_raceline)
ros2 launch ifac_bringup simulation_stack.launch.py map_name:=Spielberg_map
```

지도를 바꿀 때는 **gym과 스택을 둘 다 끄고** `new_map.py`로 `sim.yaml`을 바꾼 뒤 다시 켠다. gym은 시작할 때만 지도를 읽는다.

```bash
bringup/sim/new_map.py Spielberg_map                  # 전에 넣은 지도로 바꾼다
bringup/sim/new_map.py mytrack --raceline mytrack_v2  # 출발 위치를 다른 버전의 경로에 맞춘다
bringup/sim/new_map.py map                            # 기본 지도로 돌아간다
```

`sim.yaml`을 직접 고칠 때는 확장자 없는 절대경로를 적는다.

```yaml
map_path: /home/<사용자>/2027-PNU/resources/maps/maps/map/map
map_img_ext: .png
```

차가 움직이지 않을 때 확인할 것:

- **gym이 두 개 떠 있지 않은가.** RViz 창이 둘이거나 차가 두 위치를 오가며 깜빡이면 중복이다.
  `pgrep -af gym_bridge`로 확인하고 전부 끈 뒤 하나만 다시 켠다.
- **`new_map.py`의 지도 이름과 `map_name:=`이 같은가.**
- **`sim.yaml`의 `num_agent`.** 혼자 달릴 때는 `1`로 둔다. `2`이면 상대차가 경로 위 20 m 앞에 놓인다.
  `with_opponent:=true`를 주지 않으면 launch가 상대차를 세워 두는데, 기본 지도에서는 그 차를 피한 직후
  코너에서 `lattice_planner`가 "통과할 틈이 없음"으로 멈춘 채 못 빠져나오는 경우가 있다.
- **시작 직후 10초쯤 서 있는 것은 정상이다.** 차를 출발점에 놓은 뒤 노드를 2초 간격으로 켠다.

### 5.2 노드를 따로 실행할 때 (실차 포함)

```bash
ros2 launch particle_filter_cpp mcl.launch.py map_name:=mytrack
ros2 launch global_planning global_planning.launch.py map_name:=mytrack                       # mytrack_raceline
ros2 launch global_planning global_planning.launch.py map_name:=mytrack raceline:=mytrack_v2  # 다른 버전
ros2 launch lattice_planner lattice_planner.launch.py map_name:=mytrack
```

- `lattice_planner.launch.py`에 `map_name`이 새로 생겼다. 검출기 벽 지도를 이 이름으로 고른다.
- `bringup/real/run_real.sh`는 `F1_MAP_NAME`(지도)과 `F1_RACELINE`(경로 버전, 생략 가능)을 읽는다.
- `bringup/sim/open_sim.sh`는 `SIM_MAP_NAME`(기본 `map`)을 읽는다.

### 5.3 실차: 지도 만들기부터 주행까지

```bash
# 1) 지도 만들기 (로컬 PC, slam_toolbox)
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false
ros2 run nav2_map_server map_saver_cli -f ~/slam_toolbox/mytrack

# 2) 저장소에 넣기
mkdir -p resources/maps/maps/mytrack
cp ~/slam_toolbox/mytrack.png ~/slam_toolbox/mytrack.yaml resources/maps/maps/mytrack/

# 3) 실차용 경로 만들기 → resources/raceline/mytrack_raceline/
src/app/planning/offline_trajectory_generator/bin/generate_global_trajectory \
  --map-yaml resources/maps/maps/mytrack/mytrack.yaml \
  --waypoint-step 0.25 --raceline-smooth-sigma 3 \
  --velocity-limits-csv src/app/planning/offline_trajectory_generator/config/velocity_limits.csv

# 4) 젯슨으로 복사하고 젯슨에서 빌드 (주소는 차에 맞게 바꾼다)
scp -r resources/maps/maps/mytrack <젯슨>:~/2026_IFAC/resources/maps/maps/
scp -r resources/raceline/mytrack_raceline <젯슨>:~/2026_IFAC/resources/raceline/
#    젯슨에서: colcon build --packages-select particle_filter_cpp

# 5) 주행
F1_MAP_NAME=mytrack bringup/real/run_real.sh mcl
F1_MAP_NAME=mytrack bringup/real/run_real.sh global          # 다른 버전은 F1_RACELINE=<폴더 이름>
```

시뮬과 다른 점은 세 가지다. 경로를 `sim_raceline/` 밖에 만들고, 지도를 넣은 뒤 `particle_filter_cpp`를
다시 빌드해야 하며, 경로 폴더가 Git에 올라가지 않으므로 차로 직접 복사한다.

## 6. 주의할 점

- **`sim_raceline/` 아래 경로는 실차에 쓰지 않는다.** 목표 속도가 최대 8.7 m/s인 시뮬용 경로다. 시뮬
  (`simulation_stack.launch.py`, `bringup/sim/run.sh`, `new_map.py`)만 이 폴더를 읽고, 실차는
  `resources/raceline/<경로 이름>/`을 읽는다. 실차에서는 그 트랙에서 만든 지도와 경로를 쓴다.
- **위치추정은 MCL만 쓴다.** Kinematic-ICP와 `.kissmap`은 삭제했다. 지도는 `.png`와 `.yaml`만 있으면 된다.
- **`resources/raceline/`은 `sim_raceline/`만 Git에 올라간다.** 시뮬용 경로는 저장소를 받으면 바로 쓸 수 있다.
  실차용 경로 폴더는 `.gitignore`로 제외돼 있으므로 각자 만들거나 차로 직접 복사한다.
- **장애물 지도**는 `src/tools/bake_obstacles.py`가 `resources/maps/maps/map_obstacles/`에 만든다. 시뮬레이터
  `map_path`에만 쓰고, 주행 코드의 `map_name`은 장애물 없는 원본 `map`을 그대로 쓴다.
