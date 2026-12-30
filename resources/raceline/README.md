# Raceline bundles

`offline_trajectory_generator`가 다음 위치에 맵별 결과를 만든다.

```text
resources/raceline/<map_name>/
├── global_waypoints.json
├── global_waypoints.csv
├── centerline.csv
└── metadata.json
```

`global_planning`은 기동할 때 같은 디렉터리의 `global_waypoints.json`을 읽는다. 생성물은 크기가
커지고 맵마다 달라질 수 있어 Git에서 제외하며 이 README만 추적한다.

시뮬용 새 맵은 `bringup/sim/new_map.py`가 `sim_fast/<이름>/`에 맵과 함께 만든다.

예외로 `sim_fast/map`은 Git에 포함한다. `simulation_stack.launch.py`의 기본 라인이며 목표 속도가 최대
8.7 m/s이므로 **실차에 쓰지 않는다.** 다시 만들 때는 저장소 루트에서 실행한다.

```bash
src/app/planning/offline_trajectory_generator/bin/generate_global_trajectory \
  --map-yaml resources/maps/kinematic_localization/map.yaml \
  --output-dir resources/raceline/sim_fast/map \
  --waypoint-step 0.25 --raceline-smooth-sigma 3 --max-speed 9 --min-speed 2 \
  --velocity-limits-csv \
    src/app/planning/offline_trajectory_generator/config/velocity_limits.csv
```
