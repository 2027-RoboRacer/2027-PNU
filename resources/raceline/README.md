# Raceline

전역 경로는 버전마다 폴더 하나에 둔다. 폴더 이름이 곧 경로 이름이다.

```text
resources/raceline/
├── sim/<경로 이름>/     # 시뮬용 (Git 포함)
└── real/<경로 이름>/    # 실차용 (Git 제외)
    ├── global_waypoints.json
    ├── global_waypoints.csv
    ├── centerline.csv
    └── metadata.json
```

- 기본 이름은 `<지도 이름>`이다. 같은 지도에 다른 버전을 두려면 폴더 이름만 다르게 만들고
  (`map_safe` 등) launch에 `raceline:=<경로 이름>`을 준다.
- `global_planning`은 기동할 때 이 폴더의 `global_waypoints.json`을 한 번 읽는다.
- **시뮬용 경로는 `sim/<경로 이름>/`에 따로 둔다.** 목표 속도가 최대 8.7 m/s라서 실차에 쓰지 않는다.
  시뮬(`simulation_stack.launch.py`, `bringup/sim/run.sh`, `new_map.py`)만 이 폴더를 읽고, 실차는
  `resources/raceline/real/<경로 이름>/`을 읽는다.
- Git에는 `sim/`만 포함한다. 실차용 경로는 트랙마다 새로 만드는 생성물이라 Git에서 제외한다.

만드는 명령과 불러오는 명령은 [지도와 전역 경로 가이드](../../docs/guide/maps_and_racelines.md)에 있다.
