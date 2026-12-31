# Planning

- `offline_trajectory_generator`: 맵에서 전역 레이스라인을 생성한다.
- `global_planning`: 생성된 경로를 발행하고 Frenet 상태를 계산한다.
- `local_planning`: 정적 장애물을 피해 주행할 경로를 계산한다.
- `lattice_planner`: `local_planning` + `state_machine` 대신 쓰는 단순한 회피 플래너(시뮬 기본값).
- `state_machine`: 주행 상태와 최종 `/local_waypoints`를 선택한다.

오프라인 생성 결과의 공용 위치는 `resources/raceline/<map_name>_raceline/`이다(다른 버전은 폴더 이름만 다르게 둔다).
