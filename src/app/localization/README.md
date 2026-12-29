# Localization

`/pf/pose/odom`, `map -> odom` TF, `/map`을 발행하는 패키지가 두 개 있다. 둘을 동시에 켜지 않는다.

- `monte_carlo_localization`(패키지명 `particle_filter_cpp`): 파티클 필터. 기본값이다.
- `kinematic_localization`: Kinematic-ICP. `F1_LOCALIZATION=kicp`로 선택한다.

원본 맵은 `resources/maps/kinematic_localization/`에 있고 빌드 시 각 패키지 share로 설치된다.
