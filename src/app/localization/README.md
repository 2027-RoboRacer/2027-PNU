# Localization

`/pf/pose/odom`, `map -> odom` TF, `/map`은 `monte_carlo_localization`(패키지명 `particle_filter_cpp`, 파티클 필터)이 발행한다.
위치추정 패키지는 이것 하나다.

원본 맵은 `resources/maps/maps/<지도 이름>/<지도 이름>.yaml`, `.png`에 있고 빌드 시 `particle_filter_cpp` share의
`maps/<지도 이름>/`으로 설치된다.
