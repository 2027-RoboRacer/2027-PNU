# particle_filter_cpp (MCL)

파티클 필터 기반 맵 localization. [Sangbum-K/IFAC_2026](https://github.com/Sangbum-K/IFAC_2026)의
`particle_filter_cpp`(커밋 `acbfa24`, MIT)를 이 저장소에 맞춰 가져왔다.
이 저장소의 유일한 localization이다(Kinematic-ICP는 삭제했다).

```bash
colcon build --packages-up-to particle_filter_cpp --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.zsh
ros2 launch particle_filter_cpp mcl.launch.py map_name:=map
# 또는
./bringup/real/run_real.sh mcl
```

새 차에 올리기 전에 문서 §8의 실측 항목을 먼저 확인한다. 자세한 내용은 [docs/particle_filter.md](docs/particle_filter.md) 참고.
