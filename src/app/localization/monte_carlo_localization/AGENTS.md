# Package-level AGENTS.md for particle_filter_cpp (MCL)

The root `AGENTS.md` applies in full; entries below only add package detail.

- The only localizer in this repository (Kinematic-ICP was removed). It owns `/pf/pose/odom`, the `map -> odom` TF
  and `/map`. `local_planning` reads the detector wall map from this package's installed `share/maps/`.
- `src/mcl_core.*` is ROS-free and unmodified from IFAC_2026@acbfa24. Keep it that way so upstream
  fixes can be compared; put ROS and repository-specific behavior in `particle_filter_node.cpp`.
- Motion comes from the IMU alone: gyro heading and integrated forward acceleration
  (`include/particle_filter_cpp/imu_odometry.hpp`, ROS-free, tested in `test/test_imu_odometry.cpp`). The node
  holds the integrated speed with the accepted LiDAR correction and the stationary hold. `/odom` only times the
  output, covers intervals without IMU data, gates standstill, and fills `twist.linear.x`. There is no toggle. The `map -> odom` TF must stay consistent with the VESC `odom -> base_link` TF.
- All tuning lives in `config/mcl.yaml`. Values that differ from upstream are marked `[2027-PNU]`.
- `sigma_hit` is in map pixels. Rescale it when the map resolution changes.
- Never publish a pose before an initial pose is accepted, and keep an auto-init withheld until
  scan-map quality is OK. Nothing downstream reads `/pf/localization_ready`.
- Maps come from `resources/maps/<name>/<name>.yaml` at build time and are installed to
  `share/particle_filter_cpp/maps/<name>/`. `map_name` selects one; an absolute yaml path is used as-is.
- `third_party/range_libc` is headers only (Apache-2.0); no external checkout is needed.
- Messages: standard types plus `f110_msgs/WpntArray` (auto-init input).
- Launch file: `launch/mcl.launch.py`. Node document: `docs/particle_filter.md` (Korean).
