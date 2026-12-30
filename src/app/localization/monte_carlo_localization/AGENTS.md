# Package-level AGENTS.md for particle_filter_cpp (MCL)

The root `AGENTS.md` applies in full; entries below only add package detail.

- Default localizer; `kinematic_localization` is the alternative (`F1_LOCALIZATION=kicp`). Never launch both: they share
  `/pf/pose/odom` and the `map -> odom` TF.
- `src/mcl_core.*` is ROS-free and unmodified from IFAC_2026@acbfa24. Keep it that way so upstream
  fixes can be compared; put ROS and repository-specific behavior in `particle_filter_node.cpp`.
- All tuning lives in `config/mcl.yaml`. Values that differ from upstream are marked `[2027-PNU]`.
- `use_scan_center_time` assumes `/scan` is stamped at the first ray (team agreement 01-1). Never add the
  center offset in the LiDAR driver as well; the shared header must stay at the first ray.
- `sigma_hit` is in map pixels. Rescale it when the map resolution changes.
- Never publish a pose before an initial pose is accepted, and keep an auto-init withheld until
  scan-map quality is OK. Nothing downstream reads `/pf/localization_ready`.
- Maps come from `resources/maps/kinematic_localization/*.yaml` at build time.
- `third_party/range_libc` is headers only (Apache-2.0); no external checkout is needed.
- Messages: standard types plus `f110_msgs/WpntArray` (auto-init input).
- Launch file: `launch/mcl.launch.py`. Node document: `docs/particle_filter.md` (Korean).
