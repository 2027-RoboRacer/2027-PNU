# lattice_planner package rules

- One C++17 node, `lattice_planner_node`, avoids static obstacles by choosing the lateral offset
  `d(s)` of the ordered `/global_waypoints` samples. Never add Cartesian search that can jump to
  another track branch.
- Keep `lattice_core` ROS-free; the node only converts messages and publishes.
- Replan every cycle. Do not add a latched stop state: a stop must clear as soon as a path exists.
- Margins may shrink when a gap is tight; the vehicle footprint and curvature limit may not.
- It publishes `/local_waypoints` and `/state`, so it must never run together with `state_machine`.
- It owns the CRUISE decision from `/opp_obs`. CRUISE outranks AVOID because the published path is the
  same either way; keep the hold after losing the opponent, or the speed cap is released into it.
- Speed zones (`speed_zone_starts_m`, `speed_zone_<i>` in m/s, 0 = raceline speed) replace the raceline
  speed before every other limit. Never let a zone raise the cornering, obstacle, or stop caps. Boundaries are `s` on one
  raceline: the real and simulator lines differ, so each YAML has its own; update them with the line.
- RViz edits must go through the `speed_zone_<i>` parameters so every editor shows the same value.
- `/static_obs` (unconfirmed) may only lower speed, never change geometry.
- The YAML holds the measured real chassis. The gym footprint is overridden in
  `ifac_bringup/config/sim_lattice_planner.yaml`.
- `lattice_planner.launch.py` also starts `obstacle_detector` with the wall-only reference map.
- Messages: `f110_msgs/{WpntArray,ObstacleArray,StateMachine}`, `nav_msgs/{Odometry,Path}`,
  `visualization_msgs/{MarkerArray,InteractiveMarker*}` (speed-zone display and editing) only.
- Tunables live in `config/lattice_planner.yaml` with the same defaults in `Params`.
- Add a case to `test/test_lattice_core.cpp` for every avoidance failure found in simulation, and
  keep `docs/lattice_planner_node.md` (Korean) current.
