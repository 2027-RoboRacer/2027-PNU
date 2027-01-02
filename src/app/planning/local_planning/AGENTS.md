# local_planning package rules

- One C++17 node, `lattice_planner_node`, avoids static obstacles by choosing the lateral offset
  `d(s)` of the ordered `/global_waypoints` samples. Never add Cartesian search that can jump to
  another track branch.
- Keep `lattice_core` ROS-free; the node only converts messages and publishes.
- Replan every cycle. Do not add a latched stop state: a stop must clear as soon as a path exists.
- Margins may shrink when a gap is tight; the vehicle footprint and curvature limit may not.
- Starting outside the track width must not stop the car: rejoin at `rejoin_speed_mps` with a wall
  allowance that only shrinks. Obstacle and curvature checks stay on while rejoining.
- It only publishes the path on `/avoid_waypoints`. `state_machine` decides `/state` and forwards the path
  to `/local_waypoints`. `ot_line` is `lattice_avoid` while avoiding, else `raceline_global_handoff`.
- Speed zones (`speed_zone_<i>` in m/s, 0 = raceline speed) replace the raceline speed before every other
  limit. Never let a zone raise the cornering, obstacle, or stop caps. Zones are split evenly from the
  received path length (`speed_zone_length_m`), so saved indices belong to one raceline.
- RViz edits must go through the `speed_zone_<i>` parameters so every editor shows the same value.
- `/static_obs` (unconfirmed) may only lower speed, never change geometry.
- The YAML holds the measured real chassis. The gym footprint is overridden in
  `ifac_bringup/config/sim_local_planning.yaml`.
- `local_planning.launch.py` also starts `obstacle_detector` with the wall-only reference map.
- Messages: `f110_msgs/{WpntArray,OTWpntArray,ObstacleArray}`, `nav_msgs/Odometry`,
  `visualization_msgs/{MarkerArray,InteractiveMarker*}` (speed-zone display and editing),
  `rviz_2d_overlay_msgs/OverlayText` (current/target speed text) only.
- Tunables live in `config/local_planning.yaml` with the same defaults in `Params`.
- Add a case to `test/test_lattice_core.cpp` for every avoidance failure found in simulation, and
  keep `docs/local_planning_node.md` (Korean) current.
