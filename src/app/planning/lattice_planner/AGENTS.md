# lattice_planner package rules

- One C++17 node, `lattice_planner_node`, avoids static obstacles by choosing the lateral offset
  `d(s)` of the ordered `/global_waypoints` samples. Never add Cartesian search that can jump to
  another track branch.
- Keep `lattice_core` ROS-free; the node only converts messages and publishes.
- Opponents (`/opp_obs`) are followed, never overtaken: when one is ahead on the planned path the
  node publishes `STATE_CRUISE` and leaves the path unchanged; `f1tenth_control`'s cruise
  controller owns the speed. CRUISE entry is immediate, exit needs `cruise_exit_cycles` clear
  cycles. Keep `cruise_distance_m` above the cruise controller's `trailing_gap`.
- Replan every cycle. Do not add a latched stop state: a stop must clear as soon as a path exists.
- Margins may shrink when a gap is tight; the vehicle footprint and curvature limit may not.
- It publishes `/local_waypoints` and `/state`, so it must never run together with `state_machine`.
- Messages: `f110_msgs/{WpntArray,ObstacleArray,StateMachine}`, `nav_msgs/{Odometry,Path}` only.
- Tunables live in `config/lattice_planner.yaml` with the same defaults in `Params`; launch file:
  `launch/lattice_planner.launch.py`.
- Add a case to `test/test_lattice_core.cpp` for every avoidance failure found in simulation, and
  keep `docs/lattice_planner_node.md` (Korean) current.
