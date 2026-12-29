# ifac_bringup package rules

- This package owns integration launch files only; it must not implement planning or control logic.
- Target ROS 2 Humble and use Python only for ROS launch files.
- Reuse package launch files with `IncludeLaunchDescription` instead of duplicating node parameters.
- Keep simulation and real-vehicle entry points separate and make control startup explicit.
- The gym bridge uses `/ego_racecar/odom`, `ego_racecar/base_link`, and wall time; keep those
  simulation-only overrides in this package instead of changing real-vehicle defaults.
- Simulation startup must place the gym car on the raceline start before anything can drive, and must
  refuse a second stack in the same ROS domain.
- Start exactly one `/local_waypoints` publisher: `lattice_planner` or `state_machine`.
- Document launch order, arguments, and external prerequisites in `README.md`.
