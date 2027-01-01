# AGENTS.md
State machine package rules. These instructions apply to `src/app/planning/state_machine`.

## Package Scope

- Keep this package focused on behavior-state decisions and final waypoint-source selection.
- `state_machine_node` publishes `f110_msgs/msg/StateMachine`, the selected
  `f110_msgs/msg/WpntArray`, and its `nav_msgs/msg/Path` visualization mirror.
- `state_machine_node` consumes `/car_state/frenet/odom`, `/global_waypoints`,
  `/avoid_waypoints`, and `/opp_obs`; it must not subscribe to `/scan`.
- This package is the only publisher of `/state` and `/local_waypoints`. Run it together with
  `local_planning`; alone it follows the global line with no obstacle avoidance.
- Do not reintroduce a separate state-subscriber waypoint relay. State decisions and waypoint
  selection must use the same cached inputs and validity rules in this node.

## Package Layout

- Public node declarations live in `include/state_machine/`.
- C++ node implementations live in `src/`.
- Runtime parameters live in `config/state_machine.yaml`.
- Launch entrypoints live in `launch/`.
- Node documentation lives in `docs/state_machine_node.md`, the repo `README.md`, and this `AGENTS.md`.

## Runtime Code

- Runtime code must be C++ for ROS 2 Humble.
- Use existing `f110_msgs` message types for project-specific interfaces.
- While `local_planning` runs, its path (`/avoid_waypoints`, a full loop with speeds) is forwarded in every
  state as soon as it arrives. Never replace it with the global line: that would drop the avoidance, the
  speed zones and the stop. If it goes stale (`avoid_path_timeout_sec`) or never arrives although a publisher
  exists, publish nothing so control stops safely. Use the global line only when no planner exists.
- State priority is CRUISE, AVOID, GLOBAL. CRUISE only adds a speed cap, so avoidance continues under it.
  AVOID is simply `ot_line != handoff_ot_line` on the latest planner path.
  - GLOBAL enters CRUISE on THIS node's probabilistic interference predicate over a fresh
    `/opp_obs` (lateral position/velocity plus their covariances, CV-propagated over
    `interference_horizon_sec`), gated by a `p_on`/`p_off` Schmitt trigger and an `is_visible`
    entry gate. The detector's own `is_interfering` field is NOT consumed (different topic/
    threshold than this node's own judgment).
  - 🔴 **2026-08-25: the entry condition is an OR of two independent paths, not a product.**
    Earlier the same day `interferenceProbability()` was changed from `p_lat(t) * p_long(t)` to
    `p_lat(t)` only (longitudinal factor dropped entirely). Later that day, by user request, the
    longitudinal path was restored as a *separate* OR'd condition rather than re-multiplied in:
    `evaluate_probabilistic_interference()` now computes both `interferenceProbability()` (lateral
    corridor-overlap probability, unchanged formula) and `longitudinalGapMeters()` (raw wrapped
    gap from ego's front bumper to the opponent's center — a hard distance, not a probability),
    and triggers CRUISE when **either** `longitudinal_gap_m <= interference_distance_m` **or**
    `p_lat >= interference_p_on`. Both paths still require the shared front-half-lap gate
    (opponent ahead, within half the track). `interference_distance_m` and
    `interference_ego_front_offset_m` are therefore live again (`interference_distance_m: 4.0`,
    i.e. 4 m). Because it's OR rather than AND/product, a wide `interference_lateral_margin_m`
    (see its own guard-rail comment in `config/state_machine.yaml` — real-data sweep found
    `>= 0.40` triples a different-lane false-positive rate) independently controls how easily the
    lateral path alone fires, regardless of `interference_distance_m`.
  - `interference_distance_m` should stay >= `f1tenth_control`'s effective `desired_gap`
    (2026-08-21 decision: entering CRUISE at the distance threshold and settling to a smaller
    `trailing_gap` avoids a stop/re-accelerate limit cycle at the target gap — see
    `cruise_controller.hpp`'s `desiredGap()` comment). At `interference_distance_m: 4.0` this still
    needs `trailing_gap` in `f1tenth_control` config to stay comfortably under 4 m.
  - CRUISE is released when neither OR'd condition holds — i.e.
    `longitudinal_gap_m > interference_distance_m` AND `p_lat <= interference_p_off` — or on
    empty/stale `/opp_obs`.
  - CRUISE exit needs `cruise_exit_min_hits` clear votes in the last `cruise_exit_window_size` evaluations
    (30/30 at 20 Hz = 1.5 s with no interference). Releasing early lifts the speed cap into an opponent
    that is only briefly hidden. Entry is instant.
- When following the global line, publish the full validated array; only `header.stamp` changes.
- Keep refinements (dynamic obstacle prediction, score-based hysteresis) as TODOs.

## Parameters, Launch, Docs

- All topic names, frame names, publish rates, stale/diagnostic timeouts, hold durations, and
  default states must be parameters with YAML defaults. `test/test_params_match_code.py` enforces
  that declared parameters and `config/state_machine.yaml` keys match exactly in both directions.
- Keep `launch/state_machine.launch.py` loading `config/state_machine.yaml`.
- Keep Korean operational documentation in `docs/state_machine_node.md` current, including both
  state and selected-waypoint interfaces.
- Update this `AGENTS.md` (and `README.md` if run/launch changes) when changing node behavior, topics, parameters, or launch usage.
