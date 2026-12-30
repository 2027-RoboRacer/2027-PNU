# AGENTS.md

Package-specific rules for `src/app/control/drive_calibration`.

## Scope

- `drive_calibration_node` drives short test runs and recommends `steering_angle_to_servo_offset`,
  `steering_angle_to_servo_gain_left/right`, and `speed_to_erpm_gain`. Nothing in this
  package may write `vesc.yaml`: the user edits it by hand.
- `scripts/calibrate.py` is the interactive front end: it asks for a target, runs the node once in
  `tape_straight`/`tape_steering` mode, asks for the tape measurement, and prints the values. It also
  holds the `vesc.yaml` reader used by the launch file. Driving stays in the C++ node.
- Current servo and ERPM values come from `vesc.yaml` through the launch file. Do not copy them into
  `config/drive_calibration.yaml` or give them defaults in the node.
- It publishes `/drive` directly, so it must not run together with `f1tenth_control`. The node
  refuses to move while another `/drive` publisher exists; keep that check.

## Safety Invariants

- One engagement = one run. With the stock bringup, engaged means the RB deadman is held (`false` on
  `/autonomous_unlock`); if `/drive_mode` has a publisher, that mode decides instead. Do not change
  the joystick or mux configuration from this package.
- Moving requires a confirmed release followed by an engagement: a received non-engaged `/drive_mode`
  message, or a connected but silent deadman topic for `deadman_release_time`. Never start because
  it was already engaged at startup.
- Only a run that already finished measuring may keep its stop phase after disengagement.
- Stop on disengagement, on stale odom/IMU/scan, and on a front obstacle. Discard that run.

## Measurement Rules

- Take yaw rate from the raw IMU, not from `/odom`: `vesc_to_odom` can fall back to a yaw rate
  synthesized from the steering command, which would make the measurement circular.
- Actual steering is `atan(L*kappa) + K_us*a_lat`, the same model as `control_map_node`. Keep
  wheelbase and understeer parameters equal to that node's values.
- Keep the math in `include/drive_calibration/calibration_math.hpp`, free of ROS.

## Files

- Messages: `ackermann_msgs`, `nav_msgs`, `sensor_msgs`, `std_msgs/String`, `std_msgs/Bool` only.
- Parameters: `config/drive_calibration.yaml`. Launch: `launch/drive_calibration.launch.py`.
- Keep `docs/drive_calibration_node.md` (Korean) in sync with behavior.
- Tests: `test/test_calibration_math.cpp`, `test/test_calibrate.py`, and `test/test_virtual_car.py`, which runs the real node
  against a simulated car with known true values.
