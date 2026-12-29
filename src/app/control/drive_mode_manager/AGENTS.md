# drive_mode_manager

Joystick mode gate for cars running the **stock** `f1tenth_stack`. Do not run it together with a
customized stack that already ships its own `drive_mode_manager`.

- Runtime: C++ (`src/drive_mode_manager_node.cpp`). Messages: ackermann_msgs, sensor_msgs, std_msgs.
- Parameters: `config/drive_mode_manager.yaml`. Mux override: `config/mux.yaml`.
- Launch: `launch/bringup_with_modes.launch.py` (includes the stock bringup; replaces `f110`).
- Keep these safety rules: start in estop; stale `/joy` latches estop; estop exits only to manual;
  never publish speed and brake at the same time; all drive commands pass through this node.
- `/drive_mode` strings (`estop`/`manual`/`autonomous`) are consumed by `f1tenth_control`.
- Keep `docs/drive_mode_manager.md` (Korean) in sync.
