# AGENTS.md

This file defines the working rules for AI coding agents in this repository. These rules apply to the entire repository unless a more specific `AGENTS.md` exists in a subdirectory.

## Project Context

- This is the 2027 RoboRacer PNU team's stack, built on an imported 2026 IFAC codebase. Commits from 2026-12-27 onward are this team's work.
- Measurements, tuning notes, and driving logs from before that date describe a different car. Do not treat them as valid for the current car.
- Current vehicle dimensions: `docs/vehicle/miru_2027.md`. Do not guess values listed there as unmeasured; ask the user to measure them.
- Frames, shared topics, and stop behavior between parts: `인터페이스_통일항목_합의안.md`.
- Paths such as `~/2026_IFAC` or `/home/parkm/2026_IFAC` in older documents mean this repository's root.

## Communication

- All user-facing replies must be written in Korean unless the user explicitly requests another language.
- Keep repository guidance in English when practical to reduce token usage and make agent instructions compact.

## Git Collaboration

- `integration` is where all work is merged and tested on the car. `main` holds only code that has driven successfully on the real car.
- Never commit or push directly to `main` or `integration`. Never force-push a shared branch.
- Before starting new work, run `git switch integration && git pull`, then create a new branch. If there are uncommitted changes, stop and ask the user first.
- Keep one topic per branch. Commit and push to that branch regularly.
- Before opening a PR:
  1. Run `git fetch origin`, then check `git log --oneline HEAD..origin/integration`. If it prints nothing, the branch is already up to date.
  2. Otherwise run `git merge origin/integration` on the branch, even when no conflict is expected.
  3. If there are conflicts, resolve them on the branch, never on `integration`. When both sides changed the same behavior or another part's code is involved, show the user both versions and ask before choosing.
  4. Build and run the related tests or the simulation again after merging, then push. Report anything that was not checked.
- Open work PRs against `integration` by setting the base explicitly; GitHub defaults to `main`.
- Open a PR to `main` only from `integration`, and only when the user confirms that code drove successfully on the real car. Write the tested commit in the description. If `integration` has newer commits than the tested one, tell the user first. Merge it with a merge commit, not squash or rebase.
- Start every PR title with the part of the person who asked for the work, in brackets: `[Localization]`, `[Perception]`, `[Global Planning]`, `[Local Planning]`, or `[Control]`. Example: `[Localization] MCL 초기 위치 검증 추가`. The team shares one AI account, so the PR author does not show who did the work. Judge the part from the chat or thread title first. If it is still unclear, ask the user before opening the PR.
- In the PR description, write in Korean what changed, why, how it was checked, and which other parts it affects.
- If the PR changes topics, frames, or stop behavior shared between parts, update `인터페이스_통일항목_합의안.md` in the same PR.
- If `integration` changes after the PR is opened and GitHub reports a conflict, repeat the steps above. New pushes dismiss existing approvals, so tell the user to request review again.
- Do not merge a PR unless the user asks. `main` requires two approvals.

## Simplicity (KISS)

- Keep It Simple, Stupid: always prefer the simplest solution that correctly solves the problem.
- Make minimal, focused changes; avoid speculative abstractions, extra configurability, or features not requested.
- Three similar lines are better than a premature abstraction.

## Target Environment

- Target platform: ROS 2 Humble.
- New ROS 2 runtime code must be written in C++.
- Use Python only where ROS 2 conventionally requires it, such as `launch.py` files or build/config helper scripts.
- Shells, aliases, and workspace paths differ per team member. Check the user's machine instead of assuming them.

## Message Policy

- Prefer existing `f110_msgs` message types for inter-node communication.
- Prefer ROS 2 standard types (`std_msgs`, `nav_msgs`, `sensor_msgs`, `ackermann_msgs`, etc.) when one is sufficient.
- Before creating a new message type, first verify that the requirement cannot be cleanly represented with either.

## Parameter Policy

- Check every hard-coded value before adding it to source code.
- Move configurable values into YAML parameter files whenever practical.
- Configurable values include topic names, frame names, loop rates, thresholds, gains, file paths, modes, algorithm tuning values, and feature toggles.
- Nodes that require parameters must provide a matching YAML parameter file.
- Declare parameters and safe defaults clearly in the C++ node, while keeping operational values adjustable through YAML.

## Launch Policy

- Any node that requires parameters must provide a `launch.py` file.
- The `launch.py` file must load the matching YAML parameter file.
- Ensure `CMakeLists.txt` installs launch files and parameter files so the node can run with:
  `ros2 launch <package> <launch_file>.py`

## Node-Level AGENTS.md Policy

- Whenever creating a new node, create a node-level or package-level `AGENTS.md` in the most relevant directory for that node.
- Whenever modifying an existing node, check for the nearest applicable `AGENTS.md`. If it is missing, create one. If it exists but is outdated, update it.
- Node-level `AGENTS.md` files must describe the node-specific rules, package layout, message choices, parameter files, launch files, and documentation expectations.
- Node-level instructions may add constraints, but must not weaken or contradict this root `AGENTS.md`.
- Always follow the closest applicable `AGENTS.md` before editing a node.

## Node Documentation

- When adding a new node or significantly changing an existing node, write or update Markdown documentation inside the relevant package.
- The document must include:
  - Node purpose
  - Operating principle
  - Subscribed topics and published topics
  - Message types
  - Main parameters and YAML file location
  - How to run the node
  - `ros2 launch` example
- Use a clear filename that includes the node name, such as `docs/<node_name>.md`, unless the package already has a better local convention. Make sure to write documents step-by-step using Korean.

## Implementation Checklist

Before finishing any ROS 2 node change, verify:

- Runtime code is implemented in C++.
- `f110_msgs` or ROS 2 standard types were preferred for message usage.
- Configurable values were moved to YAML where practical.
- Nodes requiring parameters include a `launch.py` file.
- `CMakeLists.txt` installs binaries, launch files, parameter files, and documentation as needed.
- The nearest node-level or package-level `AGENTS.md` exists and is current.
- Node Markdown documentation explains operation and execution.
- The implemented code was built and run after completion.
- Runtime behavior was checked, and any launch/build/runtime issues were debugged before reporting completion.

## Running the Simulation

- Follow the simulation section of the root `README.md`. Do not copy the full procedure here.
- The simulator workspace path differs per machine. Find it on the user's machine or ask; do not assume a path.
- With the simulator running, build, source the workspace, and check changes with:
  `ros2 launch ifac_bringup simulation_stack.launch.py map_name:=map`
- The local planner is `local_planning` (lattice, node `lattice_planner_node`) in both the simulator and the real car. The previous p3 planner is only in git history.
- When launching `local_planning` or `obstacle_detector` alone in the simulator, always pass `simulator:=true`. The default is for the real car.
- Never run two localizers at the same time. They publish the same topics.
- Run `local_planning` and `state_machine` together: the planner makes the path (`/avoid_waypoints`), and `state_machine` decides `/state` and publishes `/local_waypoints`. `state_machine` alone follows the global line with no obstacle avoidance.
- The detector and controller use ground-truth pose in the simulator, so a successful simulation run does not validate localization.
