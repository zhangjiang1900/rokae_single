# Repository Instructions

## Project Overview
- `rokae_single` is a ROS 2 Humble workspace for ROKAE/AR5 robot integration.
- Main languages are C++ and Python.
- Important areas include `src/arm`, `src/bridge`, `src/system`, `src/driver`, `src/sim`, and `src/vla`.
- Treat robot motion, hardware drivers, shared memory, VR teleoperation, and VLA execution paths as safety-sensitive.

## Commands
- Source ROS: `source /opt/ros/humble/setup.bash`
- Build core robot stack:
  `colcon build --packages-up-to rokae_arm bridge system driver --allow-overriding arm_common bridge_common camera_common chassis_common gripper_common io_common remote_common system_common task_common vision_common wheel_utils`
- Build calibration when needed: `colcon build --packages-select hand_eye_calibrate`
- Run bridge after setup: `export WHEEL_CONFIG_HOME=/home/zj/rokae_single/src && ros2 run bridge bridge_node`
- Prefer focused package builds/tests over full workspace builds unless the change crosses package boundaries.

## Coding Rules
- Preserve existing ROS 2 package boundaries and naming conventions.
- Prefer minimal diffs and targeted fixes.
- Do not change hardware limits, robot safety behavior, shared-memory layouts, message contracts, or VLA action semantics without explicit confirmation.
- Do not remove or rewrite SDK/vendor files unless the task explicitly targets them.
- Add or update focused tests when behavior changes.
- Work with the current dirty tree; do not revert unrelated user changes.

## Long Task Protocol
For long-running Codex work:
1. Use `docs/agent-plans/<task-name>.md` as the task ledger.
2. Keep the ledger current after every milestone.
3. Record decisions, files changed, validation commands, and results.
4. Before `/compact`, `/resume`, branch switches, or handoff, update the ledger.
5. On resume, read `AGENTS.md`, the ledger, and `git diff` before changing files.
6. If external library/framework details matter, use MCP or official docs instead of guessing.
