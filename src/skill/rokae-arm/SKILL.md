---
name: rokae-arm
description: Use when changing or debugging the Rokae single-arm AR5 servo path in /home/zj/rokae_single, especially src/arm/src/rokae_ar5_07.cpp, switchServoMode_vr, switchServoMode_VLA, switchServoMode_RL, _controlThreadFunc_joint, _controlThreadFunc_VLA, _controlThreadFunc_Cas, threadFuncControl, VR/VLA joint servo, RL Cartesian ServoL, shared-memory arm command ownership, or servo period selection.
---

# Rokae Arm

## Purpose

Use this skill before touching the arm-side real-time servo code for Rokae single-arm VR, VLA, or HIL-SERL RL work. The main job is to keep joint ServoJ paths and Cartesian ServoL paths separated, explicitly paired with their switch services, and validated without changing unrelated robot safety behavior.

## Safety Rules

- Treat `src/arm`, shared memory, servo mode switches, VR teleop, VLA replay, and RL actor execution as safety-sensitive.
- Do not change hardware limits, shared-memory layouts, SDK/vendor headers, or `src/system/src/plan/remote_plan_rokae.cpp` unless the user explicitly asks.
- Do not run live robot motion from Codex without explicit user confirmation for that exact run.
- Prefer static tests, focused builds, and code inspection before any hardware test.
- Respect dirty worktrees; never revert unrelated user changes.

## First Read

Before editing arm servo code, inspect:

- `AGENTS.md`
- `docs/agent-plans/my-task.md` if this long-running HIL-SERL task is still active
- `src/arm/src/rokae_ar5_07.h`
- `src/arm/src/rokae_ar5_07.cpp`
- `src/xCoreSDK-v0.7.1.ar_5/example/rt/servol_demo.cpp` when working on Cartesian ServoL
- `src/vla/openpi-client/replay_h5_rokae.py` when changing H5 replay command-space behavior
- `src/reinforcement_learning/hil-serl/serl_robot_infra/rokae_env/rokae_env.py` when changing RL Cartesian writes

## Servo Pairing Map

- `switchServoMode_vr(true)` is the VR/joint ServoJ path. It starts SDK `RtControllerMode::jointPosition`, sets `rt_servo_started_=true`, `rt_joint_servo_active_=true`, `rt_vla_servo_active_=false`, `rt_cartesian_servo_active_=false`, and expects `_controlThreadFunc_joint()` to send `shmArmIn.left_arm_joints` at 8 ms.
- `switchServoMode_VLA(true)` is the VLA/joint ServoJ path. It starts SDK `RtControllerMode::jointPosition`, sets `rt_servo_started_=true`, `rt_joint_servo_active_=false`, `rt_vla_servo_active_=true`, `rt_cartesian_servo_active_=false`, and expects `_controlThreadFunc_VLA()` to send `shmArmIn.left_arm_joints` at 30 Hz.
- `switchServoMode_RL(true)` is the HIL-SERL Cartesian ServoL path. It starts SDK `RtControllerMode::cartesianPosition`, primes the current TCP pose into `shmArmIn.left_arm_cart`, sets `rt_servo_started_=true`, `rt_joint_servo_active_=false`, `rt_vla_servo_active_=false`, `rt_cartesian_servo_active_=true`, and expects `_controlThreadFunc_Cas()` to send `shmArmIn.left_arm_cart`.
- `shmArmIn.left_arm_cart` convention is `[x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg]`; SDK Cartesian commands use meters/radians/transform arrays.

## Thread-Selection Rule

`_controlThreadFunc_joint()`, `_controlThreadFunc_VLA()`, and `_controlThreadFunc_Cas()` are alternative real-time loop implementations. Do not let two control loops send to the same `rtCon_` at once.

If future work needs both joint ServoJ and Cartesian ServoL in one binary, keep the change minimal:

1. Make `AR5::threadFuncControl(void *arg)` wait until a servo mode is requested.
2. If the requested mode is VR joint servo, dispatch to `_controlThreadFunc_joint()`.
3. If the requested mode is VLA joint servo, dispatch to `_controlThreadFunc_VLA()`.
4. If the requested mode is RL Cartesian, dispatch to `_controlThreadFunc_Cas()`.
5. Keep mode flags mutually exclusive: VR joint sets only `rt_joint_servo_active_=true`; VLA joint sets only `rt_vla_servo_active_=true`; RL Cartesian sets only `rt_cartesian_servo_active_=true`. `rt_servo_started_` only means SDK real-time servo has been started.
6. Keep period selection local to the paired loop and switch: VR uses `servo_period_s_` (8 ms), VLA uses `servo_period_vla_s_` (30 Hz), RL Cartesian uses `servo_period_s_` (8 ms arm-side ServoL resend).

Prefer adding the smallest explicit state/enum needed for this dispatch over broad refactors. Current direction: `threadFuncControl` waits for a mode flag, VR joint enters `_controlThreadFunc_joint()`, VLA joint enters `_controlThreadFunc_VLA()`, and RL Cartesian mode enters `_controlThreadFunc_Cas()`. Old fallback/v3/v5/v6/v7/follow/callback fields have been removed and should not be reintroduced.

## Common Pitfalls

- Starting RL Cartesian ServoL while another writer, such as VR teleop or VLA replay, is still writing joint targets can make diagnosis misleading. Only one owner should write the active command space.
- Changing `servo_period_vla_s_` without matching `setServoJoint(...)` and `_controlThreadFunc_VLA()` sleep period creates a period mismatch.
- Zeroing `left_arm_cart` on RL enable can create jumps; prime from measured TCP pose before enabling Cartesian sends.
- A successful service call does not prove the arm moved. Inspect `/arm/get_info`, `shmArmOut`, and debug logs for actual joint/TCP motion.

## Validation

Use the smallest checks that match the change:

```bash
cd /home/zj/rokae_single
python3 -m unittest tests.test_rokae_rl_cartesian_servo_static
python3 -m unittest tests.test_replay_h5_rokae_modes
git diff --check src/arm/src/rokae_ar5_07.cpp src/arm/src/rokae_ar5_07.h
source /opt/ros/humble/setup.bash
colcon build --packages-select rokae_arm
```

For HIL-SERL-side Python changes:

```bash
cd /home/zj/rokae_single/src/reinforcement_learning/hil-serl
source env_hilserl.sh
python -m unittest serl_robot_infra.tests.test_rokae_env_reset
python -m py_compile serl_robot_infra/rokae_env/rokae_env.py examples/train_bc.py
```

Record every arm-side servo decision and validation result in `docs/agent-plans/my-task.md` when the long HIL-SERL task is active.
