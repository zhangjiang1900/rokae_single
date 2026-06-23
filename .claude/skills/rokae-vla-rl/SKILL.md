---
name: rokae-vla-rl
description: Guides real-robot VLA + RL work on the Rokae AR5 single arm — how rokae_single / openpi / the RL trees fit together, the hard "what may change" boundaries, and VERIFIED facts about the servo/shm/filter/home mechanics that bite if you get them wrong. Real-machine RL is now HIL-SERL (joint-delta, src/reinforcement_learning/hil-serl); DSRL is set aside. Use whenever wiring openpi VLA inference, the shm/servo motion path, or the HIL-SERL RokaeEnv.
---

# Rokae real-robot VLA + RL

Robot stack (arm/camera/gripper) is ready. Two goals:
1. **VLA inference** — openpi `pi0_rokae_lora` running on the real arm (`execute_openpi_rokae.py`). **Working.**
2. **Real-machine RL** — **HIL-SERL** (RLPD/SAC + human interventions + learned image reward), joint-delta,
   first task = grasp one object. See `[[rokae-realmachine-rl-hilserl]]`. **DSRL is SET ASIDE** (the old
   `src/vla/rl` P0 wrapper still exists but is parked).

## Hard boundaries

- **VLA edits → `src/vla/` ; RL edits → `src/reinforcement_learning/hil-serl/`.** Both only READ the
  existing ROS/shm interfaces. The ONE deliberate exception already made to the robot driver: the isolated
  `switchServoMode_VLA` + `/arm/switch_servo_vla` service (40ms) in `src/arm` — do not regress it.
- **`src/vla/openpi-client/` is FLATTENED** (modules directly under it, no `openpi_client` package):
  `import msgpack_numpy` after adding that dir to `sys.path`, NOT `from openpi_client import`.
- **`/home/zj/openpi` pretraining is FROZEN** — never touch training code/configs.
- **HIL-SERL repo is Franka-specific**; the Rokae port (`serl_robot_infra/rokae_env/`) replaces franka_env
  and is DECOUPLED from it (franka_env has no `__init__.py`, drags Franka HW deps).

## Verified facts (don't re-derive — these bite)

- **Servo path = `/arm/switch_servo_vla`** (`switchServoMode_VLA`, 40ms), used by BOTH VLA and the RL env —
  NOT `/arm/switch_servo` (v4, 8ms). It powers on internally, so **no `/arm/clear_error` / `/arm/set_enable`
  needed** — `switch_servo_vla {servo_mode:true}` alone. The active servo loop (`_controlThreadFunc_v2`,
  `rt_use_control_loop_v4_`) sends `shmArmIn` **RAW** to `rtCon_->sendCommand` — NO Stage1Filter on this path;
  smoothing = the RT controller's `setServoJoint(period,lookahead)`. Engage gotcha: a stale RtCommand mode →
  `setRtNetworkTolerance failed: motion control mode error`; fix = disengage (servo_mode:false) then engage,
  and turn servo OFF on exit. See `[[vla-servo-period-jitter]]`.
- **VR teleop uses exactly ONE filter** — `lowpass_filter_left_` at `remote_plan_rokae.cpp:501`, applied to
  EVERY shmArmIn write (teleop AND X-home): `armIn = lowpass.update(target, actual)`. It is a **velocity-
  stateful continuous filter (NOT an EMA)** → it builds velocity and cruises → that's why VR X-home is fast.
- **Home, two different mechanisms**:
  - **VLA**: homes via **`/arm/set_joint`** (planned blocking move, servo OFF) then switch_servo_vla. Robust,
    no servo needed for the home. `set_joint` takes **DEGREES** (driver does deg2rad).
  - **RL env**: homes via a **velocity-stateful constant-speed ramp in servo** (`_ramp_to(home)`:
    `target = actual + clip(home-actual, ±vmax·dt)`) — like VR X-home, NOT a one-shot write, NOT an EMA.
    Needs servo actually engaged (hence the switch_servo_vla fix). Per-step control stays **raw-push**.
- **Filter type matters — the "crawl" trap**: a position low-pass / **EMA** (`out += α(target-out)`) moves a
  FRACTION of the remaining distance → velocity shrinks near the target → it CRAWLS (this is the 2-layer EMA
  we removed from VLA). A **velocity-stateful filter or a fixed-step clamp does NOT crawl** (constant/cruise
  speed). So: per-step VLA/RL = push raw (RT servo tracks); only the reset big-jump needs rate-limiting.
- **shmArmIn single-writer conflict**: the system VR node writes shmArmIn CONTINUOUSLY whenever it runs
  ("hold current" when idle). So RL runs WITHOUT the system VR node — the RL env owns shmArmIn; human
  intervention = keyboard (env-owned). VR interventions would need a system hook (publish `/vr/teleop_active`
  + only-write-when-active). See `[[rokae-realmachine-rl-hilserl]]`.
- **Data contract** (`[[vla-data-contract]]`): 8-dim `[arm_1..7, gripper]`. `state`=actual=`dc.armOut`/q,
  `action`=command=`dc.armIn`/q_exp. Cameras: head(D405)→`images.top`, scene→`images.left/right`. 640×480
  color@30fps, **no depth** (head depth off for fps — so depth-based object 3D isn't available, see below).
- **Shm from Python**: ctypes ftok/shmget/shmat, triple-buffer; marks armIn=2192, armOut=2193, gripperIn=2196,
  gripperOut=2197. Joints are absolute **rad** at the shm boundary. Pattern reused in `rokae_env/rokae_shm.py`.
- **Gripper** (`effector_task.cpp`): write `shmGripperIn.gripper[0]`; `v>=0.5?1:0`; **1=open, 0=close**.
  (Caveat: user once set `GRIPPER_OPEN=0.0` in execute_openpi_rokae against this — confirm on hardware.)
- **Hand-eye calib** (`src/calibration`, eye-in-hand D405) is DONE (~2mm). NOT needed for HIL-SERL grasp
  (image→action end-to-end); it was for a camera→base reward path.

## RL plan — HIL-SERL (active)

Full plan + env-setup gotchas in `[[rokae-realmachine-rl-hilserl]]`. Built: `RokaeEnv` (joint-delta) +
keyboard intervention + reward-classifier wrapper + `rokae_grasp` experiment. Env configured in conda
`hilserl` (jax 0.4.35 GPU). Flow: dry-run env → record_demos (keyboard) → train_reward_classifier →
run_learner + run_actor (human intervenes). Reward = image classifier, else RokaeEnv heuristic
(gripper-closed + lifted).

## Run prerequisites

- One-liner env: `source src/reinforcement_learning/hil-serl/env_hilserl.sh` (conda hilserl +
  `PYTHONNOUSERSITE=1` + ROS for rclpy/arm_common).
- Robot side (rokae conda): arm driver (has `/arm/switch_servo_vla`), effector, `rs_camera_node`.
  **Do NOT run the system VR node during RL** (shmArmIn conflict).
- VLA pi0 server: openpi env (`uv run` in `/home/zj/openpi`).
- First motions: hand on e-stop, small `JOINT_SCALE`/`MAX_STEP_RAD`, tighten `JOINT_RANGE_RAD`.

Related: `[[rokae-realmachine-rl-hilserl]]`, `[[vla-servo-period-jitter]]`, `[[vla-data-contract]]`,
`[[vr-back-home-deadlock]]`, `[[rokae-camera-setup]]`, `[[vla-execution-ensembling]]`,
`[[downstream-vla-data-spec]]`.
