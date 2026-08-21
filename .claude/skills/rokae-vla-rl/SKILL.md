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
- **VR teleop uses exactly ONE filter** — `lowpass_filter_left_[7]` = **`ArmVelPlanner`** (vel/accel/jerk-
  limited planner, `arm_vel_planner.hpp`), applied to EVERY shmArmIn write (teleop AND X-home) at
  `remote_plan_rokae.cpp:517`: `armIn = planner.update(target, actual)`, configured `tau=0.1`. **GOTCHA
  (fixed 2026-06-24)**: the velocity line was `desired_velocity = err` (gain 1/s ≈ tau=1s) instead of the
  intended `err / tau_` (gain 10/s) → velocity ∝ error → **X-home crawled ~1–2 s on the final approach** and
  teleop lagged ~1 s. Restored `err / tau_` → home ~10× faster + tighter teleop, still smooth (vmax/braking/
  jerk limits intact, so NOT the snap/epsilon hack that vibrated before). The planner DOES snap-to-target at
  `|err|≤1e-4 ∧ |vel|≤2e-3`; back-home "done" is the separate `epsilon_=0.025 rad` (1.43°) actual check.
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

## VR teleop IK + realtime build (verified this session — these bite hard)

- **Live teleop IK call = `qwheel_motion.cpp:344` `vfa7_ik_tool(tf_new, q_seed, arm)` → `VFA7IKSolution`**
  (FK at `:317`). Solver = `src/system/src/motion/rokae_kinematic_solver.{hpp,cpp}` (geometric/analytic).
  On IK FAIL it `return false` and **does NOT write q_end → upper layer HOLDS `joints_left_exp_`** (last
  target). `q_seed = dc.armOut` = current actual joints, used ONLY as the IK seed, never as the fallback.
- **Two interchangeable IK solvers now.** New iterative (mink port) drop-in:
  `rokae_kinematic_solver_iter.{hpp,cpp}` — same `vfa7_ik_tool` API via a **header macro alias**
  (`#define vfa7_ik_tool vfa7_iter_ik_tool`), reuses the geometric FK (so mount/tool frames identical),
  verified pose-correct vs geometric (2000/2000, <1e-4 mm). **Switch = toggle the `#include` in
  `qwheel_motion.h`** (geometric vs `_iter`). Both `.cpp` auto-globbed, distinct symbols → no link conflict.
- **`-O2` IS MANDATORY for `src/system`** (now forced in `system/CMakeLists.txt`: `add_compile_options(-O2)`
  `+ NDEBUG`). It defaulted to **`-O0`** (no `CMAKE_BUILD_TYPE`, colcon passes none). At `-O0`, Eigen is
  catastrophic: iterative IK = **5.3 ms/call** → blows the 8 ms VR loop (`VR发布线程过载, 无法维持8ms周期`).
  At `-O2` the same call = **47 µs** (114×). This was THE cause of teleop jitter, not the algorithm. Arm
  driver is likely also `-O0` (geometric survives at 0.84 ms, but consider `-O2`).
- **`Matrix.ldlt()` won't COMPILE** with the bundled `src/system/lib/Eigen` under C++20 (`LDLT.h` `operator==`
  rewritten-candidate error). Use `partialPivLu()` / `llt()` / QR. (Both iterative solvers use partialPivLu.)
- **`V2_DEBUG`** (`remote_plan_rokae.cpp`) `std::cout`-dumped a multi-KB block **every 8 ms cycle** → also
  overloaded the loop. Now gated behind env `ROKAE_V2_DEBUG` (default OFF; set =1 to restore).
- **Back-home triggers ONLY on X** (`init_flag ← button_X ← data_map(1,4)`; `remote_plan_rokae.cpp:~387`).
  There is **no auto-"exceed-position → home"** feature; IK fail just holds. The "no-X home" was the stale
  geometric binary. `[DIAG]` logs added at the X / back_home / IK-fail points to catch spurious button_X.
- **Build/run traps**: `ros2 run` launches the `install→build` symlink; **after building, verify
  `build/system/system_node_vr` mtime is newer than your edits** (we found it 17 days stale — a failed/skipped
  build silently keeps the old binary). And `std::cout` goes to the **terminal, NOT `~/.ros/log`** (that only
  holds `RCLCPP_*`) — pipe stdout to a file to inspect.
- **X-home slow tail — RESOLVED (2026-06-24)**: root cause was the `ArmVelPlanner` velocity line `= err`
  (gain 1) instead of `= err / tau_` (gain 10); restored it (details in the filter fact above). Smooth gain
  restore, not the snap/epsilon approach that vibrated before.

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
