---
name: rokae-vla-rl
description: Guides real-robot VLA + RL work on the Rokae AR5 single arm — how rokae_single, openpi, and third/dsrl_pi0 fit together, the hard "what may change" boundaries, verified technical facts, and the phased plan for fusing DSRL (latent-noise RL steering of pi0) on the real robot. Use whenever working under src/vla, wiring openpi inference/serving, or integrating dsrl_pi0 / real-machine RL.
---

# Rokae real-robot VLA + RL integration

One project spans four trees. The robot stack is ready (arm/camera/gripper). Goal:
**(1)** real-machine test the openpi VLA (pi0_rokae_lora) inference, **(2)** fuse `third/dsrl_pi0`
(latent-noise RL that *steers* pi0 without retraining it).

## Hard boundaries — DO NOT cross

- **All RL/VLA edits live in `src/vla/` only.** Never modify other rokae_single packages
  (arm, system, bridge, sampler_*, driver, wheel_utils, common) for VLA/RL work.
- **`src/vla/openpi-client/` is the VLA-inference client; treat its modules as stable.** NOTE: the user
  flattened it — modules live **directly** under `src/vla/openpi-client/` (e.g. `msgpack_numpy.py`,
  `websocket_client_policy.py`), **no `openpi_client` package dir** (diverges from openpi upstream).
  Import them by adding that dir to `sys.path` then `import msgpack_numpy` — NOT `from openpi_client import`.
  RL extensions (noise, prefix-rep) live in *new* modules under `src/vla/rl/` (e.g. `rl_client.py`).
  The VLA node is now `src/vla/openpi-client/execute_openpi_rokae.py`.
- **`/home/zj/openpi` pretraining is FROZEN.** Do not touch training code/configs. If RL serving
  needs noise/prefix-rep endpoints, prefer a *wrapper serve script under `src/vla/rl/`* that imports
  openpi's policy classes, rather than editing openpi's tracked files. Flag any unavoidable openpi
  model change to the user before doing it.
- `execute_openpi_rokae.py` (the VLA inference node) and `bag_to_h5.py`/`record.py` (recording) are
  the working inference/recording path — reuse their code, don't regress them.

## Verified facts (don't re-derive)

- **Data contract** (`[[vla-data-contract]]`): training/inference 8-dim = `[arm_1..7, gripper]`.
  `observation.state` = actual joints = `dc.armOut`; `action` = command = `dc.armIn`. Recording is
  already complete (both captured via DriverPVT q / q_exp). Cameras: head→`images.top`(base_0_rgb),
  scene→`images.left`&`images.right`. 640×480 @ 30fps.
- **Shm access from Python**: ctypes `ftok/shmget/shmat`, triple-buffer `[pos:i32][hb:i32][data×3]`,
  write = `pos=(pos+1)%3; memmove slot; pos=nxt; hb++`. Marks: armIn=2192, armOut=2193,
  gripperIn=2196, gripperOut=2197 (base 2178 + compat offset 14). Pattern in `execute_openpi_rokae.py`.
- **Gripper** (`src/driver/modbus_dev/effector_task.cpp`): driver reads `shmGripperIn.gripper[0]` →
  `clamp_binary_gripper(v)=v>=0.5?1:0`. Convention **1=open, 0=close**. `shmGripperOut.gripper[0]` is
  already {0,1}. Joints are absolute **rad** (NOT velocity, NOT [-1,1]-normalized at the shm boundary).
- **DSRL mechanism** (`third/dsrl_pi0`, CoRL2025): a small JAX **SAC steers pi0 by choosing the
  diffusion noise/latent** — pi0 itself is frozen. RL action = noise vector; RL state =
  `[joint(7), gripper(1), pi0 prefix-rep (~2024)]` + pixels. Real loop in
  `examples/train_real.py` + `examples/train_utils_real.py`; the env only needs
  `reset()`, `get_observation()`, `step(action_t)` (DROID `RobotEnv`, joint_velocity — we replace it).
- **openpi DSRL gaps**: `openpi/src/openpi/policies/policy.py:infer(obs,*,noise=)` already injects noise ✓.
  BUT `serving/websocket_policy_server.py` calls `infer(obs)` only (drops noise), there is **no
  `get_prefix_rep`**, and the client `infer()` has no `noise` arg. These must be added on the RL side
  (wrapper server + new RL client under `src/vla/rl/`), without editing the frozen client/openpi.
- **rokae action semantics vs DROID**: pi0_rokae outputs absolute joint angles (rad) + gripper;
  DROID used joint_velocity normalized to [-1,1]. So rokae `env.step` writes absolute rad to shmArmIn
  (with a per-step delta clamp), and only the gripper is binarized at 0.5 — do NOT clip joints to [-1,1].
- **dsrl_pi0 submodules empty**: `third/dsrl_pi0/openpi` and `LIBERO` are not cloned (0 files). Real
  robot doesn't need LIBERO; use `/home/zj/openpi` (has the rokae checkpoint) for serving.
- **RLinf** = a separate large distributed-RL framework; NOT on the first real-machine path. Defer.

## Phased plan (execute one step at a time, verify each)

**P0 — RL-capable serving + client, isolated under `src/vla/rl/`.**
Goal: be able to call `infer(obs, noise=...)` against pi0_rokae and get noise-dependent actions, plus
fetch the pi0 prefix representation — WITHOUT touching `src/vla/openpi-client` or openpi training.
- Write `src/vla/rl/rl_client.py`: a websocket client (subclass/copy-light of the frozen one) whose
  `infer` packs `noise`, plus `get_prefix_rep`.
- Write `src/vla/rl/serve_policy_rl.py`: a thin server importing openpi policy classes that (a) forwards
  request `noise` to `policy.infer(obs, noise=)`, (b) answers a `get_prefix_rep` request. Verify whether
  pi0 exposes a prefix/image representation; if it needs a model method, STOP and ask the user.
- Verify: random-noise infer changes actions; prefix-rep returns a stable vector.

**P1 — `RokaeEnv` (the env), `src/vla/rl/rokae_env.py`.**
Implements exactly the 3 methods `collect_traj` uses: `reset()` (command home via shmArmIn + settle),
`get_observation()` (shmArmOut joints + shmGripperOut + /head,/scene images → dict with `joint_position`,
`gripper_position`, `*_image`), `step(action_t)` (write shmArmIn 7 rad with MAX_STEP_RAD clamp +
shmGripperIn binarized; pace at CONTROL_HZ). Reuse `execute_openpi_rokae.py` shm/camera code.
- Add a reward hook (start: manual key / gripper-close+lift heuristic).
- Verify with **random noise** (no learning): one clean trajectory, arm/gripper/cameras/home all sane.

**P2 — wire dsrl_pi0 SAC to RokaeEnv.**
Add a `rokae` branch (env name) in dsrl_pi0 (or a thin adapter under `src/vla/rl/`): rokae camera keys,
8-dim state, `action_chunk_shape=(30, action_dim)` of pi0_rokae (noise dim follows), `run_rokae.sh`
(remote_host/port = our pi0 server, instruction, query_freq=10). Small-step dry run: shapes, replay
buffer, reward plumbing.

**P3 — real-machine online RL.** Full training with safety (e-stop, delta clamp), W&B logging.

## Run prerequisites (env isolation)

- rokae ROS nodes: rokae conda env via `scripts/ros_setup.sh` (sources src/common underlay + main install).
- pi0 server: openpi env (`uv run` in `/home/zj/openpi`); for RL use the `src/vla/rl` wrapper server.
- DSRL SAC trainer: conda `dsrl_pi0` (python 3.11, `jax[cuda12]==0.5.0`) on a GPU machine — separate env.
- Servo enable before any motion: `/arm/clear_error → /arm/set_enable → /servo_move_enable`. First runs
  with small `MAX_STEP_RAD` and hand on e-stop.

Related memories: `[[vla-data-contract]]`, `[[downstream-vla-data-spec]]`, `[[vr-back-home-deadlock]]`
(reset() reuses the back-home concept), `[[camera-publisher-30fps]]`.
