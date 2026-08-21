# Rokae Grasp 30Hz HIL-SERL Workflow

This experiment follows the LeRobot HIL-SERL workflow: offline demonstrations,
ROI-focused visual inputs, reward classifier, actor/learner SAC-RLPD training,
human intervention, and explicit safety bounds.

Official reference: https://huggingface.co/docs/lerobot/en/hilserl

## 0. Fixed 30Hz Contract

`EnvConfig.HZ = 30` and `EnvConfig.MAX_EPISODE_LENGTH = 300`.

That means:

- demo conversion must use 30Hz;
- real robot actor control must run at 30Hz;
- one episode is at most 300 steps, about 10 seconds;
- old 10Hz pkl files must not be mixed with this 30Hz run.

The current ROI crops are applied identically in offline conversion, online
`RokaeEnv` observations, and reward-classifier data:

```text
head:  img[0:480, 80:560]
left:  img[0:480, 160:640]
right: img[0:480, 0:480]
```

Current validated Cartesian ROI shard set:

```text
/home/zj/rokae_single/src/reinforcement_learning/hil-serl/data/BC/rokae_grasp_cartesian_xyz_delta_30hz_roi/
```

Validation summary: 4 shards, 35 demos, 9097 transitions, 35 success
transitions, `conversion_hz=30`, `action_mode=cartesian_delta`, action shape
`(4,)`, max episode length 300.

## 1. Convert Raw H5 Demos

From `examples/`:

```bash
cd /home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples
source ../env_hilserl.sh

TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python h5_to_hilserl_demos.py \
  --data_dir /mnt/data/rokae_data/grasp_read_bottle \
  --exp_name rokae_grasp \
  --hz 30 \
  --reward last \
  --shard_episodes 10 \
  --max_episode_steps 300 \
  --drop_long_episodes \
  --out_dir /home/zj/rokae_single/src/reinforcement_learning/hil-serl/data/BC/rokae_grasp_cartesian_xyz_delta_30hz_roi
```

Why `--drop_long_episodes`: the demos mark success on the final transition. If a
long episode were trimmed at step 300, its final success label would be removed
and the episode would become a false failure.

## 2. Validate Demo Shards

Use this before training whenever the pkl files are regenerated:

```bash
cd /home/zj/rokae_single/src/reinforcement_learning/hil-serl
source env_hilserl.sh

TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python - <<'PY'
from pathlib import Path
import pickle

root = Path('/home/zj/rokae_single/src/reinforcement_learning/hil-serl/data/BC/rokae_grasp_cartesian_xyz_delta_30hz_roi')
paths = sorted(root.glob('rokae_grasp_*_30hz_*_shard*.pkl'))
total = rewards = episodes = max_len = 0
cur = 0
hzes = set()
for path in paths:
    with open(path, 'rb') as f:
        data = pickle.load(f)
    shard_rewards = sum(float(x.get('rewards', 0.0)) > 0.5 for x in data)
    print(path.name, len(data), 'success_rewards=', shard_rewards)
    total += len(data)
    rewards += shard_rewards
    for x in data:
        hzes.add(x.get('infos', {}).get('conversion_hz'))
        cur += 1
        if x.get('dones', False):
            episodes += 1
            max_len = max(max_len, cur)
            cur = 0
print('shards=', len(paths), 'episodes=', episodes, 'transitions=', total)
print('success_rewards=', rewards, 'sampled_hz=', sorted(hzes), 'max_episode_len=', max_len)
PY
```

## 3. Reward Classifier

The official workflow relies on a visual success detector. Rokae's heuristic
reward is only a bring-up fallback, not the final RL reward.

Current bootstrap classifier artifacts:

```text
classifier_data/rokae_grasp_30hz_roi_bootstrap_success.pkl  # 210 samples
classifier_data/rokae_grasp_30hz_roi_bootstrap_failure.pkl  # 600 samples
classifier_ckpt/checkpoint_150
```

This bootstrap classifier is demo-derived. It is useful for first bring-up, but
the official path is to collect human-labelled success/failure images on the
real setup:

```bash
cd /home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp
source ../../../env_hilserl.sh

TF_ENABLE_ONEDNN_OPTS=0 python ../../record_success_fail.py \
  --exp_name=rokae_grasp \
  --successes_needed=50 \
  --failure_stride=10 \
  --max_failures=5000 \
  --control_source=vr \
  --label_source=vr_buttons \
  --manual_reset_after_label=auto \
  --skip_initial_reset=auto \
  --initial_servo_on=auto \
  --confirm=false
```

By default, samples are saved one-by-one under:

```text
/home/zj/rokae_single/src/reinforcement_learning/hil-serl/data/reward/MM_DD/HH_MM/
  manifest.jsonl
  summary.json
  success/000001_success.pkl
  failure/000001_failure.pkl
```

Each pkl still contains the processed 128x128 ROI observations used by the
reward classifier. It also stores full-resolution camera snapshots under
`raw_observations` and `raw_next_observations` for later reprocessing if a
higher-resolution reward model is needed.

Use `--successes_needed=50` for a first reward-model check. For the final RL
run, collect 100-200 clean successes.

During `record_success_fail.py`, the environment is live. In the recommended VR
mode, Python subscribes to `/system_vr/vr_state` and uses the right controller
buttons exactly like `record.py`: right `A` starts the current reward trajectory,
right `A` again marks the current observation as success, and right `B` cancels
the current trajectory. Non-success observations are saved as failures only
after the first `A`. Each saved sample is written immediately. `Ctrl+C` writes
`summary.json` and prints the session summary.

Right `B` cancels the current trial if object placement, camera visibility, VR
control, or the operator label is wrong. Cancel deletes the failure samples
saved since the most recent right-`A` start. Previous completed trials are not
touched.

In the recommended VR-button mode, a success or cancel label ends recording for
the current trajectory only. The script does not call `env.reset()`, does not
home through `/arm/set_joint`, and does not switch servo mode after right `A`
success or right `B` cancel. Reset/home/place the object manually, then press
right `A` to start the next trajectory. While waiting for the next `A`, Python
keeps observing passively through the VR intervention wrapper and does not write
joint targets.

The recommended VR-button mode also skips the startup `env.reset()`. This avoids
calling `/arm/set_joint` during reward collection on the restored system stack.
Startup still enables RL servo at the current measured pose by syncing the
current joint target and calling `/arm/switch_servo_rl` with `servo_mode=True`.
Before launching the script, or before pressing the first right `A`, manually put
the robot in the desired safe start/home pose and make sure the object is placed.

If you explicitly want the older automatic reset behavior for a debug run, add
`--skip_initial_reset=false --manual_reset_after_label=false`; in that mode the
normal `env.reset()` path does the servo handoff and `--post_reset_wait_sec`
controls the settle time after each script-driven reset.

The intended collection loop is:

1. Start the script only after estop, manual home/reset, cameras, gripper, workspace, and VR are ready.
2. When you see `[record_success_fail] VR MANUAL RESET READY`, manually home/reset/place the object as needed.
3. Press right `A` to start this reward trajectory.
4. Hold left `LB` and move with VR. The script records non-success observations in the background.
5. If the trial is invalid, press right `B`; this trajectory's saved failures are deleted and recording stops for this trajectory.
6. When the grasp/lift is truly successful, press right `A` again; the current observation is saved as a success and recording stops for this trajectory.
7. Release left `LB`, manually reset/home/place the object, then press right `A` to start the next trajectory.

By default, classifier collection does not auto-reset at the 300-step/10-second
RL horizon and does not trust the placeholder environment reward for success.
In VR mode, right `A` is start/success, right `B` cancels only the current trial,
and `Ctrl+C` stops the session and writes `summary.json`.

Required live nodes before VR classifier collection:

```bash
# terminal examples, after ROS setup
ros2 run bridge bridge_node
ros2 run system system_node_vr
ros2 run driver effector_node
# plus the normal arm servo/RL-control bring-up and the three camera streams
```

Check that VR intervention status is visible before collecting labels:

```bash
ros2 topic echo /vr/teleop_active
```

It should print `data: true` only while the left VR action button is held
(`LB`, matching `left_arm_action` in `vr_config.h`). In `--control_source=vr`,
Python observes passively: the existing VR/system path writes `shmArmIn`, while
`record_success_fail.py` records observations/actions and labels successes.

Keyboard fallback, if VR is unavailable:

```bash
TF_ENABLE_ONEDNN_OPTS=0 python ../../record_success_fail.py \
  --exp_name=rokae_grasp \
  --successes_needed=50 \
  --failure_stride=10 \
  --max_failures=5000 \
  --control_source=keyboard
```

Important operator detail:

- The recommended VR command uses `--confirm=false`; the script will create the
  live env immediately, but with `--skip_initial_reset=auto` it does not perform
  the initial `env.reset()` and does not call `/arm/set_joint`. With
  `--initial_servo_on=auto`, it still switches RL servo on at the current pose.
  Run it only after the robot area is ready and you have manually reset/homed the
  arm.
- When you see `[record_success_fail] VR MANUAL RESET READY`, place the object and
  press right `A` to start recording this trajectory.
- In keyboard fallback mode, when you see `[record_success_fail] CONTROL
  ACTIVE`, hold `q/a w/s e/d r/f t/g y/h u/j` to move joints, `o` to open, `p`
  to close, and `space` to mark a true success.
- The script also polls terminal keys directly, so it works in SSH terminals
  where `pynput` may not receive key events. In VR-button mode, terminal joint
  keys and label keys are ignored; use right `A`/`B`.
- If you want the old keyboard label behavior while still moving with VR, add
  `--label_source=keyboard` and use `Space` for success, `C` for cancel.
- If you explicitly want the old automatic 10-second reset behavior for a debug
  run, add `--reset_on_truncation`.

To rebuild the current bootstrap data from the ROI demos:

```bash
cd /home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples
source ../env_hilserl.sh

TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python make_classifier_data_from_demos.py \
  --demo_glob "/home/zj/rokae_single/src/reinforcement_learning/hil-serl/data/BC/rokae_grasp_cartesian_xyz_delta_30hz_roi/rokae_grasp_*_30hz_*_shard*.pkl" \
  --prefix rokae_grasp_30hz_roi_bootstrap \
  --success_tail_steps 6 \
  --failure_stride 5 \
  --failure_exclude_tail 30 \
  --max_failures 600
```

Train the classifier from `examples/experiments/rokae_grasp/`:

```bash
cd /home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp
source ../../../env_hilserl.sh

TF_ENABLE_ONEDNN_OPTS=0 CUDA_VISIBLE_DEVICES=0 python ../../train_reward_classifier.py \
  --exp_name=rokae_grasp \
  --data_dir=/home/zj/rokae_single/src/reinforcement_learning/hil-serl/data/reward \
  --checkpoint_dir=classifier_ckpt_human \
  --num_epochs=150 \
  --batch_size=256
```

Then score the classifier offline:

```bash
cd /home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp
source ../../../env_hilserl.sh

TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORMS=cpu python ../../eval_reward_classifier.py \
  --exp_name=rokae_grasp \
  --data_dir=/home/zj/rokae_single/src/reinforcement_learning/hil-serl/data/reward \
  --checkpoint_dir=classifier_ckpt_human \
  --threshold=0.95
```

Current config uses `reward_classifier_threshold = 0.95` and does not use a
gripper-state gate by default. The converted Rokae gripper state is continuous
and not a calibrated `0/1` closed flag, so a hard `state[-1] >= 0.5` gate would
incorrectly reject valid success frames.

## 4. BC Sanity Check

BC is not the final RL algorithm. Use it only to verify that converted 30Hz ROI
observations and Cartesian local end-effector actions are coherent before real
robot RL.

For Rokae online control, the policy predicts normalized local xyz deltas:
`delta_m = action[:3] * EE_DELTA_SCALE_M`. `RokaeEnv.step()` reads the current
Cartesian pose from `/arm/get_info.pose_left`, adds the xyz delta, preserves the
current orientation, and writes `[x,y,z mm, rx,ry,rz deg]` to
`shmArmIn.left_arm_cart`. The arm-side `/arm/switch_servo_rl` path runs SDK
ServoL (`RtControllerMode::cartesianPosition`) and consumes `left_arm_cart`
directly. Do not run another online writer such as VR teleop or VLA actor at the
same time as the RL actor.

From `examples/`:

```bash
cd /home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples
source ../env_hilserl.sh

mapfile -t DEMOS < <(ls /home/zj/rokae_single/src/reinforcement_learning/hil-serl/data/BC/rokae_grasp_cartesian_xyz_delta_30hz_roi/rokae_grasp_*_30hz_*_shard*.pkl | sort)
DEMO_ARGS=()
for p in "${DEMOS[@]}"; do
  DEMO_ARGS+=(--demo_path="$p")
done

CUDA_VISIBLE_DEVICES=0 TF_ENABLE_ONEDNN_OPTS=0 python train_bc.py \
  --exp_name=rokae_grasp \
  "${DEMO_ARGS[@]}" \
  --bc_checkpoint_path=/home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples/bc_ckpt_cartesian_xyz_delta_30hz_roi \
  --train_steps=20000
```

Current ROI BC checkpoint directory:

```text
/home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples/bc_ckpt_cartesian_xyz_delta_30hz_roi/
```

This Cartesian BC checkpoint directory is new; train it before real eval.

For one real-robot BC sanity evaluation, run from the experiment directory so
`classifier_ckpt/` resolves to the active human-labelled reward checkpoint. Run
only after emergency stop, home, camera, gripper, and workspace checks:

```bash
cd /home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp
source ../../../env_hilserl.sh

CUDA_VISIBLE_DEVICES=0 TF_ENABLE_ONEDNN_OPTS=0 python ../../train_bc.py \
  --exp_name=rokae_grasp \
  --bc_checkpoint_path=/home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples/bc_ckpt_cartesian_xyz_delta_30hz_roi \
  --eval_n_trajs=1 \
  --eval_debug \
  --eval_debug_every=1
```

During `--eval_debug`, stop the run if `target_gap_deg` grows continuously. A
healthy run should not show the target gap exploding while `actual_step_deg`
stays near zero.

## 5. Real RL: Learner Then Actor

`train_bc.py` and `train_rlpd.py` are different paths:

- `train_bc.py` trains/evaluates a supervised imitation policy from demos.
- `train_rlpd.py --learner` starts SAC-RLPD training, loads demos into the demo
  buffer, receives online actor data, and updates actor/critic/temperature.
- `train_rlpd.py --actor` runs the current learner policy on the robot, records
  online transitions, and sends them back to the learner.
- The current `train_rlpd.py` does not automatically initialize from the BC
  checkpoint; the demos enter RL through the replay/demo buffers.

Terminal 1, learner:

```bash
cd /home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp
source ../../../env_hilserl.sh

CUDA_VISIBLE_DEVICES=0 bash ./run_learner.sh
```

Terminal 2, actor on the robot:

```bash
cd /home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp
source ../../../env_hilserl.sh

CUDA_VISIBLE_DEVICES=1 bash ./run_actor.sh --ip=127.0.0.1
```

The scripts now default to:

```text
DEMO_DIR=../../../data/BC/rokae_grasp_cartesian_xyz_delta_30hz_roi
CHECKPOINT_PATH=$(pwd)/checkpoints_cartesian_xyz_delta_30hz_roi
```

They auto-select the latest timestamp group in `DEMO_DIR`, including a final
partial shard such as `5_demos_..._shard004.pkl`.

Override them explicitly if needed:

```bash
DEMO_DIR=/path/to/cartesian_bc_shards CHECKPOINT_PATH=/path/to/rl_ckpt bash ./run_learner.sh
DEMO_DIR=/path/to/cartesian_bc_shards CHECKPOINT_PATH=/path/to/rl_ckpt bash ./run_actor.sh --ip=127.0.0.1
```

Important runtime behavior: the learner waits until the online replay buffer has
at least `training_starts` transitions. With the current default config this is
100 online transitions, so it will appear to wait until the actor starts sending
real data.

## 6. Human Intervention

During actor execution, policy actions drive the arm unless you intervene.

The recommended classifier-data intervention source is VR. In VR mode, the
operator moves with the existing VR stack and Python observes passively.

Keyboard intervention is still available as a fallback. In the current
Cartesian action mode, the keys request small xyz moves; the env encodes them
into the active action convention:

```text
x: q/a
y: w/s
z: e/d
gripper: o=open, p=close
```

When you intervene, the transition action is replaced by the intervention action
and inserted into the intervention/demo buffer. That is how human corrections
become training signal during HIL-SERL.

## 7. Safety Gate Before Actor

Do not start `run_actor.sh` until all of these are true:

- hardware emergency stop is reachable;
- `/arm/set_joint` home has been tested from the current pose;
- `/arm/switch_servo_rl` can switch on and off cleanly;
- head/left/right camera topics are live and match the ROI crops;
- gripper open/close direction is verified: h5/SHM `0=open`, `1=close`;
- object is placed inside the demonstrated ROI/workspace;
- one operator is ready to intervene or stop the robot.

If the arm moves toward a dangerous area, use hardware emergency stop first. If
there is time and the motion is only unproductive, use keyboard intervention to
pull the trajectory back into the demonstrated workspace.
