# 30Hz Rokae Grasp Demo Data Analysis

Date: 2026-07-02

Scope: read-only analysis of the generated 30Hz HIL-SERL demo shards. No robot business code was changed.

## Files Analyzed

Directory:

```text
/home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples/demo_data_hz30
```

Shard set:

```text
rokae_grasp_10_demos_30hz_2026-07-02_14-36-59_shard001.pkl 904674310 bytes
rokae_grasp_10_demos_30hz_2026-07-02_14-36-59_shard002.pkl 923583238 bytes
rokae_grasp_10_demos_30hz_2026-07-02_14-36-59_shard003.pkl 750448364 bytes
rokae_grasp_10_demos_30hz_2026-07-02_14-36-59_shard004.pkl 777925400 bytes
rokae_grasp_10_demos_30hz_2026-07-02_14-36-59_shard005.pkl 805697888 bytes
```

Total size: 4,162,329,200 bytes, about 3.88 GiB.

## Summary

- Shards: 5
- Episodes: 50
- Transitions: 14088
- `reward=1` transitions: 50
- `infos["succeed"]`: 50
- Sampled `infos["conversion_hz"]`: `[30]`
- Observation format:
  - `state`: `(1, 8) float32`
  - `head`: `(1, 128, 128, 3) uint8`
  - `left`: `(1, 128, 128, 3) uint8`
  - `right`: `(1, 128, 128, 3) uint8`
- Action format: `(8,)`, first 7 are joint deltas, last is gripper sign.

This confirms the generated pkl files are internally coherent and are the expected 30Hz shard set.

## Episode And Reward Checks

Each shard contains exactly 10 done transitions, 10 success infos, and 10 final `reward=1` transitions.

Episode length at 30Hz:

```text
min:    199 steps  = 6.63 s
mean:   281.76 steps = 9.39 s
median: 283 steps  = 9.43 s
max:    407 steps  = 13.57 s
```

Episodes longer than 300 steps:

```text
15 / 50 episodes are > 300 steps
16 / 50 episodes are >= 300 steps
```

Durations over 10 seconds:

```text
11.067, 11.167, 11.600, 10.367, 10.567,
10.067, 10.700, 11.400, 10.700, 10.667,
12.067, 10.167, 11.000, 11.267, 13.567
```

Important risk: current online `MAX_EPISODE_LENGTH=300` means the real actor will truncate at about 10 seconds. The demo data is valid, but 15 demonstrations are longer than the online budget. Before serious RL, choose one of:

1. Keep official short-horizon behavior and inspect/prune/trim slow demonstrations.
2. Increase the online budget to match the data, accepting a longer-horizon task.
3. Re-collect faster demos around the same reset/task setup.

The official HIL-SERL recommendation favors short 5-10 second tasks, so option 1 or 3 is the cleaner path.

## Raw H5 Alignment

Raw directory:

```text
/mnt/data/rokae_data/grasp_read_bottle
```

Raw h5 files checked: 50

Raw frame statistics:

```text
frames min/mean/max:       200 / 282.76 / 408
duration sec min/mean/max: 6.635 / 9.395 / 13.570
raw fps min/mean/max:      29.978 / 29.990 / 29.998
```

30Hz resampling:

```text
resampled frames min/mean/max: 200 / 282.76 / 408
pkl transition lengths:        199 / 281.76 / 407
transition length mismatches:  0
```

Action reconstruction against raw h5:

```text
max joint-action absolute diff: 0.0
gripper action mismatches:     0
expected arm saturation count: 0
expected arm saturation ratio: 0.0
```

This confirms the pkl actions exactly match:

```text
clip((arm_q[t+1] - arm_q[t]) / JOINT_SCALE, -1, 1)
```

and gripper convention is consistent with `0=open`, `1=close` in h5 and `+1=open`, `-1=close` in policy action.

## Action Distribution

No joint action saturation was found.

Weighted mean absolute action by joint:

```text
j1 0.0165
j2 0.0434
j3 0.0125
j4 0.0671
j5 0.0287
j6 0.0678
j7 0.0310
```

Weighted p95 absolute action by joint:

```text
j1 0.0573
j2 0.1384
j3 0.0397
j4 0.2452
j5 0.0924
j6 0.2559
j7 0.1167
```

Weighted p99 absolute action by joint:

```text
j1 0.1173
j2 0.2546
j3 0.0959
j4 0.3984
j5 0.2172
j6 0.3622
j7 0.2230
```

Maximum absolute action by joint:

```text
j1 0.3317
j2 0.3893
j3 0.3378
j4 0.5921
j5 0.4609
j6 0.5422
j7 0.4684
```

With `JOINT_SCALE=0.1`, the largest observed per-step command is about `0.0592 rad`, or `3.39 deg`, before any lower-level robot limits. This is much healthier than a saturated 10Hz conversion.

## Gripper Timing

Policy action convention:

```text
action[7] >= 0: open
action[7] < 0:  close
```

Counts:

```text
open-action transitions:  8686
close-action transitions: 5402
```

First close timing:

```text
first close step min/mean/max: 114 / 173.72 / 280
first close time mean:         5.79 s
raw h5 first close time:       min 3.80 s, mean 5.792 s, max 9.335 s
```

The pkl gripper timing agrees with raw h5 timing.

## Image Checks

Automatic image checks:

```text
blank-like sampled frames:
head:  0
left:  0
right: 0
```

Sample contact sheet:

```text
/home/zj/rokae_single/docs/agent-plans/my-task-30hz-contact-sheet.png
```

Visual inspection:

- No obvious blank frames.
- All three cameras show the workspace.
- `head` sees the table/object/gripper region but includes a wide distorted workspace view.
- `left` and `right` show the object and robot, but background/table/shelves occupy a large fraction of the frame.

Recommendation: do ROI crop before serious visual RL, exactly as the official HIL-SERL workflow suggests. The data is usable for BC sanity checking, but ROI is likely important before final actor/learner RL.

## Training Readiness

Ready for:

- 30Hz data sanity checks.
- BC pretraining as a sanity check.
- Training a reward classifier after success/failure classifier data is prepared.

Not ready for serious real RL yet because:

1. ROI crop is not selected/applied.
2. Reward classifier data/checkpoint is not prepared.
3. 15/50 demos exceed the current 300-step online episode budget.
4. Real robot actor/evaluation still needs explicit safety confirmation before running.

## Recommended Next Step

Before training BC, decide how to handle the episode budget mismatch:

- official-short-horizon path: inspect or trim/prune episodes longer than 300 steps;
- task-duration path: increase online `MAX_EPISODE_LENGTH` to cover up to 407 steps;
- data-quality path: re-collect faster demonstrations.

My recommendation is to inspect the long episodes first, then either prune/trim slow demonstrations or keep them only if we intentionally increase the online episode budget.

## Follow-Up: Short300 Dataset

User chose the recommended official short-horizon path. Because the slow demonstrations receive `reward=1` only on their final transition, trimming them at 300 steps would remove the success label. The safer data operation is therefore to prune complete episodes longer than 300 steps and preserve all remaining successful episodes unchanged.

Dropped `>300` step episodes:

```text
global=01 shard=1 local=2 steps=332 sec=11.067 h5=/mnt/data/rokae_data/grasp_read_bottle/15_36_03/15_36_03_align.h5
global=02 shard=1 local=3 steps=335 sec=11.167 h5=/mnt/data/rokae_data/grasp_read_bottle/15_36_43/15_36_43_align.h5
global=05 shard=1 local=6 steps=348 sec=11.600 h5=/mnt/data/rokae_data/grasp_read_bottle/15_39_04/15_39_04_align.h5
global=07 shard=1 local=8 steps=311 sec=10.367 h5=/mnt/data/rokae_data/grasp_read_bottle/15_40_30/15_40_30_align.h5
global=10 shard=2 local=1 steps=317 sec=10.567 h5=/mnt/data/rokae_data/grasp_read_bottle/15_42_37/15_42_37_align.h5
global=11 shard=2 local=2 steps=302 sec=10.067 h5=/mnt/data/rokae_data/grasp_read_bottle/15_43_20/15_43_20_align.h5
global=12 shard=2 local=3 steps=321 sec=10.700 h5=/mnt/data/rokae_data/grasp_read_bottle/15_44_36/15_44_36_align.h5
global=13 shard=2 local=4 steps=342 sec=11.400 h5=/mnt/data/rokae_data/grasp_read_bottle/15_45_17/15_45_17_align.h5
global=15 shard=2 local=6 steps=321 sec=10.700 h5=/mnt/data/rokae_data/grasp_read_bottle/15_47_22/15_47_22_align.h5
global=16 shard=2 local=7 steps=320 sec=10.667 h5=/mnt/data/rokae_data/grasp_read_bottle/15_48_02/15_48_02_align.h5
global=17 shard=2 local=8 steps=362 sec=12.067 h5=/mnt/data/rokae_data/grasp_read_bottle/15_48_37/15_48_37_align.h5
global=30 shard=4 local=1 steps=305 sec=10.167 h5=/mnt/data/rokae_data/grasp_read_bottle/15_58_29/15_58_29_align.h5
global=36 shard=4 local=7 steps=330 sec=11.000 h5=/mnt/data/rokae_data/grasp_read_bottle/16_47_58/16_47_58_align.h5
global=38 shard=4 local=9 steps=338 sec=11.267 h5=/mnt/data/rokae_data/grasp_read_bottle/16_48_56/16_48_56_align.h5
global=47 shard=5 local=8 steps=407 sec=13.567 h5=/mnt/data/rokae_data/grasp_read_bottle/16_53_24/16_53_24_align.h5
```

Generated short-horizon shard directory:

```text
/home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples/demo_data_hz30_short300
```

Generated files:

```text
rokae_grasp_10_demos_30hz_short300_2026-07-02_17-30-00_shard001.pkl
rokae_grasp_10_demos_30hz_short300_2026-07-02_17-30-00_shard002.pkl
rokae_grasp_10_demos_30hz_short300_2026-07-02_17-30-00_shard003.pkl
rokae_grasp_5_demos_30hz_short300_2026-07-02_17-30-00_shard004.pkl
rokae_grasp_30hz_short300_2026-07-02_17-30-00_manifest.txt
```

Validation:

```text
num_shards: 4
episodes: 35
transitions: 9097
reward1: 35
succeed_infos: 35
episode length min/mean/max: 199 / 259.91 / 300
episodes >300: 0
sampled conversion_hz: [30]
arm saturation count: 0
```

Recommended BC input is now the `demo_data_hz30_short300` shard set, not the full 50-demo set.
