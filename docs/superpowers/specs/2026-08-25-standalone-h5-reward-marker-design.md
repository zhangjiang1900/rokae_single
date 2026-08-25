# Standalone H5 reward marker design

## Goal

Stop assigning rewards during bag-to-H5 conversion and add an offline,
standalone GUI that creates reward-annotated copies of camera- or joint-aligned
recordings. Source H5 files must remain unchanged.

## Isolation boundary

The change has two independent parts:

1. `bag_to_h5.py` no longer creates a root `reward` dataset or describes a
   conversion-time reward in `metadata.json`. `record.py` continues to call the
   converter exactly as it does now.
2. `src/reinforcement_learning/reward_mark.py` is a new standalone program. It
   does not import or modify `rl_mark.py`, and it does not read or write
   `rl_annotation.json` or `rl_crop.json`.

No robot motion, ROS, hardware, shared-memory, or safety behavior changes.

## Input discovery and selection

The operator launches the tool with a date directory, for example:

```bash
python3 src/reinforcement_learning/reward_mark.py \
  /home/zj/rokae_single/record_data/2026-08-17
```

The GUI provides an alignment selector:

- `camera` discovers one `*_align_camera.h5` in each immediate episode
  directory.
- `joint` discovers one `*_align_joint.h5` in each immediate episode
  directory.

Directories named `discard` and `rollout` are excluded. Missing files are
skipped. More than one matching file in one episode is reported as an error
instead of choosing ambiguously.

The episode list shows each source recording independently. Switching alignment
or episode with unsaved rules requires confirmation.

## GUI and marking workflow

The GUI follows the interaction style of `rl_mark.py` while owning all of its
implementation:

- show head, left, and right camera frames when available;
- show the current 1-based frame number and total frame count;
- seek with a slider, previous/next controls, keyboard controls, and playback;
- display the reward currently resolved for the selected frame;
- maintain an ordered rule table with `start frame`, `end frame`, and `reward`;
- add a rule from numeric fields, update a selected rule, or delete a rule;
- allow a single-frame rule by using the same start and end frame;
- provide shortcuts to put the current frame or final frame into the numeric
  fields.
- require an episode result selection before generation: `success (1)` or
  `failure (0)`.

Frame numbers are 1-based and both range endpoints are inclusive. Reward values
are finite `float32` values, so integers, decimals, zero, and negative values are
accepted. All frames begin at reward `0`. Rules are applied in displayed order;
later rules overwrite earlier rules on overlaps. This supports, for example,
`200..300 = 1` followed by `last..last = 100`.

The timeline distinguishes unmarked and marked regions and updates the current
frame reward as rules change. Rules live only in GUI memory until an output H5
is generated; there is no annotation sidecar.

## Output contract

For source episode `16_18_59`, output paths are:

- camera: `<date>/rollout/camera/16_18_59_camera_reward.h5`
- joint: `<date>/rollout/joint/16_18_59_joint_reward.h5`

Generation performs these steps:

1. Validate the source timeline and every rule before writing.
2. Create the selected rollout directory if needed.
3. Copy the complete source H5 to a temporary file in the destination directory.
4. Open only the temporary copy, delete any legacy root `reward`, and create a
   new root `reward` dataset with one `float32` value per primary `timestamp`
   frame. Delete any legacy root `is_success` and create a scalar `uint8`
   `is_success` dataset from the operator's required success/failure selection.
5. Remove the obsolete conversion-time `reward_semantics` and
   `reward_timeline` notes from copied metadata, then add marker provenance and
   the ordered reward rules. Other metadata remains unchanged.
6. Flush and validate the temporary H5, then atomically replace the destination.

Thus old H5 files that already contain a terminal reward are valid inputs: the
old reward and old `is_success` are replaced only in the copy. The source is
always opened read-only and is never changed.

If the destination exists, the GUI asks before replacement. Cancelling,
validation failure, copy failure, or H5 write failure leaves the existing
destination untouched and removes the temporary file.

## Validation and error handling

The tool rejects:

- a missing or invalid date directory;
- an H5 without a one-dimensional root `timestamp` dataset;
- camera datasets whose frame count does not match the selected timeline;
- start/end frames outside `1..N` or start greater than end;
- empty, nonnumeric, NaN, or infinite rewards;
- a missing success/failure choice or an `is_success` value other than integer
  `0` or `1`;
- an ambiguous episode source;
- an output path that would resolve to the source path.

Focused automated tests cover discovery, 1-based inclusive ranges, overlap
precedence, legacy reward replacement, exact output paths, full data/attribute
preservation, scalar `is_success` replacement, metadata cleanup/provenance,
atomic overwrite behavior, invalid rules, and confirmation-independent writer
functions. Existing conversion tests
are updated to assert that new normalized and aligned H5 files contain no
`reward` dataset or reward metadata.

Validation uses focused `unittest` runs, Python compilation, and an offline copy
of the provided `2026-08-17/16_18_59` sample. No source recording is modified.

## Scope boundaries

In scope:

- `bag_to_h5.py`
- `src/reinforcement_learning/reward_mark.py`
- focused tests for the converter and reward marker
- task and design documentation

Out of scope:

- changing `record.py` control flow or GUI;
- changing `rl_mark.py`;
- changing source H5 files already on disk;
- batch-generating outputs without explicit per-episode operator action;
- robot, ROS, replay, training, or reward-classifier behavior.
