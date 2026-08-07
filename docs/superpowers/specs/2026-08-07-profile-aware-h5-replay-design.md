# Profile-aware H5 replay design

## Goal

Update `src/vla/openpi-client/replay_h5_rokae.py` so an operator can pass a
recording directory, choose the camera- or joint-aligned H5, and have replay
select the exact Arm servo service recorded in `control_profile.json`.

The change must stop before opening robot shared memory or calling ROS services
when the recording, profile, or requested replay mode is ambiguous or
inconsistent. It must not change Home motion, the Cartesian hold/transition,
trajectory values, write scheduling, or `--write-period-ms`.

## Command-line contract

The intended command is:

```bash
python3 src/vla/openpi-client/replay_h5_rokae.py \
  --h5_path /home/zj/rokae_single/record_data/2026-08-07/09_20_28 \
  --align camera \
  --write-period-ms 20
```

`--h5_path` accepts either a recording directory or a complete H5 path.

`--align` accepts `camera` or `joint` and defaults to `camera`. For a directory,
it selects exactly one of these patterns:

- `camera`: `*_align_camera.h5`
- `joint`: `*_align_joint.h5`

A missing match or multiple matches is an error. When `--h5_path` is already a
file, the file is used directly and `--align` does not rename or replace it.

`--mode` is optional and accepts only the six exact control profiles:

- `vr_joint`
- `vr_cart`
- `vla_joint`
- `vla_cart`
- `rl_joint`
- `rl_cart`

When omitted, replay reads the profile from the recording directory's
`control_profile.json`. The former user-facing `--mode joint|cartesian` and
`--command-space` compatibility interface is removed. Internally, replay still
derives the SHM command space from the profile suffix: `_joint` writes
`left_arm_joints`, while `_cart` writes `left_arm_cart`.

If an explicit `--mode` is supplied alongside a sidecar, it must match the
sidecar profile. A mismatch is an error rather than an override, because
silently replaying a recording through a different servo profile is unsafe.

## Input and profile resolution

All path and profile resolution happens in `main()` before `H5ReplayNode` is
constructed. The resolution order is:

1. Resolve the H5 file from the file or directory input.
2. Locate `control_profile.json` beside the selected H5.
3. Validate the sidecar when present.
4. Resolve the exact profile from `--mode` and/or the sidecar.
5. Derive joint versus Cartesian command space.
6. Confirm that the H5 action-space metadata agrees with that command space.
7. Resolve preparation behavior and the Arm service.
8. Only then load shared memory and create ROS clients.

A present sidecar is valid only when its top-level, Arm, and System profile
values agree, `profiles_match` and `profile_consistent` are true, and it does
not report profile changes during the recording. Missing required values,
unsupported profiles, contradictory values, or a profile/action-space mismatch
causes an early error.

The legacy sidecar profile `cartesian` remains accepted only as recorded-data
compatibility and maps to the legacy RL Cartesian service. It is not accepted
as a new `--mode` value.

For older data with no `control_profile.json`:

- an explicit six-profile `--mode` supplies the missing profile;
- with no explicit mode, replay retains the existing H5 action-space inference;
- inferred joint replay uses the legacy `/arm/switch_servo` fallback;
- inferred Cartesian replay uses the legacy `/arm/switch_servo_rl` fallback.

This fallback keeps historical recordings usable without preserving the old
ambiguous CLI mode names.

## Exact servo mapping

Automatic Home/servo preparation maps profiles as follows:

| Profile | Command space | Arm service |
|---|---|---|
| `vr_joint` | joint | `/arm/switch_servo_vr_joint` |
| `vr_cart` | Cartesian | `/arm/switch_servo_vr_cart` |
| `vla_joint` | joint | `/arm/switch_servo_vla_joint` |
| `vla_cart` | Cartesian | `/arm/switch_servo_vla_cart` |
| `rl_joint` | joint | `/arm/switch_servo_rl_joint` |
| `rl_cart` | Cartesian | `/arm/switch_servo_rl_cart` |
| legacy `cartesian` metadata | Cartesian | `/arm/switch_servo_rl` |

The existing explicit `--servo-service` options remain available as operator
overrides, with their current geometry validation. `--prepare-mode manual` and
`--prepare-mode none` retain their existing no-automatic-service semantics.

## Error handling

The script reports the resolved recording directory, H5 path, alignment,
profile source, exact profile, command space, and Arm service before replay.

The following fail before shared-memory attachment and ROS service use:

- directory has no selected aligned H5 or has more than one;
- malformed or incomplete `control_profile.json`;
- Arm, System, and top-level profiles disagree;
- profile consistency flags are false or profile-change events are present;
- explicit `--mode` disagrees with the sidecar;
- profile geometry disagrees with H5 action-space metadata;
- profile or service is unsupported.

## Scope boundaries

Only these behavior files are in scope:

- `src/vla/openpi-client/replay_h5_rokae.py`
- `tests/test_replay_h5_rokae_modes.py`
- `docs/agent-plans/replay-h5-command-space.md`

No Arm/System C++ code, ROS service definitions, shared-memory layouts, period
configuration, robot limits, Home values, H5 schema, transition code,
trajectory semantics, or timing policy is changed.

## Test strategy

Focused offline unit tests will cover:

- directory selection for camera and joint alignment, including camera default;
- missing and ambiguous aligned-H5 errors;
- complete H5 path compatibility;
- parsing each of the six exact `--mode` values;
- removal of user-facing `joint`, `cartesian`, and `--command-space` modes;
- sidecar default-profile loading and all seven service mappings including the
  legacy metadata-only `cartesian` mapping;
- sidecar mismatch, inconsistency, profile-change, unsupported-profile, and
  H5 command-space conflict errors;
- explicit-mode agreement and disagreement with the sidecar;
- no-sidecar legacy inference and service fallback;
- preservation of explicit `--servo-service` and manual/none preparation.

Validation will use Python compilation, the focused `unittest` suite, scoped
whitespace checks, and an offline resolution/load of the operator's
`09_20_28` recording directory. Validation must not instantiate the replay
node, open robot shared memory, start ROS nodes, or call Arm services.
