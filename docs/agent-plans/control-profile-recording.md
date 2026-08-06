# Control Profile Recording

## Status

- Phase: implementation started.
- Approved design: isolated `control_profile_common`; no changes to ArmInfo or SystemInfo.
- Hardware motion: prohibited during automated validation.

## Objective

Publish authoritative Arm/System control profiles, block mismatched recording,
and preserve the exact profile in recording and H5 metadata.

## Success Criteria

- New neutral common package and two reliable transient-local topics.
- Existing Arm/System common message definitions unchanged.
- Recorder requires a fresh, active, matching profile/config pair.
- Every new successful take has `control_profile.json`.
- All three H5 outputs embed the snapshot and exact action-space geometry.
- Older takes remain convertible.
- Focused tests and no-motion builds pass.

## Scope

In scope: interface package, Arm/System publishers, recorder validation and
metadata, H5 conversion, focused tests and build wiring.

Out of scope: changing periods, filters, motion limits, servo services, shared
memory, plan routing, sampler payloads, or running the robot.

## Plan

1. Add failing isolated-interface tests and the interface package.
2. Add failing publication tests and Arm/System publishers.
3. Add pure profile validation with unit tests.
4. Gate and monitor `record.py`.
5. Embed metadata in `bag_to_h5.py`.
6. Run no-motion integration verification.

## Risks

- The worktree contains extensive user changes; edit only targeted regions and
  never revert unrelated content.
- A profile topic must be transient-local so late recorder startup is safe.
- Arm/System periods are independent; equality is recorded but not required.
- Old recordings must not fail because their snapshot is absent.

## Validation Commands

```bash
python3 -m unittest tests.test_control_profile_common_static
python3 -m unittest tests.test_record_control_profile
python3 -m unittest tests.test_record_servo_mode_static
python3 -m unittest tests.test_bag_to_h5_fk
python3 -m py_compile record.py record_control_profile.py bag_to_h5.py
source /opt/ros/humble/setup.bash
colcon build --packages-up-to rokae_arm system \
  --allow-overriding control_profile_common arm_common system_common wheel_utils
```

## Decisions

- Use `control_profile_common`, not a record-specific dependency name.
- Publish additive status topics instead of changing existing common messages.
- Require matching profile name and configuration identity, not equal Arm/System periods.
- Mark mid-record changes inconsistent without automatically deleting the take.

## Progress Log

| Date | Milestone | Result |
|---|---|---|
| 2026-08-06 | Design | User approved isolated common package and implementation start |

## Files Changed

- Design, implementation plan, and this ledger created.

## Next Step

Write and run the failing isolated-interface test.
