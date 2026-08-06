# Control Profile Recording Design

## Objective

Expose the selected Arm and System timing profiles without changing
`arm_common/ArmInfo.msg` or `system_common/SystemInfo.msg`, prevent the recorder
from starting with mismatched control profiles, and preserve the exact control
profile in every recording and derived H5 file.

## Interface Boundary

Create the neutral ROS interface package `control_profile_common`. Arm and
System publish the same `ControlProfile` message on owner-specific topics:

- `/arm/control_profile`
- `/system_vr/control_profile`

The message contains the owner, exact profile name, active state, owner-specific
mode, selected period, and the central period configuration revision and
fingerprint. The publishers use reliable, transient-local QoS so a recorder
started later receives the most recent state immediately.

The profile topics are additive. Existing Arm/System messages, services, shared
memory, motion limits, and servo routing remain unchanged.

## Authoritative Values

Arm publishes the profile selected by `AR5::select*Profile()`, whether its servo
loop is active, its current SDK servo period, and the revision/fingerprint loaded
by the AR5 instance.

System publishes `SystemNodeVr::period_profile_`, whether the requested FSM plan
is active, `remote_ctrl_mode_`, `system_period_s_`, and the revision/fingerprint
loaded by the System timing provider.

Arm and System periods are recorded independently and are not required to be
equal. Profile name, revision, and fingerprint must match before recording.

## Recorder Behavior

`record.py` subscribes to both profile topics and keeps receive-time freshness.
Before the countdown and again immediately before `START_TELEMETRY`, it requires:

- both messages are fresh;
- both owners report active;
- profile names match;
- revision and fingerprint match.

Failure blocks recording and explains the exact mismatch. A successful start
writes `<recording>/control_profile.json`. The recorder continues monitoring
the pair; a later mismatch, stale publisher, or profile change marks
`profile_consistent=false` and records an event, but does not delete the take.

The GUI shows the exact profile rather than only JOINT/CARTESIAN.

## H5 Metadata

`bag_to_h5.py` loads `control_profile.json` from the recording directory and
copies it into the root `metadata.json` under `control_profile`. When the
snapshot is valid, `notes.primary_action_space` comes from the profile suffix
(`*_joint` or `*_cart`); legacy `cartesian` is Cartesian. Older recordings with
no snapshot retain the existing recorded-pose heuristic.

## Validation

Tests cover message/package structure, Arm/System publication wiring, pure
profile-pair validation, recorder start gating/snapshot hooks, H5 metadata
embedding, and old-recording fallback. Focused ROS builds cover
`control_profile_common`, `rokae_arm`, and `system`. No robot motion is run.

