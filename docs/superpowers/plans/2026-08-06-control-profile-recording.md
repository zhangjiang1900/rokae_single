# Control Profile Recording Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Publish exact Arm/System profiles on isolated ROS interfaces, gate recording on a fresh matching pair, and persist the profile through Bag-side metadata into every H5 view.

**Architecture:** A new `control_profile_common` package owns a typed status message. Arm and System publish authoritative states; a dependency-free Python helper validates and serializes them; `record.py` gates and monitors recording; `bag_to_h5.py` embeds the snapshot while retaining legacy fallback.

**Tech Stack:** ROS 2 Humble, rosidl, C++17/20, rclcpp, Python 3, unittest, rosbag2, h5py.

---

### Task 1: Lock the isolated interface and publisher contract

**Files:**
- Create: `tests/test_control_profile_common_static.py`
- Create: `src/common/src/control_profile_common/msg/ControlProfile.msg`
- Create: `src/common/src/control_profile_common/CMakeLists.txt`
- Create: `src/common/src/control_profile_common/package.xml`

- [ ] Write static tests requiring a neutral package, all message fields, and two owner-specific topic names while forbidding edits to `ArmInfo.msg` and `SystemInfo.msg`.
- [ ] Run `python3 -m unittest tests.test_control_profile_common_static` and verify it fails because the package does not exist.
- [ ] Add the rosidl package and message with `header`, `owner`, `profile`, `active`, `mode`, `period_s`, `config_revision`, and `config_fingerprint`.
- [ ] Re-run the static test and verify it advances to missing publisher wiring.

### Task 2: Publish authoritative Arm and System profiles

**Files:**
- Modify: `src/arm/src/rokae_ar5_07.h`
- Modify: `src/arm/src/rokae_ar5_07.cpp`
- Modify: `src/arm/src/rokae_arm_driver_node_ar5.h`
- Modify: `src/arm/src/rokae_arm_driver_node_ar5.cpp`
- Modify: `src/arm/CMakeLists.txt`
- Modify: `src/arm/package.xml`
- Modify: `src/system/src/system_node_vr.h`
- Modify: `src/system/src/system_node_vr.cpp`
- Modify: `src/system/CMakeLists.txt`
- Modify: `src/system/package.xml`
- Modify: `build.sh`

- [ ] Extend the static test to require transient-local publishers on `/arm/control_profile` and `/system_vr/control_profile` and authoritative fields from each owner.
- [ ] Run the test and verify publisher assertions fail.
- [ ] Store immutable period revision/fingerprint and the selected active period in AR5, expose read-only getters, and publish Arm profile state alongside Arm telemetry.
- [ ] Publish System profile state after each System step using `period_profile_`, `system_period_s_`, and the timing provider metadata.
- [ ] Add only `control_profile_common` dependencies; do not modify existing common messages.
- [ ] Re-run the static test and verify it passes.

### Task 3: Validate and serialize profile pairs

**Files:**
- Create: `record_control_profile.py`
- Create: `tests/test_record_control_profile.py`

- [ ] Write failing unit tests for missing, stale, inactive, profile-mismatch, configuration-mismatch, and valid pairs plus joint/cartesian action-space mapping.
- [ ] Run `python3 -m unittest tests.test_record_control_profile` and verify imports or assertions fail.
- [ ] Implement pure conversion, validation, snapshot, change-event, and action-space helpers without importing ROS, Tk, NumPy, or OpenCV.
- [ ] Re-run the focused tests and verify all cases pass.

### Task 4: Gate and monitor recording

**Files:**
- Modify: `record.py`
- Modify: `tests/test_record_servo_mode_static.py`

- [ ] Add failing static assertions for both profile subscriptions, pre-countdown and pre-start checks, `control_profile.json`, exact-profile UI, and stop-time finalization.
- [ ] Run `python3 -m unittest tests.test_record_servo_mode_static` and verify the new assertions fail.
- [ ] Subscribe with matching transient-local QoS, keep owner snapshots, block invalid starts, write the initial snapshot, monitor consistency, and finalize the file before H5 conversion.
- [ ] Re-run recorder profile tests and `python3 -m py_compile record.py record_control_profile.py`.

### Task 5: Embed profile metadata in H5

**Files:**
- Modify: `bag_to_h5.py`
- Modify: `tests/test_bag_to_h5_fk.py`

- [ ] Write failing tests proving valid snapshots are embedded and drive `primary_action_space`, while absent snapshots retain the current heuristic.
- [ ] Run the focused unittest cases and verify the embedding case fails.
- [ ] Load `control_profile.json` from the recording directory, add it to root metadata, and use the helper's profile geometry only when the snapshot is valid.
- [ ] Re-run the focused and existing Bag-to-H5 tests.

### Task 6: No-motion integration verification

**Files:**
- Modify: `docs/agent-plans/control-profile-recording.md`

- [ ] Build `control_profile_common`, `rokae_arm`, and `system` with ROS sourced and `control_profile_common` included in the override list.
- [ ] Run all new Python tests, existing period tests, recorder syntax checks, and `git diff --check` on touched files.
- [ ] Inspect the final targeted diff and confirm no Arm/System message schema, shared-memory layout, motion limits, or servo routing changed.
- [ ] Record commands/results and remaining hardware-only checks in the task ledger.

