# RL v8 Training and `rl_cart` Selector Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make Learner accept only manifest schema v8 and make `remote_plan_type:=rl_cart` select the existing RemoteHil mode with matching System/Arm RL Cartesian profiles.

**Architecture:** Keep manifest schema and 7D EEF action contract versions separate. Reuse the existing RemoteHil FSM and plan implementation, changing only external selection, default profile resolution, fail-closed validation, and user-facing launch hints.

**Tech Stack:** Bash with embedded Python preflight, ROS 2/C++17, GTest, Python unittest, existing wheel_utils period configuration.

---

## File structure

- Modify `tests/test_rokae_hil_intervention_static.py`: external selector and hint regressions.
- Create `tests/test_bottle_rl_launch_static.py`: v8-only Learner launch-contract regression.
- Modify `src/system/test/test_period_config_provider.cpp`: profile/default/rejection tests.
- Modify `src/system/src/system_node_vr.cpp`: strict `rl_cart -> mode 6` selection.
- Modify `src/system/src/timing/period_config_provider.cpp`: `rl_cart` default and period selection.
- Modify `src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/run_learner.sh`: v8-only manifest checks.
- Modify `src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/run_actor.sh`: new System startup hint.
- Modify `src/reinforcement_learning/hil-serl/serl_robot_infra/rokae_env/rokae_intervention.py`: new external selector documentation/errors.
- Modify `src/system/src/plan/remote_plan_rokae_hil_intervention.cpp`: exact RL Arm service hint.
- Modify `RL_execute.sh`: launch System with `remote_plan_type:=rl_cart`.

### Task 1: Lock the external selector contract

- [ ] Update Python static and C++ provider tests to require `rl_cart`, mode 6,
  default `PeriodProfile::RlCart`, `/arm/switch_servo_rl_cart`, and rejection of
  `hil`/`remote_hil`.
- [ ] Run the focused tests and observe failures caused by the old aliases and
  CartesianLegacy default.
- [ ] Implement the minimal System/provider/hint changes.
- [ ] Re-run the focused tests and System package test.

### Task 2: Lock the v8-only Learner contract

- [ ] Add a focused static regression requiring schema v8, v8 timing fields,
  retained-adjacent counts, no runtime-Hz equality check, and no selected-endpoint
  fields.
- [ ] Run it and observe failure against the current v7/endpoint checks.
- [ ] Replace only the manifest/cadence/count portions of `run_learner.sh` with
  v8 checks while retaining action/reward/shape/safety checks.
- [ ] Re-run the focused regression and shell syntax validation.

### Task 3: Hardware-free integration validation

- [ ] Build/test the focused `system` package without starting ROS nodes.
- [ ] Run Learner `PREFLIGHT_ONLY=1` with the real v8_10hz Demo, current crop,
  reward checkpoint, and a fresh v7-action-contract checkpoint path.
- [ ] Run Actor `PREFLIGHT_ONLY=1` with the same crop/reward/checkpoint paths.
- [ ] Review scoped diffs, update the task ledger, and provide operator-only
  System/Arm/Learner/Actor/intervention commands.

