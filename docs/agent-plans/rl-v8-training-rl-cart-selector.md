# Task Ledger: RL v8 training and `rl_cart` selector

## 0. Current Objective

Make the current bottle RL Learner consume only manifest schema v8 and rename
the external System HIL selector to `rl_cart`, preserving the existing internal
RemoteHil intervention implementation.

## 1. Success Criteria

- [ ] Learner accepts real schema v8/action-contract v7 Demo manifests.
- [ ] Learner rejects old manifest schema and no longer checks Demo Hz against Actor Hz.
- [ ] Learner validates all-adjacent v8 global and per-episode counts.
- [ ] `remote_plan_type:=rl_cart` selects mode 6 and System profile `rl_cart`.
- [ ] `hil` and `remote_hil` are not accepted external selectors.
- [ ] RemoteHil filters use the System `rl_cart` period and Actor switches Arm through `/arm/switch_servo_rl_cart`.
- [ ] Focused tests, System build/test, and hardware-free preflights pass.
- [ ] No robot motion is executed during automated validation.

## 2. Scope

### In scope

- Bottle Learner/Actor launch validation and hints.
- System external plan selection and period-profile resolution.
- RemoteHil/VR intervention user-facing service/selector messages.
- Focused static/C++ tests and hardware-free preflights.

### Out of scope

- Renaming internal `RemoteHil` FSM/class/files.
- Changing action contract v7 math, online Actor rate, robot limits, shared memory, or period values.
- Removing legacy manifest support from offline `replay_rl.py`.
- Running real Actor motion or starting the Learner server.

## 3. Plan

- [ ] Record approved design and implementation plan.
- [ ] TDD external `rl_cart` selector and period-profile mapping.
- [ ] TDD v8-only Learner manifest validation.
- [ ] Run focused builds/tests and real-data hardware-free preflights.
- [ ] Hand off complete operator commands and intervention controls.

## 4. Decisions

| Date | Decision | Reason |
|---|---|---|
| 2026-08-07 | Learner supports only manifest schema v8. | User requested one latest Demo format without v7 compatibility branches. |
| 2026-08-07 | Keep action contract version 7. | EEF/body 7D action math did not change when manifest timing semantics changed. |
| 2026-08-07 | Rename only the external selector to `rl_cart`. | Existing RemoteHil FSM and intervention behavior are already validated. |
| 2026-08-07 | `rl_cart` defaults directly to the RlCart System profile. | Prevents HIL filters from silently using the legacy Cartesian period. |
| 2026-08-07 | Actor remains the Arm ServoL owner. | Existing safe reset path already calls `/arm/switch_servo_rl_cart`; System should not introduce a second service owner. |

## 5. Important Context

- Approved design: `docs/superpowers/specs/2026-08-07-rl-v8-training-rl-cart-selector-design.md`.
- Implementation plan: `docs/superpowers/plans/2026-08-07-rl-v8-training-rl-cart-selector.md`.
- Real Demo: `record_data/2026-08-07/rl_derived/v8_10hz/demo`.
- Current manifest schema is 8; `config.action_contract_version` is 7.
- Current period config sets both System and Arm `rl_cart` to 1/30 s, but owner-specific values remain independent.

## 6. Progress Log

| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Recorded the approved v8-only Learner and `rl_cart` selector design. | Design, plan, ledger | Self-review pending. |

## 7. Validation Commands

```bash
python3 -m unittest -v \
  tests.test_bottle_rl_launch_static \
  tests.test_rokae_hil_intervention_static

source /opt/ros/humble/setup.bash
colcon build --packages-select system --allow-overriding \
  arm_common bridge_common camera_common chassis_common gripper_common \
  io_common remote_common system_common task_common vision_common wheel_utils
colcon test --packages-select system --event-handlers console_direct+
colcon test-result --verbose --test-result-base build/system

PREFLIGHT_ONLY=1 bash \
  src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/run_learner.sh \
  --debug
PREFLIGHT_ONLY=1 bash \
  src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/run_actor.sh
```

## 8. Open Questions / Blockers

- No design blocker. Real robot verification remains operator-only.

## 9. Next Step

Write and run the failing selector tests before modifying production code.
