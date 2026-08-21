# Centralized Robot Period Configuration

## Status

- Task: implement package-owned timing with seven compatibility-safe execution
  profiles.
- Phase: owner-only schema v2 and VR/RL Cartesian filter split have completed
  no-motion validation; hardware smoke testing remains intentionally unperformed.
- Owners are direct top-level `arm`, `system`, `vla`, and `rl` keys. There is
  no `packages` wrapper and no `arm.profiles` wrapper.
- Profiles are `vr_joint`, `vr_cart`, `vla_joint`, `vla_cart`, `rl_joint`,
  `rl_cart`, plus legacy `cartesian`.
- `wheel_utils` remains the shared startup-only loader/validator and is not a
  timing owner.
- Schema 2 removes the former `pipelines`, `data_cadence`, `v5`, and
  `telemetry` aliases.
- Next step: stop all servo processes and smoke-test one explicit path at a
  time on hardware, checking revision/fingerprint logs before enabling motion.

## Current Objective

Maintain one startup-only JSON timing source with independent arm and System
periods, VLA inference cadence, and RL inference/data-transform cadence. Keep
parsing and validation outside real-time loops and preserve old service entry
points as compatibility aliases.

## Success Criteria

- All seven arm profiles explicitly expose SDK servo period, lookahead, and
  gain/Kp.
- All current arm profile defaults remain `0.008/0.008/0`, and all current
  System profile defaults remain `0.008` seconds.
- Active arm, System VR, VLA, and RL consumers read the central file at startup.
- Arm and System can select different periods for the same named profile.
- VLA inference/writer/interpolation cadence and RL inference/data-transform
  cadence are independently configurable.
- Old arm services preserve their prior route, and six additive services expose
  the explicit domain/geometry combinations.
- Missing, malformed, or invalid configuration fails before servo/model
  control.
- Focused unit tests and package builds pass without requiring robot motion.

## Scope

In scope:

- central JSON and typed C++/Python loading;
- active arm driver ServoJ/VLA/ServoL timing;
- active `system_node_vr` joint/Cartesian/HIL timing;
- active joint/Cartesian/HIL filter mathematical `dt`;
- supported VLA and bottle RL cadence validation;
- timing diagnostics and focused tests.

Out of scope:

- changing hardware speed/acceleration/workspace limits;
- live hot reload while servo is active;
- changing shared-memory or ROS message layouts;
- changing v6 RL Demo/checkpoint action semantics;
- activating legacy/dormant control implementations.

## Implementation Plan

1. Freeze the schema and current values.
2. Add `wheel_utils::wheel_config::PeriodConfig` and unit tests.
3. Wire the arm driver through constructor-time immutable configuration.
4. Inject the active profile period into `system_node_vr` and its plans.
5. Add a shared Python loader and wire supported VLA/RL entry points.
6. Run focused builds/tests and inspect every overlapping dirty-file diff.

## Progress Log

| Date | Milestone | Result |
|---|---|---|
| 2026-07-27 | Source audit and architecture | Complete |
| 2026-07-27 | User approval | Explicit SDK period/lookahead/gain requested for all profiles |
| 2026-07-27 | Unit decision | All configuration values use seconds (`_s`) |
| 2026-07-27 | Loader/config milestone | Central JSON, typed C++ loader, checker, and four focused tests pass |
| 2026-07-27 | Arm integration | VR/VLA ServoJ and Cartesian ServoL SDK period/lookahead/gain plus stream sleeps use the central profiles |
| 2026-07-27 | System integration | Joint and Cartesian/HIL System loop, filters, guard, and period-derived cycle counts use the same central profile |
| 2026-07-27 | Python integration | Active VLA v3/v6/v6.1 and bottle RL action/data cadence load the same startup-only config |
| 2026-07-27 | Unit normalization | All authoritative configuration durations and new timing metadata use seconds (`*_s`) |
| 2026-07-27 | Final validation | Three focused packages build; C++/Python loader tests, RL safety tests, and actor/learner preflights pass |
| 2026-08-06 | Package-owner redesign audit | Read-only audit identified separate arm/System timing, VLA/RL cadence ownership, and package-local bridge/driver/camera/sim candidates; no runtime code changed |
| 2026-08-06 | Direct owner schema | Implemented top-level `arm`, `system`, `vla`, and `rl` without `packages`/`profiles` wrappers; retained schema-v1 aliases with equality validation |
| 2026-08-06 | Seven arm/System profiles | Implemented six explicit domain/geometry profiles plus legacy `cartesian`, independent arm SDK and System control timing, and startup-only System selection |
| 2026-08-06 | Runtime ownership | Migrated arm state receive/publish, VLA inference/writers/interpolation, RL inference, and RL data transformer defaults to their owner sections |
| 2026-08-06 | Compatibility | Preserved old arm service mappings and added six explicit services; updated active VLA/RL/VR launch scripts |
| 2026-08-06 | No-motion verification | Focused tests and three-package build passed; fingerprint `c9f8e9d3ba17d1b5`; hardware motion tests deliberately not run |
| 2026-08-06 | Owner-only schema v2 | Removed all four duplicated alias sections and alias validation while preserving loader accessors and service mappings |
| 2026-08-06 | Cartesian filter ownership | CasTest now loads `_vr` files and HIL loads `_rl` files; both sets preserve the prior numeric values |
| 2026-08-06 | Schema-v2 verification | Three-package build and all focused tests passed; fingerprint `a9eb1e1d451de48a`; hardware motion tests deliberately not run |

Current validation (fresh schema-v2 2026-08-06 run):

- Python period loader: 6/6 passed.
- C++ `test_period_config`: 1/1 passed.
- C++ `test_system_period_config`: 1/1 passed.
- Static arm/RL/filter-ownership suite: 15/15 passed.
- Focused RL 30 Hz-to-10 Hz transformer test: 1/1 passed in the `hilserl`
  environment.
- Changed Python files compile with `py_compile`.
- `VLA_execute.sh`, `RL_execute.sh`, and `VR_record.sh` pass `bash -n`.
- Combined `wheel_utils`, `rokae_arm`, and `system` build passed. The arm build
  emitted existing unused-code/member-order warnings but no errors.
- `period_config_check` passed with schema 2 and resolved fingerprint
  `a9eb1e1d451de48a`.
- No robot hardware or motion test was run.

Implemented C++ files:

- `src/config/period_config/period_config.json`
- `src/config/period_config/{period_config.py,README.md,test_period_config.py}`
- `src/wheel_utils/include/wheel_config/period_config.hpp`
- `src/wheel_utils/src/wheel_config/period_config.cpp`
- `src/wheel_utils/src/period_config_check.cpp`
- `src/wheel_utils/test/wheel_config/test_period_config.cpp`
- `src/arm/src/rokae_ar5_07.{h,cpp}`
- `src/system/src/timing/period_config_provider.{hpp,cpp}`
- `src/system/src/system_node_vr.{h,cpp}`
- `src/system/src/plan/remote_plan_rokae.{h,cpp}`
- `src/system/src/plan/remote_plan_rokae_cas_test.{h,cpp}`
- `src/system/src/plan/remote_plan_rokae_hil_intervention.{h,cpp}`
- `src/vla/openpi-client/execute_openpi_rokae_v{3,6,61}.py`
- `src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/`
  `action_contract.py`, `config.py`, `run_actor.sh`, and `run_learner.sh`

The Cartesian filter and Jacobian-guard JSON files no longer contain their own
`period_s`; that value now comes only from the Cartesian profile. Existing
Cartesian/HIL real durations were preserved as 1.0 s settle, 15.0 s minimum
timeout, 300.0 s maximum timeout, and 2.5 s diagnostic cadence.

## User Goal

Use one JSON file under:

`src/config/period_config/period_config.json`

to manage the timing values that are currently spread across the arm driver,
system plans, VLA executor, RL actor/data contract, and filter configuration.
Changing a period must not require recompilation, but a safe process restart is
required before the new value becomes active.

## Safety Boundary

This is not designed as a live hot-reload feature.

Changing the SDK servo period while ServoJ/ServoL is active is unsafe because:

1. `setServoJoint(period, lookahead, ...)` captures the period when servo mode
   is enabled.
2. Joint and Cartesian filters retain velocity/acceleration state computed
   using their original mathematical `dt`.
3. The system node and arm driver are separate processes and could otherwise
   apply different revisions of the file.

The supported change procedure will be:

1. Disable/stop the active servo path.
2. Stop the arm driver and `system_node_vr` (and the VLA/RL runtime when
   applicable).
3. Edit the single JSON file.
4. Run a no-motion configuration validator.
5. Restart all consumers.
6. Verify that every consumer logs the same configuration revision/hash.
7. Enable servo.

No consumer will silently fall back to a compiled period when the file is
missing, malformed, or inconsistent.

## Current Active Timing Audit

| Path | Producer / mathematical step | Driver stream | Policy/data cadence | Current issue |
|---|---:|---:|---:|---|
| VR joint | `system_node_vr`: 0.020 s; `RemotePlanRokae` filter: 0.008 s | ServoJ: 0.008 s; lookahead: 0.008 s | n/a | Real plan call interval and filter `dt` disagree |
| VLA joint | Python command writer/filter: 0.008 s | ServoJ: 0.008 s; lookahead: 0.008 s | OpenPI action row: 0.033333 s | Two-rate design is intentional |
| Cartesian remote | `system_node_vr`: 0.020 s; SE(3) filter/guard: 0.020 s | ServoL: 0.020 s; lookahead: 0.060 s | n/a | Values are duplicated in C++ and three JSON files |
| RL/HIL Cartesian | HIL writer/filter/guard: 0.020 s | ServoL: 0.020 s; lookahead: 0.060 s | Actor/transition: 0.033333 s | Two-rate design is intentional |

### Active code locations

- `src/arm/src/rokae_ar5_07.h`
  - `servo_period_s_`
  - `servo_lookahead_s_`
  - `servo_period_vla_s_`
  - `servo_lookahead_vla_s_`
  - `servo_period_rl_s_`
  - `servo_lookahead_rl_s_`
- `src/arm/src/rokae_ar5_07.cpp`
  - `_controlThreadFunc_joint()`
  - `_controlThreadFunc_VLA()`
  - `_controlThreadFunc_Cas()`
  - `switchServoMode_vr/VLA/RL()`
  - hard-coded 0.008/0.020 s switching/idle waits associated with those loops
- `src/system/src/system_node_vr.cpp`
  - `kSystemInfoPublishPeriodMs`
  - this loop also calls `system_ptr_->step()`, so it is a control/planner
    period, shared-memory writer period, and telemetry period
- `src/system/src/plan/remote_plan_rokae.cpp`
  - joint filter `kFilterDt`
  - writer-overrun threshold `kVrWriterPeriodMs`
- `src/system/src/plan/remote_plan_rokae_cas_test.cpp`
  - active Cartesian filter/guard `kFilterDt`
- `src/system/src/plan/remote_plan_rokae_hil_intervention.cpp`
  - active HIL filter/guard `kFilterDt`
- `src/config/arm_config/Cart_filter.json`
- `src/config/arm_config/cart_filter_home.json`
- `src/config/arm_config/cart_kinematic_guard.json`
  - each repeats `period_s`
- `src/vla/openpi-client/execute_openpi_rokae_v3.py`
  - currently referenced by `VLA_execute.sh`
- `src/vla/openpi-client/execute_openpi_rokae_v6.py`
- `src/vla/openpi-client/execute_openpi_rokae_v61.py`
  - VLA action period and command-writer/servo period
- `src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/action_contract.py`
  - RL transition/data cadence (`CONTROL_HZ = 30`)
- `src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/config.py`
  - runtime actor cadence derived from the action contract

### Audited but not part of the first implementation

- `src/arm/src/rokae_arm_driver_node_ar5.cpp` contains a second 0.008 s VR
  filter/writer implementation, but its teleoperation thread is currently not
  launched.
- `src/system/src/plan/remote_plan_rokae_cas.cpp` is not the Cartesian plan
  registered by `ManagerClass`; `RemotePlanRokaeCasTestClass` is active.
- `src/system/src/system_node.cpp` is a separate legacy/non-VR node.
- Old/copied VLA executor variants are not all active entry points.

These locations should be documented and guarded against accidental reuse, but
rewiring them in the first patch would increase risk without affecting the
current runtime.

## What Is and Is Not a Period

- `constexpr int kCartesianDof = 6` is the number of Cartesian dimensions. It
  is not a control period and remains a compile-time constant.
- Speed, acceleration, jerk, and Cartesian workspace limits are physical
  safety/behavior parameters, not periods; they remain in their existing
  configuration.
- Filter rise times and time constants are durations, but are not scheduler
  periods. They remain in the filter JSONs.
- Camera/action cadence and trained RL/VLA action cadence are data contracts.
  They must remain independent of the low-level servo stream.

## Proposed Single-Source JSON

The schema intentionally uses each profile's SDK `servo_period_s` as the
canonical period for that coupled physical pipeline. Consumers derive their
filter `dt`, writer period, and driver sleep period from that value. All three
SDK inputs are explicit for all profiles, as requested.

```json
{
  "schema_version": 1,
  "revision": "initial-2026-07-27",
  "pipelines": {
    "vr_joint": {
      "sdk": {
        "servo_period_s": 0.008,
        "lookahead_s": 0.008,
        "gain": 0.0
      }
    },
    "vla_joint": {
      "sdk": {
        "servo_period_s": 0.008,
        "lookahead_s": 0.008,
        "gain": 0.0
      }
    },
    "cartesian": {
      "sdk": {
        "servo_period_s": 0.020,
        "lookahead_s": 0.060,
        "gain": 0.0
      }
    }
  },
  "data_cadence": {
    "vla_action_period_s": 0.0333333333333,
    "rl_transition_period_s": 0.0333333333333
  },
  "telemetry": {
    "arm_state_publish_period_s": 0.008
  }
}
```

The Cartesian profile is shared by both `remote_plan_type=cartesian` and
`remote_plan_type=hil`. RL adds its independent 30 Hz transition cadence.

## Consumer Mapping

### VR joint profile

`pipelines.vr_joint.sdk.servo_period_s` drives:

- `system_node_vr` step/publish loop when `remote_plan_type=joint`
- `RemotePlanRokae` `ArmVelPlanner` mathematical `dt`
- joint shared-memory command production cadence
- `_controlThreadFunc_joint()` stream period
- SDK ServoJ period
- period-relative timing diagnostics

### VLA joint profile

`pipelines.vla_joint.sdk.servo_period_s` drives:

- the active VLA Python interpolation/filter update
- VLA shared-memory command writer
- `_controlThreadFunc_VLA()` stream period
- SDK ServoJ period
- period-relative timing diagnostics

`data_cadence.vla_action_period_s` remains the OpenPI action-row semantics and
does not have to equal the ServoJ period.

### Cartesian profile

`pipelines.cartesian.sdk.servo_period_s` drives:

- `system_node_vr` step/publish loop for both Cartesian and HIL modes
- Cartesian and HIL SE(3) filter `dt`
- Cartesian Jacobian guard `dt`
- Cartesian/HIL shared-memory writer cadence
- `_controlThreadFunc_Cas()` stream period
- SDK ServoL period
- period-relative timing diagnostics

`data_cadence.rl_transition_period_s` remains the RL camera/actor/replay
transition contract. It does not have to equal the ServoL stream period.

## Existing Filter JSON Handling

To make the new JSON the only period source:

- remove `period_s` as an authoritative input from:
  - `Cart_filter.json`
  - `cart_filter_home.json`
  - `cart_kinematic_guard.json`
- construct the filters/guard using the central Cartesian period;
- keep all non-period filter and guard parameters in their current files;
- reject an old duplicated `period_s` field, or log it as deprecated and
  require it to match during one migration release.

The preferred migration is one release with strict equality validation,
followed by removing the duplicate fields.

## Period-Dependent Cycle Counts

Current code contains semantic times expressed as cycle counts:

- home settle cycles
- minimum/maximum home timeout cycles
- debug log modulo counts
- guard rejection log modulo counts

Changing a period without converting these values changes their real elapsed
time. Implementation must express behavior in seconds and derive:

`cycles = ceil(duration / loaded_control_period)`

The joint path comments and current values agree (50 cycles = 0.4 s and 750
cycles = 6 s at 0.008 s). Cartesian/HIL comments say 125 Hz, but the active
0.020 s period currently makes 50/750/15000 cycles equal 1/15/300 seconds rather
than 0.4/6/120 seconds.

The first implementation should preserve the currently observed Cartesian/HIL
durations (1/15/300 s) unless the operator explicitly approves changing them
to the values stated in the stale comments.

## Loader Architecture

Add one typed `PeriodConfig` loader to the existing `wheel_config` library:

- C++ owner:
  - `wheel_utils::wheel_config::PeriodConfig`
- source resolution:
  - `${WHEEL_CONFIG_HOME}/config/period_config/period_config.json`
- C++ consumers:
  - `rokae_arm`
  - `system`
- Python consumers:
  - a small standard-library JSON loader/validator shared by supported VLA and
    RL entry points

Both languages will implement the same schema/range/coupling checks. A
standalone no-motion checker will print the fully resolved periods and a
configuration hash.

The arm package currently includes wheel_utils headers/sources directly for
shared memory but does not link `wheel_config`. Implementation will add an
explicit `wheel_utils` package dependency and link only the `wheel_config`
target; it will not change shared-memory layout or SDK/vendor code.

## Validation Rules

At startup, reject the configuration if:

- the file is missing or unreadable;
- `schema_version` is unsupported;
- a required profile/field is missing;
- any value is non-finite, zero, negative, or outside an SDK-approved range;
- derived SDK lookahead is invalid for the selected servo mode;
- a duplicated legacy filter `period_s` disagrees during migration;
- the active VLA writer/filter period differs from the VLA ServoJ period;
- the system step differs from the selected joint/Cartesian filter period;
- RL or VLA data cadence differs from the data/checkpoint contract without an
  explicit data migration.

Every process logs:

- absolute configuration path;
- schema version and human revision;
- file hash;
- active mode/profile;
- resolved system/filter/writer/driver/lookahead/data periods.

## Runtime Reload Rule

- Load once before creating filters or enabling any servo mode.
- Values are immutable for the lifetime of the process.
- Editing the JSON while a consumer is running does not change its timing.
- Servo enable must be refused if the on-disk configuration revision changed
  after startup.
- A later integration phase can add a lightweight status/hash handshake
  between arm and system nodes so servo cannot start when the processes loaded
  different revisions. This does not require changing shared-memory layouts.

## Implementation Phases

### Phase 1: loader and no-motion validation

1. Add the JSON with current values.
2. Add typed C++ and Python loaders.
3. Add schema/range/derivation unit tests.
4. Add a no-motion command that prints the resolved timing matrix/hash.
5. Do not yet replace runtime constants.

### Phase 2: active C++ VR/Cartesian/HIL paths

1. Load config in arm before servo services can be used.
2. Replace the three arm driver period/lookahead members with immutable values
   from the selected profiles.
3. Make `system_node_vr` choose its step period from `remote_plan_type`.
4. Inject the same period into joint, Cartesian, and HIL filters/guards.
5. Derive timeout/log cycle counts from real durations.
6. Migrate duplicated Cartesian filter `period_s` fields.
7. Add startup resolved-period logs and no-motion consistency tests.

### Phase 3: active VLA and RL data cadence

1. Wire the verified active VLA executor(s) to the shared Python loader.
2. Keep action-row cadence independent from the ServoJ writer cadence.
3. Make the RL action contract validate its 30 Hz cadence against the central
   JSON while preserving v6 Demo/checkpoint semantics.
4. Changing either trained cadence requires a new dataset/checkpoint migration;
   changing a low-level servo period does not.

### Phase 4: cross-process safety and cleanup

1. Add arm/system loaded-hash diagnostics and mismatch refusal.
2. Mark dormant timing implementations as legacy or wire them only if confirmed
   active.
3. Remove remaining active hard-coded scheduler periods.
4. Optionally separate `system_ptr_->step()` from ROS telemetry publication;
   this is a larger scheduler refactor and is not required for centralization.

## Validation Matrix

### Build/tests

- focused `wheel_utils` loader unit tests;
- focused `system` timing/config tests;
- focused `rokae_arm` timing/config tests;
- JSON malformed/missing/negative/range/unknown-version tests;
- mode-to-profile mapping tests for joint, Cartesian, and HIL;
- derived-duration/cycle-count tests;
- legacy filter period mismatch rejection test;
- C++ and Python resolved-value parity test.

### No-motion integration

- run the config checker and capture the resolved matrix/hash;
- start `system_node_vr` separately in joint, Cartesian, and HIL modes and
  verify the selected profile;
- verify arm and system log the same revision/hash;
- edit the JSON while running and verify servo enable is rejected until restart.

### Hardware staging

Restore the current values first and test one path at a time:

1. VR joint: 0.008 s pipeline, 0.008 s lookahead.
2. VLA joint: 0.008 s servo pipeline, 0.033333 s action rows.
3. Cartesian: 0.020 s pipeline, 0.060 s lookahead.
4. RL/HIL: 0.020 s Cartesian pipeline, 0.033333 s actor transitions.

For each path record average/p90/p99/max loop time, overrun count, command
freshness, servo switch result, and filter/driver period agreement before
testing any alternative period.

## Decisions Recorded

- One JSON is the source of truth, but there is not one universal period.
- Coupled layers within a physical pipeline derive from one canonical period.
- Joint and Cartesian pipelines remain independently tunable.
- Policy/data cadence remains separate from low-level servo cadence.
- No live hot reload while servo is active.
- `kCartesianDof = 6` remains compile-time dimensional metadata.
- No shared-memory/message/vendor SDK contract changes are required.
- First implementation targets only verified active runtime paths and uses
  minimal diffs.

## Files Changed in This Planning Phase

- `docs/agent-plans/centralized-period-config.md` (task ledger)

## Validation Performed in This Planning Phase

- Read-only source audit using `rg`/`sed`.
- Confirmed current active plan registration in `ManagerClass`.
- Confirmed `system_node_vr` loop calls both `system_ptr_->step()` and ROS
  publishers.
- Confirmed VLA and RL have independent 30 Hz data/action semantics.
- Confirmed the existing `wheel_config` library can parse JSON/YAML and is
  suitable for a shared typed loader.

## Completion Notes

- The authoritative editable file is
  `src/config/period_config/period_config.json`.
- Every duration in that file is seconds and uses an `_s` suffix. For example,
  `0.008` means 0.008 seconds.
- The three SDK profiles expose `servo_period_s`, `lookahead_s`, and `gain`.
- Configuration is loaded once at startup. Editing the JSON never hot-reloads
  an active servo.
- SDK polling timeouts and old recorded diagnostic files can still contain
  millisecond-named fields because they are not control-period configuration
  and changing them would alter external APIs or historical data.
- Any change to `rl_transition_period_s` requires compatible regenerated Demo
  data and a new checkpoint; low-level servo-period changes do not rewrite
  existing RL transitions.

## 2026-08-06 Six-Profile Compatibility Analysis

### Objective

Analyze, without changing runtime code or configuration, how to split the
mixed timing profiles into `vr_joint`, `vr_cart`, `vla_joint`, `vla_cart`,
`rl_joint`, and `rl_cart` while preserving every currently used path.

### Current evidence

- The live JSON still has only `vr_joint`, `vla_joint`, and generic
  `cartesian`; all three currently resolve to `0.008/0.008/0`.
- `AR5` loads generic `cartesian` into members named `servo_*_rl_*`, so source
  identity and command space are already conflated.
- Existing service behavior is fixed by service name:
  `/arm/switch_servo` -> VR joint, `/arm/switch_servo_vla` -> VLA joint, and
  `/arm/switch_servo_rl` -> Cartesian ServoL.
- The generic RL-named Cartesian service is also used by Cartesian VR,
  Cartesian VLA, replay, HIL, and RL callers. It cannot be reinterpreted as a
  new RL-only profile without changing existing behavior.
- `system_node_vr` maps joint plans to `vr_joint`, but maps both Cartesian VR
  and HIL/RL plans to generic `cartesian`.
- The file is not currently arm/system-only. The typed C++ loader/checker is in
  `wheel_utils`; VLA v3/v4/v5 directly load action, writer, and interpolation
  timing; bottle RL directly loads its transition/data-contract period.
- The current Python loader succeeds and reports fingerprint
  `13e2f8a1a7c7a46b`. The focused Python test has one stale assertion: it
  expects Cartesian `1/30 s` while the live JSON is `0.008 s`.

### Compatibility decision proposed for user review

1. Use an additive migration first: keep schema version 1, all existing keys,
   values, services, and mappings unchanged.
2. Add the six explicit profiles with new profiles initially copied from the
   current equivalent timing. Keep generic `cartesian` as a seventh,
   compatibility-only profile until all ambiguous callers migrate.
3. Internally model profile identity separately from command space and share
   one joint ServoJ implementation plus one Cartesian ServoL implementation;
   do not duplicate six complete switch bodies.
4. Preserve the one-argument wrappers exactly:
   `switchServoMode_vr(bool)` -> existing VR joint,
   `switchServoMode_VLA(bool)` -> existing VLA joint, and
   `switchServoMode_RL(bool)` -> legacy generic Cartesian.
5. Expose new explicit selection without changing `SwitchServo.srv`, preferably
   through six additive service names. Avoid a live mutable ROS parameter and
   avoid changing the shared service message contract.
6. Keep legacy System plan names on generic `cartesian` during the additive
   phase. Later migrate `cartesian/cas` to `vr_cart` and `hil` to `rl_cart`
   only together with their matching arm-service callers.
7. Decouple VLA policy/interpolation cadence and RL transition cadence in a
   separate migration, copying their current values exactly. Keep
   `period_config.json` authoritative only for low-level arm/System timing and
   arm telemetry after all Python callers are verified migrated.

### Risks

- Removing or renaming `cartesian` now breaks old binaries and Python clients.
- Bumping `schema_version` now makes installed version-1 loaders fail at
  startup.
- Mapping the old `/arm/switch_servo_rl` directly to tunable `rl_cart` would
  silently make existing VLA Cartesian and VR Cartesian experiments inherit
  later RL timing changes.
- Selecting a new arm profile without selecting the matching System filter
  period creates a mathematical `dt`/SDK stream mismatch.
- The existing stale Python expectation must be reconciled against the live
  value before it is used as a migration baseline.

### Validation performed

```bash
python3 src/config/period_config/period_config.py
cd src/config/period_config && python3 -m unittest test_period_config.py
```

- Loader/summary: passed, no robot motion.
- Python tests: 3 passed, 1 failed because the test expects Cartesian
  `0.03333333333333333 s` while the live JSON contains `0.008 s`.
- No source code or runtime configuration was changed in this analysis.

### Next step

Obtain user approval for the additive compatibility design and clarify whether
the six new explicit modes should be selected by six additive ROS service names
or by another explicitly approved interface.

## 2026-08-06 Full-Stack Cadence Extension Analysis

### Revised objective

Keep `wheel_utils` as the shared loader/checker, retain the seven additive
low-level profiles, and extend the same JSON with explicit VLA inference, RL
inference, and RL offline data-transformation cadence groups. Preserve all
currently loaded values and old consumer behavior during migration.

### Source audit findings

- `rl_mark.py` is rate-agnostic: it reads actual H5 timestamps/FPS and writes
  stable-stage frame/timestamp ranges. It does not resample data and should not
  acquire a synthetic control-loop period.
- `rl_data_reward_classifer.py` performs two distinct rate-dependent jobs:
  - Demo transition endpoint selection, currently `10 Hz` / `0.1 s`, inherited
    from the bottle RL online action contract;
  - reward-classifier frame sampling, independently defaulted to `10 Hz` /
    `0.1 s`.
- The source H5 cadence remains data-derived (normally 30 Hz camera aligned or
  50 Hz joint aligned) and must not be replaced by a global configured period.
- VLA also has multiple meanings, not one generic inference period: action-row
  cadence is currently `1/30 s`, while joint writer, Cartesian writer, and V5
  interpolation currently resolve to `0.008 s`.
- RL online inference/transition cadence is currently `0.1 s`; its low-level
  ServoJ/ServoL period remains a separate `0.008 s` pipeline concern.

### Recommended schema shape

Keep servo profiles under `pipelines` and introduce an application-level
`cadences` object:

```json
"cadences": {
  "vla_inference": {
    "action_period_s": 0.03333333333333333,
    "joint_writer_period_s": 0.008,
    "cart_writer_period_s": 0.008,
    "interpolation_period_s": 0.008
  },
  "rl_inference": {
    "transition_period_s": 0.1
  },
  "rl_data_transformer": {
    "demo_transition_period_s": 0.1,
    "classifier_sample_period_s": 0.1
  }
}
```

Do not use one ambiguous `vla_inference.period_s` or
`rl_data_transformer.period_s`: each group contains multiple clocks with
different compatibility and safety consequences.

### Compatibility rules

1. Retain schema version 1 during the additive rollout so installed loaders do
   not reject the file.
2. Retain old `data_cadence` and `v5` fields unchanged while old Python clients
   exist. New loaders require old/new mirrored values to agree.
3. Keep all seven low-level profile defaults at the live
   `0.008/0.008/0` values. The new `rl_joint` profile remains dormant until an
   explicit joint-RL caller exists.
4. `rl_data_transformer.demo_transition_period_s` must equal
   `rl_inference.transition_period_s` by default. Deliberate disagreement is a
   new dataset/action contract and requires explicit override plus new
   provenance/versioning.
5. `classifier_sample_period_s` may vary independently because it changes
   classifier sample density, not policy transition semantics.
6. VLA action cadence, writer cadence, interpolation cadence, and low-level
   SDK servo cadence remain independently named. Equality is validated only
   where a specific executor requires it.
7. Every VLA run, RL run, and derived RL manifest records config path,
   revision, fingerprint, resolved cadence fields, and any CLI override.
8. Config values remain startup-only; no hot reload while a servo, inference
   run, or data conversion is active.

### Consumer mapping

- `wheel_utils`: C++ loader, validation, fingerprint, and no-motion checker.
- arm: seven SDK timing profiles plus arm-state telemetry.
- System: VR joint/Cartesian and RL/HIL filter/writer periods.
- VLA v3/v4/v5: `cadences.vla_inference`; low-level arm mode chosen separately.
- Bottle RL online actor/action contract: `cadences.rl_inference`.
- `rl_data_reward_classifer.py`: `cadences.rl_data_transformer`, using values as
  CLI defaults and recording effective values in `manifest.json`.
- `rl_mark.py`: source timestamps only; optionally records the central config
  fingerprint for provenance, but does not derive frame timing from it.

### CLI override policy proposed

- Existing explicit CLI flags remain available for flexibility.
- Classifier sampling cadence may be overridden normally and is logged.
- Demo transition cadence needs an explicit contract-override acknowledgement
  when it differs from `rl_inference`, because it changes the action sequence
  used for training/checkpoint compatibility.

### Next step

Request user approval for the grouped `cadences` schema and the rule that RL
Demo transition cadence must match RL online inference by default, while reward
classifier sampling remains independently tunable.
