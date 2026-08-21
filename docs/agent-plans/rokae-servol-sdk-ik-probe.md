# Task Ledger: ROKAE ServoL / SDK IK Probe

## 0. Current Objective
Add and execute a standalone tool under `src/tools` that uses the exact `xCoreSDK-v0.7.1.ar_5` package and current `xMateErProRobot` model type to benchmark official seven-axis IK APIs. Per the user's final test constraint, execute only read-only/offline-computation tests: current-pose repetition, full-limit FK->IK stress, local joint stress, and Cartesian micro-target stress, with no robot motion.

## 1. Success Criteria
- [x] Read-only mode connects and benchmarks the current TCP without enabling power or starting motion.
- [x] Motion mode is opt-in, bounded to a small relative SE(3) step, streams a smooth ServoL trajectory, records the measured final seven joints, and always attempts RT cleanup.
- [x] Comparison reports per-joint and norm errors against measured joints for pre-motion `calcIk`, elbow-guided `calcIk`, seeded `getJointPos`, and the nearest `calcAllIkSolutions` candidate.
- [x] Timing reports warm-up-separated count, success/failure count, min/median/p95/p99/mean/max for each official IK API.
- [x] The tool identifies coordinate/toolset assumptions and validates each IK result with official flange FK residuals.
- [x] The standalone source and build/run wrapper compile against `src/xCoreSDK-v0.7.1.ar_5` without modifying arm, system, SDK/vendor, shared memory, or robot configuration files.

## 2. Scope
### In scope
- `src/tools/rokae_servol_ik_probe.cpp` (new standalone diagnostic)
- `src/tools/run_rokae_servol_ik_probe.sh` (new build/run wrapper)
- This task ledger

### Out of scope
- Existing arm/system/driver source and CMake targets
- SDK/vendor headers or libraries
- Automatic execution against hardware
- Changing joint limits, ServoL parameters in production, tool/base calibration, shared memory, or internal controller IK

## 3. Plan
### Phase 1: Discovery
- [x] Confirm the exact current robot/model class, official IK signatures, ServoL API, state fields, link libraries, and AR redundancy changelog.
- [x] Separate what can be proven read-only from what requires measured ServoL hardware motion.

### Phase 2: Implementation
- [x] Implement CLI parsing, current state/toolset capture, official IK variants, FK validation, timing statistics, and CSV output.
- [x] Add explicit-confirmation bounded ServoL comparison with continuous interpolation and cleanup.
- [x] Add a wrapper that compiles only the new tool against the local SDK libraries.

### Phase 3: Verification
- [x] Compile with warnings enabled and run `--help` without connecting to hardware.
- [x] Validate argument rejection, motion confirmation, and hard translation bound without starting a robot process.
- [x] Inspect runtime linkage and exact SDK path.

### Phase 4: Cleanup / Handoff
- [x] Review that only the new tool, wrapper, and ledger changed.
- [x] Provide separate read-only and carefully staged real-robot commands, interpretation rules, and abort conditions.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-18 | Default to `xMateErProRobot`, not `ArRobot`. | The currently running `rokae_ar5_07.h` declares `robot_0` as `xMateErProRobot`; matching the production ServoL/model owner is required for a meaningful comparison. | Selecting a class from the directory name or AR example without checking production. |
| 2026-07-18 | Compare multiple official APIs instead of declaring `calcIk()` controller-equivalent. | ServoL hides its internal redundancy/nullspace choice. Only measured final joints can identify the closest public solution; `calcIk`, all-solutions, and seeded/elbow APIs have different selection semantics. | Treating FK closure alone as proof of the same seven-axis branch. |
| 2026-07-18 | Make read-only current-pose benchmarking the default and require a literal confirmation token for motion. | ServoL comparison physically moves a safety-sensitive robot and must not happen from a typo or `--help` invocation. | Automatically running a motion test after compilation. |
| 2026-07-18 | Convert ServoL `B_T_E` into both `R_T_E` and `B_T_F` before invoking public IK. | `calcIk(..., Toolset)` consumes end-in-reference while `calcAllIkSolutions/getJointPos` consume flange-in-base. A nonzero TCP or reference frame would otherwise invalidate the comparison. | Feeding one 4x4 target unchanged into APIs with different documented coordinate contracts. |
| 2026-07-18 | Refuse motion unless controller soft limits are enabled and the no-elbow `calcIk` prediction has margin, a small joint delta, and low FK residual. | The diagnostic cannot know the hidden ServoL branch with certainty before motion, so it needs conservative preconditions and must not silently substitute guessed limits. | Hard-coding production joint limits or moving when only an unrelated all-solutions branch is safe. |
| 2026-07-18 | Treat positive `getJointPos` returns as untrusted until FK validation, despite the header documenting only negative failures. | Full-range and local stress observed `ret=8` returning all-zero joints with large FK error, and `ret=1` was mixed between valid and invalid output. Only `ret=0` was consistently FK-valid in these runs. | Assuming every nonnegative return is a valid IK result. |
| 2026-07-18 | Do not claim a measured ServoL-internal match under the no-motion constraint. | The SDK exposes the Cartesian command and measured joints, but not ServoL's hidden joint command. Without physical execution there is no post-ServoL joint observation. | Calling the most reliable offline API proof of the controller's hidden implementation. |

## 5. Important Context
- Production robot owner: `rokae::xMateErProRobot`; production model: `rokae::xMateModel<7>`.
- SDK `Model_T<7>::calcIk()` chooses a solution nearest the controller's current joints when Conf is disabled; it does not accept an explicit seed.
- `xMateModel<7>::getJointPos()` accepts a 16D flange-in-base target, elbow, and explicit initial seven joints.
- SDK v0.7.1.ar_5 says AR redundancy now interprets `CartesianPosition::elbow` as joint 3, while production ServoL sends `hasElbow=false`.
- A solution can match the TCP by FK yet differ strongly in redundant joints. Comparison therefore requires the actual post-ServoL `jointPos_m`.
- Timing `calcIk()` may include SDK/controller/RPC overhead; the report must name the measured API rather than claim pure numerical kernel time.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Audited local official headers, examples, symbols, changelog, production robot type, and link dependencies. | Ledger only | Confirmed all three public IK paths, 7-axis symbols, ServoL availability, and exact x86_64 libraries. |
| 2 | Added the standalone read-only probe, coordinate conversions, seven public-IK variants, FK closure, timing percentiles, ranking, and CSV output. | `src/tools/rokae_servol_ik_probe.cpp` | Compiled with C++17, `-Wall -Wextra -Wpedantic`; no warnings. |
| 3 | Added an explicit-confirmation ServoL mode with hard SE(3) bounds, controller soft-limit checks, quintic translation/SLERP rotation, measured final joints, signal handling, and RT cleanup. | `src/tools/rokae_servol_ik_probe.cpp` | Invalid token and 11 mm request rejected with exit 2 before any connection text. Hardware path intentionally not run by Codex. |
| 4 | Added standalone build/run wrapper using only the requested SDK root and an embedded runtime search path. | `src/tools/run_rokae_servol_ik_probe.sh` | `--build-only`, `--help`, `ldd`, and `readelf -d` passed; `libxCoreSDK.so.0` resolves inside `xCoreSDK-v0.7.1.ar_5`. |
| 5 | Ran 500 current-pose repetitions against the connected AR5 without changing control/power/motion state. | No source change; `/tmp/rokae_ik_readonly.csv` | Elbow-guided `calcIk` 500/500; seeded `getJointPos` 500/500; no-elbow `calcIk` 0/500; `calcAllIkSolutions` 0/500. |
| 6 | Added and ran deterministic full-limit and current-joint ±5° FK->IK stress. | `src/tools/rokae_servol_ik_probe.cpp`; `/tmp/rokae_ik_offline_stress_10000.log`; `/tmp/rokae_ik_offline_local5_stress_10000.log` | Full range: 10,000 local targets, 1,000 RPC targets/method. Local ±5°: same counts. Captured return-code/FK anomalies and branch changes. |
| 7 | Added and ran Cartesian micro-target stress around the measured TCP, including mixed, translation-only, rotation-only, and ultramicro cases. | `src/tools/rokae_servol_ik_probe.cpp`; `/tmp/rokae_ik_cartesian_micro_stress_250.log` and related logs | `getJointPos` FK-closed every micro target; public `calcIk` accepted only a small fraction. Joint readbacks across all runs stayed within about 0.00006°, confirming no physical movement. |

## 7. Validation Commands
```bash
src/tools/run_rokae_servol_ik_probe.sh --build-only
/tmp/rokae_servol_ik_probe --help
ldd /tmp/rokae_servol_ik_probe
```

Results on 2026-07-18:
- Build passed with no compiler diagnostics.
- Help returned 0 without printing a connection attempt.
- Wrong motion token and translation norm 11 mm each returned 2 before a connection attempt.
- Unsupported 3 ms command period returned 2 before a connection attempt.
- `ldd` resolved `libxCoreSDK.so.0` to the requested v0.7.1 SDK tree; ELF RUNPATH is that same directory.
- Connected controller identified itself as `AR5-5_0.7L-W4C1C1`; SDK runtime reported `0.7.1.ar_5`.
- Current Toolset end, reference, and base transforms were identity; coordinate cross-check remained sub-micrometre/sub-0.0001 degree.
- Current pose, 500 repetitions: elbow/J3 `calcIk` 500/500 at about 44.6 ms mean; `getJointPos` 500/500 at roughly 18-21 us mean; no-elbow `calcIk` and `calcAllIkSolutions` failed every call.
- Full-limit, 10,000 targets: generated-seed `getJointPos` FK-closed 9,986; current-seed FK-closed 9,970. `ret=0` always FK-closed; `ret=8` always returned invalid all-zero joints; `ret=1` was mixed. Controller `calcIk(J3)` accepted 6/1,000.
- Current-joint +/-5 degrees, 10,000 targets: each `getJointPos` seed mode FK-closed 9,994; six `ret=8` all-zero failures. `calcIk(J3)` accepted 77/1,000 and all accepted solutions FK-closed.
- Cartesian +/-5 mm and +/-1 degree, 250 targets: `getJointPos` 250/250 FK-closed, mean 68.3 us; no-elbow `calcIk` 11/250; J3 `calcIk` 12/250, about 44.3-44.6 ms/call.
- Translation-only +/-5 mm: `getJointPos` 100/100, no-elbow `calcIk` 2/100, J3 `calcIk` 4/100.
- Rotation-only +/-1 degree: `getJointPos` 100/100, no-elbow `calcIk` 0/100, J3 `calcIk` 1/100.
- Ultramicro +/-1 mm and +/-0.1 degree: `getJointPos` 100/100, no-elbow `calcIk` 5/100, J3 `calcIk` 7/100.

## 8. Open Questions / Blockers
- [ ] Direct identification of ServoL's hidden joint branch remains impossible under the explicit no-motion constraint because the internal joint command is not exposed by the SDK.

## 9. Next Step
No further execution is required. If this evidence is later used in production design, prefer `getJointPos` only as an offline guard candidate and validate return code, FK closure, joint continuity/limits, while recognizing it is not proven identical to ServoL's controller IK.
