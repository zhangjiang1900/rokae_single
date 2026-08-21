# Task Ledger: OpenPI Final VLA Cartesian executor

## 0. Current Objective

Replace the V5 entrypoint with a standalone Final OpenPI RTC Cartesian executor
that depends on `rtc_runtime.py` but no V2/V3/V4 implementation, uses the
`vla_cart` Arm service, and honors all package-owned VLA timing fields.

## 1. Success Criteria

- [x] User-visible behavior: `execute_openpi_rokae_final.py` is the only latest VLA client entrypoint.
- [x] Dependency boundary: Final has no import/runtime dependency on V2, V3, or V4.
- [x] Servo: motion engages only `/arm/switch_servo_vla_cart` and retains explicit motion authorization.
- [x] Timing: action, interpolation, Cartesian writer, and Arm SDK periods remain owner-specific and visible.
- [x] Tests: focused Final/RTC/SE(3) tests pass after verified RED failures.
- [x] Syntax / CLI: Python compilation and `--help` pass.
- [x] Must not change: checkpoint action semantics, RTC server inference, safety limits, shared-memory layout, or robot hardware limits.

## 2. Scope

### In scope

- Final executor and its direct tests/operator documentation.
- Updating the RTC server's stale client-name diagnostic.
- Exact launch commands for checkpoint 49999.

### Out of scope

- Changing V2/V3/V4 historical behavior.
- Changing `rtc_runtime.py` or model-side RTC math unless a failing compatibility test proves it necessary.
- Changing period values, Arm driver behavior, safety limits, checkpoint files, or OpenPI training config.
- Automated robot motion.

## 3. Plan

### Phase 1: Discovery and design

- [x] Audit V5/V4 imports, timing sources, Servo mapping, checkpoint and OpenPI config.
- [x] Obtain user approval for the standalone Final design.
- [x] Record the approved design and durable task ledger.

### Phase 2: Implementation

- [x] Write the detailed TDD implementation plan.
- [x] Write and run failing Final dependency/Servo/timing tests.
- [x] Create standalone Final with V4 base behavior and V5 SE(3) interpolation.
- [x] Remove V5 entrypoint and update direct server/docs references.

### Phase 3: Verification

- [x] Run focused Final, RTC, V4 compatibility and period tests.
- [x] Run Python compile and CLI checks.
- [x] Run hardware-free server/checkpoint/config preflight where dependencies permit.

### Phase 4: Cleanup / Handoff

- [x] Inspect final diff for unrelated changes.
- [x] Provide exact server, Arm and Final client launch commands.

## 4. Decisions

| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-08-07 | One standalone `execute_openpi_rokae_final.py`. | The operator wants a single definitive entrypoint with no old-version dependency. | Reusing V4 violates isolation; extracting another core module adds an unwanted runtime layer. |
| 2026-08-07 | Remove V5 entrypoint without a wrapper. | Avoid two latest entrypoints and hidden compatibility behavior. | Keeping a V5 wrapper. |
| 2026-08-07 | Preserve V2/V3/V4 unchanged as historical scripts. | They remain available for reference but cannot affect Final. | Deleting historical scripts or continuing to import them. |
| 2026-08-07 | Keep timing owners independent. | Existing schema intentionally separates inference, writer, interpolation, System and Arm periods. | Forcing all values equal or hardcoding a cadence. |

## 5. Important Context

- Design: `docs/superpowers/specs/2026-08-07-openpi-final-vla-cart-executor-design.md`.
- V5 currently imports V4 as `v4`; V4 itself imports only `rtc_runtime.py` from the versioned client family.
- Current JSON: action 1/30 s, interpolation 0.008 s, Cartesian writer 0.008 s, Arm `vla_cart` ServoL 1/30 s.
- Checkpoint exists at `/home/zj/rokae_single/openpi/checkpoints/pi05_rokae_cartesian_image_lora_v1/rokae_cartesian_image_v1_official_clean/49999`.
- Training config name is `pi05_rokae_cartesian_image_lora_v1`.
- The worktree contains extensive unrelated user changes; only task-owned files may be staged or edited.

## 6. Progress Log

| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Audited old-version dependencies, Servo aliases, period ownership and checkpoint config. | Read-only inspection | V5 imports V4; checkpoint and config name confirmed. |
| 2 | Recorded the user-approved standalone Final design. | Design and ledger | Placeholder, scope, dependency and consistency review passed. |
| 3 | Wrote the inline, TDD implementation plan with exact file ownership and validation commands. | Implementation plan and ledger | Spec coverage, placeholder, file and type-consistency review passed. |
| 4 | Added a failing Final existence/dependency/Servo contract, then created the standalone Final base and zero-alias `vla_cart` service path. | Final executor and Final tests | RED: missing Final. GREEN: dependency contract passed; parser/Home suite 5/5 passed. |
| 5 | Inlined SE(3) interpolation and independent monotonic action/interpolation/writer deadlines; loaded Arm `vla_cart` SDK values for runtime summary only. | Final executor and Final tests | RED: 6 missing interpolation/period tests plus missing loop deadlines. GREEN: Final suite 12/12, then 14/14 passed. |
| 6 | Removed V5 entrypoint/tests, preserved V2/V3/V4, and updated current RTC server/launcher/Arm consumer references. | V5 files, server, launcher, static tests | RED: V5 present and stale server/launcher names. GREEN: Final + Arm contract 29/29 passed. |
| 7 | Completed hardware-free verification and checkpoint/config inspection. | Task-owned sources and tests | Client/RTC/static 44/44 passed; OpenPI server 3/3 passed; py_compile and Final `--help` passed; checkpoint 49999 exists and config reports action horizon 30. |
| 8 | Diagnosed the operator's `typing_extensions` startup failure without starting ROS nodes or robot motion. | Runtime environment only | `PYTHONNOUSERSITE=1` hides the only installed `typing_extensions` copy in `~/.local`; after `unset PYTHONNOUSERSITE`, the OpenPI WebSocket client and all Final runtime dependencies import successfully and the configured 30/125/125/30 Hz periods load. |
| 9 | Differentially diagnosed the reported stop-and-go motion against `/home/zj/rokae_sampler_export`. | Read-only comparison of backup/current VLA, Arm configuration, and captured runtime logs | RTC runtime and server behavior are unchanged; filters match; both clients consume actions at 30 Hz and write at 125 Hz. The backup Arm Cartesian ServoL ran at 125 Hz, while current `vla_cart` runs at 30 Hz. Captured feedback repeats on 76.0% of current 8 ms rows versus 1.5% in the backup run; RTC queues never empty and no action interval exceeds 50 ms. |
| 10 | Analyzed the operator's follow-up 8 ms ServoL run and the proposed SDK/control-loop period split. | Read-only SDK header/example, Arm timing path, and `17:58:03` Final logs | SDK documents `ServoJ_T` as the command-call period and `lookahead` as the speed-limiting preview; its ServoL example uses one `planPeriod` for `ServoJ_T`, lookahead, trajectory sampling, and `sendCommand`. The new run has continuous RTC supply but larger generation-boundary targets (5.90 mm median/12.23 mm P95 versus backup 4.17/7.89 mm) and 92.8% safety-limited writes. Recommended first A/B is `T=8 ms`, Arm send=8 ms, lookahead=33.333 ms; `T=33.333 ms` with 8 ms sends remains an unsupported experimental split pending vendor confirmation. |

## 7. Validation Commands

```bash
PYTHONNOUSERSITE=1 python3 -m pytest -q \
  src/vla/openpi-client/test_execute_openpi_rokae_final.py \
  src/vla/openpi-client/test_execute_openpi_rokae_v4.py \
  src/vla/openpi-client/test_rtc_runtime.py \
  tests/test_rokae_rl_cartesian_servo_static.py

PYTHONNOUSERSITE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  /home/zj/openpi/.venv/bin/python -m pytest -q \
  src/vla/openpi-client/test_serve_openpi_rtc.py

python3 -m py_compile \
  src/vla/openpi-client/execute_openpi_rokae_final.py \
  src/vla/openpi-client/rtc_runtime.py \
  src/vla/openpi-client/serve_openpi_rtc.py

python3 src/vla/openpi-client/execute_openpi_rokae_final.py --help
```

## 8. Open Questions / Blockers

- No software blocker. Real camera, service and robot-motion validation remains operator-only.
- Build and pytest commands still require `PYTHONNOUSERSITE=1` because user-site pytest/setuptools packages conflict with the ROS/system Python stack.
- The `rokae` runtime currently obtains `typing_extensions` and `websockets` from the user site, so Final must run with `PYTHONNOUSERSITE` unset unless those dependencies are later installed directly into that Conda environment.
- Motion-quality blocker: current `arm.vla_cart.sdk.servo_period_s/lookahead_s` are `0.03333333333333333`, but the known-good exported V5 used `0.008` for Cartesian ServoL. Restoring the actual 125 Hz interpolation-consumer path requires explicit operator confirmation because this changes hardware servo timing.
- The operator has now tested `vla_cart` at `T/lookahead=8 ms`: stop-and-go decreased but high-frequency jitter increased. The SDK contract supports independently increasing lookahead while retaining the 8 ms command period; it does not document calling `sendCommand` every 8 ms while declaring `ServoJ_T=33.333 ms`.

## 9. Next Step

Await operator choice/confirmation for the recommended controlled A/B: keep `arm.vla_cart.sdk.servo_period_s=0.008`, set only `lookahead_s=0.03333333333333333`, restart Arm, then compare the same motion/log metrics. Do not introduce a separate 8 ms Arm send period with `ServoJ_T=33.333 ms` until that mismatch is explicitly approved as an experiment.
