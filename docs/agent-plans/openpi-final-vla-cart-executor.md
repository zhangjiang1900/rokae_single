# Task Ledger: OpenPI Final VLA Cartesian executor

## 0. Current Objective

Replace the V5 entrypoint with a standalone Final OpenPI RTC Cartesian executor
that depends on `rtc_runtime.py` but no V2/V3/V4 implementation, uses the
`vla_cart` Arm service, and honors all package-owned VLA timing fields.

## 1. Success Criteria

- [ ] User-visible behavior: `execute_openpi_rokae_final.py` is the only latest VLA client entrypoint.
- [ ] Dependency boundary: Final has no import/runtime dependency on V2, V3, or V4.
- [ ] Servo: motion engages only `/arm/switch_servo_vla_cart` and retains explicit motion authorization.
- [ ] Timing: action, interpolation, Cartesian writer, and Arm SDK periods remain owner-specific and visible.
- [ ] Tests: focused Final/RTC/SE(3) tests pass after verified RED failures.
- [ ] Syntax / CLI: Python compilation and `--help` pass.
- [ ] Must not change: checkpoint action semantics, RTC server inference, safety limits, shared-memory layout, or robot hardware limits.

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
- [ ] Write and run failing Final dependency/Servo/timing tests.
- [ ] Create standalone Final with V4 base behavior and V5 SE(3) interpolation.
- [ ] Remove V5 entrypoint and update direct server/docs references.

### Phase 3: Verification

- [ ] Run focused Final, RTC, V4/V5 compatibility and period tests.
- [ ] Run Python compile and CLI checks.
- [ ] Run hardware-free server/checkpoint or dry-run preflight where dependencies permit.

### Phase 4: Cleanup / Handoff

- [ ] Inspect final diff for unrelated changes.
- [ ] Provide exact server, Arm and Final client launch commands.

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

## 7. Validation Commands

```bash
python3 -m unittest -v \
  src/vla/openpi-client/test_execute_openpi_rokae_v45.py \
  src/vla/openpi-client/test_execute_openpi_rokae_v51.py \
  src/vla/openpi-client/test_rtc_runtime.py \
  tests/test_rokae_vla_cartesian_contract.py

python3 -m py_compile \
  src/vla/openpi-client/execute_openpi_rokae_final.py \
  src/vla/openpi-client/rtc_runtime.py \
  src/vla/openpi-client/serve_openpi_rtc.py

python3 src/vla/openpi-client/execute_openpi_rokae_final.py --help
```

## 8. Open Questions / Blockers

- None at design approval. Hardware motion remains operator-only.

## 9. Next Step

Self-review the implementation plan, then execute Task 1 inline with a verified RED test.
