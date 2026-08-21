# Task Ledger: v6-1-openpi-smoothing

## 0. Current Objective
Implement a V6.1 OpenPI executor variant that reduces the stop-go behavior of `execute_openpi_rokae_v6.py` while preserving the existing absolute joint plus gripper action contract.

## 1. Success Criteria
- [ ] User-visible behavior: V6.1 reduces avoidable pauses between chunk segments compared with V6 by improving plan handoff / prefetch behavior without changing the action-space contract.
- [ ] Tests: Focused Python validation for touched files passes.
- [ ] Typecheck / lint: Touched Python files compile cleanly.
- [ ] Build: No ROS/C++ build is required unless touched code crosses into driver paths; otherwise record why it was unnecessary.
- [ ] Must not change: Shared-memory layout, robot SDK interfaces, gripper semantics, or the underlying 8-dim absolute-joint OpenPI action interpretation.

## 2. Scope
### In scope
- `src/vla/openpi-client/execute_openpi_rokae_v6.py`
- `src/vla/openpi-client/execute_openpi_rokae_v61.py`
- Small focused tests if needed

### Out of scope
- Driver-side ServoJ/C++ changes
- Switching to Cartesian action semantics
- Large refactors of the V6 async worker architecture unrelated to stop-go behavior

## 3. Plan
### Phase 1: Discovery
- [x] Inspect V6 timing defaults, async worker behavior, chunk expiry, and hold path.

### Phase 2: Implementation
- [x] Create V6.1 with minimal changes that reduce plan-expiry holds and make chunk handoff smoother.

### Phase 3: Verification
- [x] Run focused Python compile/tests for V6.1.

### Phase 4: Cleanup / Handoff
- [x] Record decisions, residual risks, and exact runtime knobs to try on hardware.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-09 | Keep V6.1 as a new versioned script rather than rewriting V6 in place. | The repo already tracks multiple VLA executor variants and the user explicitly asked for a 6.1 iteration. | Silent in-place changes to `execute_openpi_rokae_v6.py`. |
| 2026-07-09 | Address stop-go primarily by extending the current valid chunk tail when the replacement chunk is late, instead of immediately entering `hold_wait_plan`. | V6 already receives valid 30-row chunks but defaults to executing only 15 rows. If the next async result misses that handoff window, the current code holds still even though valid later rows remain available. | Only increasing velocity/filter gains; changing driver-side ServoJ logic; forcing full 30/30 open-loop execution. |
| 2026-07-09 | Increase V6.1 default `prefetch_actions` from 6 to 12. | `6 * 33.3ms` gives only about 200ms slack, which is often too small for real OpenPI inference latency and leads to chunk expiry gaps. | Leaving prefetch at 6 and relying only on late extension. |
| 2026-07-09 | Add continuity-based chunk handoff in V6.1, selecting the best early row of the next chunk against `last_cmd_rad` instead of always starting from row 0. | Runtime logs from `vla_20260709_132327` showed almost no mid-run `hold_wait_plan`; the dominant stop-go cause is that each new chunk starts from an older observation close to `actual`, while the ServoJ command stream is already several rows ahead. | Only enabling async-age compensation; only raising velocity limits; leaving row-0 handoff unchanged. |

## 5. Important Context
- Relevant files: `src/vla/openpi-client/execute_openpi_rokae_v6.py`, `src/vla/openpi-client/VLA_execute.md`
- Related docs: `src/vla/openpi-client/VLA_execute.md`
- Known risks:
  - True smoothness still depends on live inference latency and robot following behavior.
  - The workspace is dirty; changes must stay tightly scoped to V6.1.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Initial diagnosis: V6 defaults execute only `15/30` actions, prefetch with only `6` actions of slack (~200ms at 30Hz), and falls back to `hold_wait_plan` whenever the current plan expires before a new chunk is ready. | `src/vla/openpi-client/execute_openpi_rokae_v6.py` | File inspection only |
| 2 | Created `execute_openpi_rokae_v61.py` from V6 and added late chunk-tail extension plus more aggressive prefetch defaults. V6.1 now extends the current valid chunk by configurable extra rows when the next chunk is late, instead of immediately stopping. | `src/vla/openpi-client/execute_openpi_rokae_v61.py` | `python3 -m py_compile src/vla/openpi-client/execute_openpi_rokae_v6.py src/vla/openpi-client/execute_openpi_rokae_v61.py`; `git diff --check -- docs/agent-plans/v6-1-openpi-smoothing.md src/vla/openpi-client/execute_openpi_rokae_v61.py src/vla/openpi-client/execute_openpi_rokae_v6.py` |
| 3 | Reviewed the real V6 runtime logs (`logs/vla_20260709_132327*`). They showed only startup `hold_wait_plan`, but frequent command saturation at `10deg/s` and chunk handoffs where row 0 matched `actual` better than `last_cmd`. On that log, the best early handoff row within the first 8 rows averaged `5.76`, with average `|row0 - last_cmd| = 3.70deg` versus `|best_row - last_cmd| = 2.29deg`. Updated V6.1 to continuity-align the next chunk by searching the first 8 rows for the best match to the current command trajectory, and added logging for `start_row`. | `src/vla/openpi-client/execute_openpi_rokae_v61.py`, `docs/agent-plans/v6-1-openpi-smoothing.md` | `python3 -m py_compile src/vla/openpi-client/execute_openpi_rokae_v61.py`; `git diff --check -- src/vla/openpi-client/execute_openpi_rokae_v61.py` |

## 7. Validation Commands
```bash
python3 -m py_compile src/vla/openpi-client/execute_openpi_rokae_v6.py src/vla/openpi-client/execute_openpi_rokae_v61.py
git diff --check -- docs/agent-plans/v6-1-openpi-smoothing.md src/vla/openpi-client/execute_openpi_rokae_v61.py src/vla/openpi-client/execute_openpi_rokae_v6.py
python3 -m py_compile src/vla/openpi-client/execute_openpi_rokae_v61.py
git diff --check -- src/vla/openpi-client/execute_openpi_rokae_v61.py
```

## 8. Open Questions / Blockers
- [ ] Whether the updated continuity handoff is sufficient on hardware, or whether the next bottleneck is still the conservative `max_vel_deg_s=10` command limiter.

## 9. Next Step
Codex next does exactly one thing: have the user run `execute_openpi_rokae_v61.py` and inspect `start_row=...`, `continuity=...`, `servo_clip=...`, and any remaining `hold_wait_plan` in the new logs.
