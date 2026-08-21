# Task Ledger: openpi-v4-lerobot-rtc

## 0. Current Objective
Create a standalone `src/vla/openpi-client/execute_openpi_rokae_v4.py` and RTC-aware OpenPI/JAX server that implement the official LeRobot RTC architecture. V4 must not import, inherit, call, or use v3's chunk execution design; v3 is preserved only as an untouched historical executor.

## 1. Success Criteria
- [x] User-visible behavior: v4 supports the trained Cartesian OpenPI checkpoint and uses official RTC model guidance plus asynchronous queue replacement.
- [x] Tests: focused deterministic tests cover RTC chunk update/execution behavior without ROS, network, shared-memory writes, or robot motion.
- [x] Typecheck / lint: Python AST and Ruff checks pass for new/changed Python files.
- [ ] Build: no ROS/C++ build required unless discovery finds a contract change (not expected).
- [ ] Must not change: `execute_openpi_rokae_v3.py`, OpenPI core code, `third/lerobot`, robot driver, shared-memory layouts, servo services, period configuration, hardware limits, prompt, or action semantics.

## 2. Scope
### In scope
- Read the official Hugging Face LeRobot RTC documentation and local `third/lerobot` RTC implementation/tests.
- Add a v4 executor designed independently from v3.
- Implement the required existing robot I/O contracts directly; do not make v4 depend on v3.
- Add a standalone RTC-aware OpenPI/JAX server adapter without editing OpenPI core.
- Add focused non-hardware validation if needed.

### Out of scope
- Editing or vendoring LeRobot itself.
- Changing training configuration/checkpoints or starting robot motion.
- Changing servo periods, Cartesian workspace, speed/rotation limits, Home, gripper semantics, or prompt.

## 3. Plan
### Phase 1: Discovery
- [x] Read official RTC documentation and identify the exact algorithm/API.
- [x] Inspect local LeRobot RTC implementation and tests.
- [x] Map RTC inputs/outputs to the 30 Hz action / 125 Hz ServoL deployment layers (independent of v3 architecture).

### Phase 2: Implementation
- [x] Create v4 without modifying or importing v3.
- [x] Implement dependency-light LeRobot-style RTC queue, latency, prefix normalization, and weight primitives.
- [x] Implement asynchronous RTC inference lifecycle around the existing hardware contract.
- [x] Add model-side JAX prefix guidance in a standalone RTC server adapter.
- [x] Add CLI parameters only where RTC requires them, with safe validation.

### Phase 3: Verification
- [x] Run deterministic RTC unit tests without hardware.
- [x] Run AST and Ruff checks.
- [x] Confirm v3 hash/content is unchanged and inspect the complete v4 diff.

### Phase 4: Cleanup / Handoff
- [x] Record files changed, decisions, validation results, and exact dry-run/real-run commands.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-08-03 | Keep v3 immutable and create v4 as a separate executor. | Explicit user request and safe rollback path. | In-place v3 modification. |
| 2026-08-03 | Treat local `third/lerobot` as read-only reference. | User asked to find the implementation there; vendor edits are unnecessary and risky. | Modifying or copying broad LeRobot internals. |
| 2026-08-03 | Implement both a standalone v4 client and RTC-aware JAX server adapter. | User authorized the additional server/protocol needed for true RTC. | Calling client-side queue replacement “RTC”. |
| 2026-08-03 | V4 is architecturally independent of v3. | User explicitly stated v3 is imperfect and v4 must follow RTC rather than v3. | Importing v3 and overriding its inference worker/control loop. |
| 2026-08-04 | Use LeRobot's queue threshold of 30 for the 30-step ROKAE checkpoint and precompile both unguided/guided samplers before enabling servo. | Live dry-run evidence showed threshold 20 left only 0.67 s for the first guided JAX compilation, exhausting generation 1. Warmup isolates compilation from motion; threshold 30 then starts steady-state inference immediately. | Reusing the 1 s runtime stale watchdog for JAX compilation; threshold 20. |
| 2026-08-04 | Clear the RTC producer observation when camera freshness checks fail. | Reusing the last camera frame during a stale/skewed period would allow continued inference after the observation safety contract expired. | Leaving the previous observation installed until the action watchdog fires. |
| 2026-08-04 | Diagnose the perceived stop-go behavior before changing RTC or safety settings. | Live traces prove the RTC queue never held, while Cartesian feedback arrived in multi-second bursts and repeatedly saturated the existing 40 mm command-feedback lead limit. | Increasing/removing the safety limit or tuning RTC guidance before validating driver feedback cadence. |
| 2026-08-04 | Treat the 50 Hz jitter as a trajectory/feedback diagnosis, not an RTC queue-underflow problem. | Both recent 50 Hz traces have zero RTC holds and stable queue depth, but show larger chunk-boundary target jumps, frequent velocity reversals, bursty Cartesian feedback, and command-feedback separation up to 196 mm after the user effectively disabled the 40 mm lead guard. | Attributing all visible jitter to inference latency or increasing command frequency again. |
| 2026-08-04 | Prioritize restoring the 30 Hz policy time base and diagnosing the deterministic 42-tick Cartesian feedback cadence before tuning RTC strength. | The 20 Hz run feels smoother and reduces maximum discrete command acceleration, but it stretches a 30 Hz-trained action sequence and merely slows the same feedback-update pathology from about 0.84 s at 50 Hz to 2.10 s at 20 Hz. | Treating 20 Hz as proof that the RTC/action path is fixed, or increasing guidance weight without correcting state feedback. |
| 2026-08-04 | Treat RTC guidance, async overlap aggregation, and deployment action interpolation as three separate mechanisms. Evaluate interpolation first and async weighted aggregation only as a separate offline experiment. | Current LeRobot docs/code show RTC replaces the latency-trimmed queue using model-side prefix guidance; async inference instead aggregates equal-timestep overlaps; rollout interpolation linearly inserts commands and raises the control rate. Blindly stacking both RTC guidance and weighted aggregation would change the intended chunk semantics and may double-smooth or reduce reactivity. | Assuming RTC alone is a complete low-level trajectory generator; immediately combining every smoothing mechanism on hardware. |

## 5. Important Context
- Relevant files: `src/vla/openpi-client/execute_openpi_rokae_v3.py`, future `execute_openpi_rokae_v4.py`, `third/lerobot` RTC modules/tests.
- Related issue / PR: none.
- Related docs: https://huggingface.co/docs/lerobot/en/rtc
- Additional official docs reviewed: https://huggingface.co/docs/lerobot/en/async and https://huggingface.co/docs/lerobot/en/inference
- OpenPI main at commit `15a9616a00943ada6c20a0f158e3adb39df2ccac` (verified against remote `main` on 2026-08-03) has no RTC symbols or RTC sampler API. This is an upstream feature gap, not a stale checkout.
- True RTC requires original/model-space actions for prefix guidance and processed/physical actions for execution.
- The user subsequently changed both RTC actions and the Cartesian ServoL command writer to 20 Hz (`0.05 s`). Arm-state telemetry remains nominally 125 Hz (`0.008 s`). The latest driver and V4 ROS logs confirm that both processes loaded 50 ms Cartesian/action periods. The policy dataset/recording path is 30 Hz, so both 50 Hz and 20 Hz alter learned action time semantics.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Created task ledger and froze safety/deployment scope before discovery. | `docs/agent-plans/openpi-v4-lerobot-rtc.md` | Not yet run. |
| 2 | Verified official LeRobot RTC requires ActionQueue/LatencyTracker and model-side VJP prefix guidance; verified latest OpenPI main lacks RTC. | Ledger only | `git ls-remote` equals local `third/openpi` HEAD; RTC symbol search returned no matches. |
| 3 | User clarified that v4 must be independent of imperfect v3; implementation plan updated before code changes. | Ledger only | Scope review. |
| 4 | Added dependency-light RTC protocol/config, paired action queue, latency tracker, prefix normalization and schedules. | `src/vla/openpi-client/rtc_runtime.py`, `src/vla/openpi-client/test_rtc_runtime.py` | 5 focused tests passed; PyCompile and Ruff passed. |
| 5 | Added standalone OpenPI/JAX RTC websocket adapter. It extracts RTC metadata before OpenPI transforms, applies VJP prefix guidance at all 10 denoising steps, and returns both model-space and processed actions. | `src/vla/openpi-client/serve_openpi_rtc.py`, `src/vla/openpi-client/test_serve_openpi_rtc.py` | Combined 8 tests passed in `third/openpi` venv; Ruff passed. Production checkpoint was not loaded. |
| 6 | Resumed existing partial implementation; confirmed the only missing deliverable is the standalone Cartesian v4 executor and its mock-only tests. Existing RTC runtime/server files and v3 are treated as immutable inputs for this phase. | Ledger only | Re-read `AGENTS.md`, ledger, dirty-tree status, official RTC docs, and local LeRobot RTC executor/queue implementation. |
| 7 | Added standalone Cartesian v4 executor: RTC metadata handshake, async `RTCInferenceEngine`, real-time action clock, 125 Hz Cartesian filter, existing shm/servo/service contract, camera freshness clearing, and fail-closed watchdog. | `src/vla/openpi-client/execute_openpi_rokae_v4.py` | PyCompile, AST, Ruff and diff-check passed. Source checks confirm no v3 import or legacy chunk queue symbols. |
| 8 | Added deterministic v4 tests and extended RTC runtime coverage for cleared observations. | `src/vla/openpi-client/test_execute_openpi_rokae_v4.py`, `src/vla/openpi-client/rtc_runtime.py`, `src/vla/openpi-client/test_rtc_runtime.py` | System Python: 14 tests passed; OpenPI `.venv`: service adapter 3 tests passed and the 14 tests passed again. |
| 9 | Confirmed v3 remains unchanged after v4 implementation. | `src/vla/openpi-client/execute_openpi_rokae_v3.py` | SHA-256 `c4767666b17f71fa6053ee80ce1b03b2c8c506ecb204b359be8f3b44bb99aa59`. |
| 10 | Corrected the v4 client import to the official `openpi_client.websocket_client_policy` package path and documented the client-side `PYTHONPATH` requirement. | `src/vla/openpi-client/execute_openpi_rokae_v4.py` | Combined ROS/Conda environment imports `rclpy`, `cv2`, `arm_common`, and the qualified OpenPI client successfully. |
| 11 | Used live dry-run evidence to add servo-off two-generation RTC/JAX warmup, restore the official 30-step prefetch threshold, and explicitly open the gripper after Home using the confirmed `0=open, 1=closed` convention. | `src/vla/openpi-client/execute_openpi_rokae_v4.py`, `src/vla/openpi-client/test_execute_openpi_rokae_v4.py` | 15 focused tests passed; Ruff, PyCompile, and diff-check passed; v3 SHA-256 remained unchanged. |
| 12 | Analyzed the latest real-motion RTC traces. The 16.2 s run had 486/486 target updates, zero RTC holds, queue depth 20–29, 118 guided inferences, and 99–151 ms inference latency. However, 94.7% of commands were safety-limited, 78.6% were at least 39.5 mm ahead of feedback, and feedback stayed unchanged for 4.88 s and 4.21 s before 39.2 mm and 39.6 mm jumps. | Ledger only | Read-only AWK analysis of `logs/vla_cartesian_rtc_20260804_151335{,_steps.csv}`; inspected the v3/v4 filters and Cartesian arm-driver feedback/send loop. |
| 13 | Diagnosed two 50 Hz real-motion runs without changing code. The control loop held 49.8 Hz with zero RTC holds. Inference took 135–148 ms, so each generation executed about 7 actions, returned 22–23 usable actions after delay removal, and replaced roughly 15–16 unexecuted old actions. Chunk-boundary raw Cartesian jumps averaged 4.2–5.4 mm (max 14.7 mm) versus 1.4 mm within a chunk. Commands hit the 2 mm/tick speed ceiling on about 57% of transitions, reversed velocity direction 66–76 times in 6–7 s, and reached 9.9 m/s² discrete acceleration. Feedback remained bursty and command-feedback separation reached 196 mm. | Ledger only | Read-only AWK analysis of `logs/vla_cartesian_rtc_20260804_153807{,_steps.csv}` and `153834{,_steps.csv}`; ROS logs confirm both driver and V4 loaded 20 ms periods. |
| 14 | Compared three 20 Hz real-motion traces with 30/50 Hz traces. At 20 Hz the loop held 19.97 Hz with zero RTC holds; 138 ms inference maps to three actions, leaving seven post-delay guided prefix steps. The latest run reduced maximum discrete command acceleration to 3.85 m/s² versus 9.86 m/s² at 50 Hz, explaining the reduced visible jitter. However feedback was unchanged on 98.3% of samples, command-feedback separation still reached 203 mm, and significant Cartesian feedback updates occurred after an initial 8.36 s and then almost exactly every 42 control ticks (2.10 s at 20 Hz; the same 42-tick pattern was 0.84 s at 50 Hz). | Ledger only | Read-only AWK analysis of `logs/vla_cartesian_rtc_20260804_160241`, `160317`, and `160659`; ROS logs confirm driver and V4 both loaded 50 ms periods. |
| 15 | Cross-checked current official RTC, async-inference, and rollout-inference documentation against local LeRobot. Current V4 already has RTC's asynchronous producer, dynamic delay, guided leftover prefix, and latency-trimmed full queue replacement. Official async adds timestamp-overlap aggregation (`weighted_average` defaults to 0.3 old + 0.7 new), while rollout separately exposes linear `interpolation_multiplier` to raise dispatch rate between policy actions. Neither mechanism repairs stale/bursty robot feedback. | Ledger only | Read-only retrieval of the three official Markdown pages; inspected `policies/rtc/action_queue.py`, `async_inference/{configs,robot_client}.py`, and `utils/action_interpolator.py`. |

## 7. Validation Commands
```bash
python3 - <<'PY'
import ast
from pathlib import Path
for name in ("execute_openpi_rokae_v3.py", "execute_openpi_rokae_v4.py"):
    path = Path("src/vla/openpi-client") / name
    ast.parse(path.read_text())
    print(path, "AST OK")
PY

ruff check --no-cache src/vla/openpi-client/execute_openpi_rokae_v4.py

PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q \
  src/vla/openpi-client/test_rtc_runtime.py \
  src/vla/openpi-client/test_execute_openpi_rokae_v4.py

# OpenPI/JAX adapter tests (the repository OpenPI environment has JAX).
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 third/openpi/.venv/bin/python -m pytest -q \
  src/vla/openpi-client/test_serve_openpi_rtc.py

python3 -m py_compile \
  src/vla/openpi-client/execute_openpi_rokae_v4.py \
  src/vla/openpi-client/rtc_runtime.py

ruff check --no-cache \
  src/vla/openpi-client/execute_openpi_rokae_v4.py \
  src/vla/openpi-client/rtc_runtime.py \
  src/vla/openpi-client/test_execute_openpi_rokae_v4.py \
  src/vla/openpi-client/test_rtc_runtime.py
```

## 8. Open Questions / Blockers
- Why does `shmArmOut.left_arm_cart` still update in large bursts at 50 Hz (including 29–78 mm single-sample jumps)? The arm-driver terminal output is needed to distinguish rejected IK targets, state-read failures, command-send failures, and delayed SDK feedback.
- At 50 Hz, the maximum tracked inference delay is eight action ticks while `execution_horizon=10`; with the exponential schedule, only about two to three post-delay actions retain nonzero prefix guidance. This explains reduced time-domain overlap but has not yet been changed or experimentally isolated.
- Why do significant `shmArmOut.left_arm_cart` updates recur at an almost exact 42-control-tick cadence across 20 Hz and 50 Hz runs? This points to a deterministic driver/SDK state-read issue rather than RTC scheduling; return codes and timestamps around `updateRobotState`/`getStateData(tcpPose_m)` are not currently logged.

## 9. Next Step
First diagnose the 42-tick Cartesian feedback cadence at the driver/SDK boundary. Then evaluate a split-rate architecture—30 Hz RTC action consumption to match training, with a separately validated faster ServoL writer/interpolator—before tuning RTC guidance or queue thresholds.
