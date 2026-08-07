# OpenPI Final VLA Cartesian Executor Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the V5 client with one standalone Final RTC Cartesian executor that starts only Arm `vla_cart` and independently honors action, interpolation, Cartesian-writer, and Arm SDK periods.

**Architecture:** Start from the tested standalone V4 client implementation, inline the tested V5 SE(3) interpolation behavior, and remove every V2/V3/V4 runtime dependency from the new Final file. A small monotonic deadline primitive keeps interpolation and shared-memory writer schedules independent, while the existing RTC action clock remains driven by `action_period_s`.

**Tech Stack:** Python 3, ROS 2 Humble/rclpy, NumPy, OpenPI websocket client, local `rtc_runtime.py`, System V shared memory, pytest/unittest.

---

## File Structure

- Create `src/vla/openpi-client/execute_openpi_rokae_final.py`: complete Final ROS/RTC/SE(3)/Servo entrypoint.
- Create `src/vla/openpi-client/test_execute_openpi_rokae_final.py`: Final dependency, Servo, parser, deadline, interpolation and handoff tests.
- Delete `src/vla/openpi-client/execute_openpi_rokae_v5.py`: remove the superseded runtime entrypoint.
- Delete `src/vla/openpi-client/test_execute_openpi_rokae_v5.py`: remove compatibility-only V5 plan tests unused by RTC Final.
- Delete `src/vla/openpi-client/test_execute_openpi_rokae_v5_rtc_interp.py`: tests migrate to the Final test file.
- Modify `src/vla/openpi-client/serve_openpi_rtc.py`: replace stale V4 client diagnostic with Final.
- Modify `VLA_execute.sh`: replace the active V4/V5 examples with one Final `vla_cart` command.
- Modify `tests/test_rokae_rl_cartesian_servo_static.py`: include Final in the explicit profile/service consumer assertion.
- Update `docs/agent-plans/openpi-final-vla-cart-executor.md`: durable progress and validation evidence.

### Task 1: Establish the Final dependency and Servo contract

**Files:**
- Create: `src/vla/openpi-client/test_execute_openpi_rokae_final.py`
- Test: `src/vla/openpi-client/test_execute_openpi_rokae_final.py`

- [ ] **Step 1: Write the failing static contract test**

```python
import pathlib

CLIENT_DIR = pathlib.Path(__file__).resolve().parent
FINAL = CLIENT_DIR / "execute_openpi_rokae_final.py"


def test_final_entrypoint_exists_and_has_no_versioned_runtime_dependency():
    assert FINAL.exists(), "Final VLA entrypoint is missing"
    source = FINAL.read_text()
    for old in (
        "execute_openpi_rokae_v2",
        "execute_openpi_rokae_v3",
        "execute_openpi_rokae_v4",
        "execute_openpi_rokae_v5",
    ):
        assert old not in source
    assert '"/arm/switch_servo_vla_cart"' in source
    assert '"/arm/switch_servo_vla_joint"' not in source
    assert '"/arm/switch_servo_rl_cart"' not in source
```

- [ ] **Step 2: Run the test and verify RED**

Run:

```bash
python3 -m pytest -q \
  src/vla/openpi-client/test_execute_openpi_rokae_final.py::test_final_entrypoint_exists_and_has_no_versioned_runtime_dependency
```

Expected: FAIL with `Final VLA entrypoint is missing`.

- [ ] **Step 3: Mechanically seed the standalone Final file from V4**

Copy `execute_openpi_rokae_v4.py` to `execute_openpi_rokae_final.py`, then make these exact contract changes:

```python
SERVO_CHOICES = ("auto", "vla_cart", "none")
SERVO_SERVICE = "/arm/switch_servo_vla_cart"
```

Create one SwitchServo client, resolve `auto` to `vla_cart`, and make startup,
shutdown and Home call only that client. Rename user-facing V4 strings and the
ROS node name to `rokae_vla_final`.

- [ ] **Step 4: Run the static test and verify GREEN**

Run the Task 1 Step 2 command. Expected: PASS.

### Task 2: Preserve the tested RTC, Cartesian safety and Home behavior

**Files:**
- Modify: `src/vla/openpi-client/test_execute_openpi_rokae_final.py`
- Modify: `src/vla/openpi-client/execute_openpi_rokae_final.py`

- [ ] **Step 1: Add failing behavior tests**

Import Final after the existence test and add:

```python
def test_parser_resolves_auto_to_vla_cart(monkeypatch):
    monkeypatch.setenv("ROKAE_VLA_ALLOW_MOTION", "1")
    args = final.parse_args(["--servo", "auto"])
    assert args.resolved_servo == "vla_cart"


def test_home_handoff_engages_only_vla_cart(monkeypatch):
    calls = []
    node = FakeMotionNode(calls)
    monkeypatch.setattr(final.time, "sleep", lambda _seconds: None)
    final.home_servo_handoff(node, servos_already_disabled=True)
    assert calls == [
        ("home",),
        ("gripper", final.GRIPPER_OPEN),
        ("hold",),
        ("servo", True),
        ("hold",),
    ]
```

The fake node implements the real Final node's zero-alias `switch_servo(enabled)` API.

- [ ] **Step 2: Run the two tests and verify RED**

Expected: parser still resolves to `rl` and/or handoff still passes an old Servo alias.

- [ ] **Step 3: Implement the zero-alias Servo API**

Use:

```python
def switch_servo(self, enabled: bool) -> bool:
    request = self.runtime.SwitchServo.Request()
    request.servo_mode = bool(enabled)
    result = self._call(
        self.switch_servo_client,
        request,
        SERVO_SERVICE,
        10.0,
    )
    success = result is not None and bool(getattr(result, "success", False))
    self.servo_engaged = bool(enabled and success)
    return success
```

`disable_servo(required)` calls this method with `False`; `close()` uses the
same fail-safe path. Keep RTC metadata validation, state conversion,
`CartesianCommandFilter`, camera freshness and motion authorization unchanged.

- [ ] **Step 4: Run all Final tests and verify GREEN**

Run `python3 -m pytest -q src/vla/openpi-client/test_execute_openpi_rokae_final.py`.

### Task 3: Inline V5 SE(3) interpolation with independent deadlines

**Files:**
- Modify: `src/vla/openpi-client/test_execute_openpi_rokae_final.py`
- Modify: `src/vla/openpi-client/execute_openpi_rokae_final.py`

- [ ] **Step 1: Add failing interpolation/deadline tests**

Migrate the V5 tests for linear XYZ, shortest-path quaternion SLERP,
retargeting continuity and binary gripper. Add this deadline test:

```python
def test_periodic_deadlines_remain_independent():
    interpolation = final.PeriodicDeadline(0.008, start_time=0.0)
    writer = final.PeriodicDeadline(1.0 / 30.0, start_time=0.0)

    assert interpolation.poll(0.0).due
    assert writer.poll(0.0).due
    assert interpolation.poll(0.008).due
    assert not writer.poll(0.008).due
    assert writer.poll(1.0 / 30.0).due
```

Also statically assert that Final loads all of:

```text
vla.inference.action_period_s
vla.inference.interpolation_period_s
vla.inference.cart_writer_period_s
arm.vla_cart.servo_period_s
```

- [ ] **Step 2: Run the new tests and verify RED**

Expected: missing `SE3ActionInterpolator` and `PeriodicDeadline`.

- [ ] **Step 3: Implement the interpolation and deadline primitives**

Inline V5's `InterpolatedAction`, `_validated_action`,
`SE3ActionInterpolator`, and cadence validation. Add:

```python
@dataclass(frozen=True)
class DeadlinePoll:
    due: bool
    skipped: int


class PeriodicDeadline:
    def __init__(self, period_s: float, start_time: float | None = None):
        if not math.isfinite(period_s) or period_s <= 0.0:
            raise ValueError("period_s must be finite and > 0")
        self.period_s = float(period_s)
        self.next_tick = time.monotonic() if start_time is None else float(start_time)

    def poll(self, now: float) -> DeadlinePoll:
        if now < self.next_tick:
            return DeadlinePoll(False, 0)
        due = max(1, int(math.floor((now - self.next_tick) / self.period_s)) + 1)
        self.next_tick += due * self.period_s
        return DeadlinePoll(True, max(0, due - 1))
```

- [ ] **Step 4: Replace the V4 hold loop with Final scheduling**

At startup read and retain:

```python
self.action_period_s = float(config.vla.inference.action_period_s)
self.interpolation_period_s = float(config.vla.inference.interpolation_period_s)
self.write_period_s = float(config.vla.inference.cart_writer_period_s)
self.arm_servo_period_s = float(config.arm.vla_cart.servo_period_s)
self.arm_lookahead_s = float(config.arm.vla_cart.lookahead_s)
self.arm_gain = float(config.arm.vla_cart.gain)
```

The control loop uses separate `PeriodicDeadline` instances. On an
interpolation deadline it refreshes `latest_interpolated`; on a writer deadline
it passes that latest value through `CartesianCommandFilter` and writes shared
memory. Use the writer period, not the interpolation period, to construct the
safety filter so speed caps are per actual command write.

- [ ] **Step 5: Run all Final interpolation/deadline tests and verify GREEN**

Run `python3 -m pytest -q src/vla/openpi-client/test_execute_openpi_rokae_final.py`.

### Task 4: Remove V5 and update direct operator references

**Files:**
- Delete: `src/vla/openpi-client/execute_openpi_rokae_v5.py`
- Delete: `src/vla/openpi-client/test_execute_openpi_rokae_v5.py`
- Delete: `src/vla/openpi-client/test_execute_openpi_rokae_v5_rtc_interp.py`
- Modify: `src/vla/openpi-client/serve_openpi_rtc.py`
- Modify: `VLA_execute.sh`
- Modify: `tests/test_rokae_rl_cartesian_servo_static.py`

- [ ] **Step 1: Add failing repository contract assertions**

Extend the Final test:

```python
def test_v5_entrypoint_is_removed_and_historical_versions_remain():
    assert not (CLIENT_DIR / "execute_openpi_rokae_v5.py").exists()
    for version in ("v2", "v3", "v4"):
        assert (CLIENT_DIR / f"execute_openpi_rokae_{version}.py").exists()
```

Extend the static Arm/VLA consumer test so Final must contain the exact
`/arm/switch_servo_vla_cart` service.

- [ ] **Step 2: Run repository tests and verify RED**

Expected: V5 still exists and current launch examples still name V4/V5.

- [ ] **Step 3: Remove V5 files and update current references**

Change the RTC server error to:

```python
f"request is missing {RTC_REQUEST_KEY!r}; use execute_openpi_rokae_final.py"
```

Replace the active VLA client block in `VLA_execute.sh` with:

```bash
export ROKAE_VLA_ALLOW_MOTION=1
python3 src/vla/openpi-client/execute_openpi_rokae_final.py \
  --action-space cartesian \
  --servo vla_cart \
  --server-host 127.0.0.1 \
  --server-port 8000 \
  --execution-horizon 10 \
  --max-guidance-weight 10.0 \
  --prefix-attention-schedule exp \
  --rtc-queue-threshold 30 \
  --rtc-warmup-timeout-s 120
```

Do not carry the historical unsafe `--max-command-feedback-gap-m 10.0`
override into the Final command; retain the tested 0.040 m default.

- [ ] **Step 4: Run Final and repository contract tests and verify GREEN**

Run:

```bash
python3 -m pytest -q \
  src/vla/openpi-client/test_execute_openpi_rokae_final.py \
  tests/test_rokae_rl_cartesian_servo_static.py
```

### Task 5: Full hardware-free verification and handoff

**Files:**
- Modify: `docs/agent-plans/openpi-final-vla-cart-executor.md`

- [ ] **Step 1: Run focused regression tests**

```bash
python3 -m pytest -q \
  src/vla/openpi-client/test_execute_openpi_rokae_final.py \
  src/vla/openpi-client/test_execute_openpi_rokae_v4.py \
  src/vla/openpi-client/test_rtc_runtime.py \
  src/vla/openpi-client/test_serve_openpi_rtc.py \
  tests/test_rokae_rl_cartesian_servo_static.py
```

Expected: all pass.

- [ ] **Step 2: Run syntax and CLI validation**

```bash
python3 -m py_compile \
  src/vla/openpi-client/execute_openpi_rokae_final.py \
  src/vla/openpi-client/rtc_runtime.py \
  src/vla/openpi-client/serve_openpi_rtc.py

python3 src/vla/openpi-client/execute_openpi_rokae_final.py --help
```

Expected: exit code 0 without importing ROS/OpenPI runtime-only dependencies.

- [ ] **Step 3: Verify source and config contract**

```bash
rg -n "execute_openpi_rokae_v[2345]|switch_servo_vla_joint|switch_servo_rl_cart" \
  src/vla/openpi-client/execute_openpi_rokae_final.py
python3 -m json.tool src/config/period_config/period_config.json >/dev/null
git diff --check
```

Expected: `rg` has no matches, JSON parses, and task-owned diff has no whitespace errors.

- [ ] **Step 4: Record validation and provide launch commands**

Update the ledger with exact test counts and remaining hardware-only checks.
Provide separate terminal commands for cameras/driver, Arm, RTC server using
`pi05_rokae_cartesian_image_lora_v1` checkpoint 49999, and Final client.

