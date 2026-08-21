#!/usr/bin/env python3
"""Dependency-light runtime primitives for OpenPI Real-Time Chunking.

The queue and latency behavior follows LeRobot's RTC inference engine, but uses
NumPy so the ROS client does not need PyTorch or the LeRobot package installed.
Model-side flow-matching guidance lives in ``serve_openpi_rtc.py``.
"""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Any, Callable, Protocol

import numpy as np


RTC_PROTOCOL_VERSION = 1
RTC_REQUEST_KEY = "openpi_rtc"
RTC_ORIGINAL_ACTIONS_KEY = "rtc_original_actions"
RTC_RESPONSE_INFO_KEY = "rtc_info"
RTC_SCHEDULES = ("zeros", "ones", "linear", "exp")


@dataclass(frozen=True)
class RTCConfig:
    """Inference-time settings shared by the Final client and RTC server."""

    execution_horizon: int = 10
    max_guidance_weight: float = 10.0
    prefix_attention_schedule: str = "exp"

    def __post_init__(self) -> None:
        if self.execution_horizon <= 0:
            raise ValueError("execution_horizon must be > 0")
        if not math.isfinite(self.max_guidance_weight) or self.max_guidance_weight <= 0:
            raise ValueError("max_guidance_weight must be finite and > 0")
        if self.prefix_attention_schedule not in RTC_SCHEDULES:
            raise ValueError(
                "prefix_attention_schedule must be one of "
                f"{RTC_SCHEDULES}, got {self.prefix_attention_schedule!r}"
            )


class LatencyTracker:
    """Track recent non-negative inference latencies in seconds."""

    def __init__(self, maxlen: int = 100) -> None:
        if maxlen <= 0:
            raise ValueError("maxlen must be > 0")
        self._values: deque[float] = deque(maxlen=maxlen)

    def reset(self) -> None:
        self._values.clear()

    def add(self, latency_s: float) -> None:
        value = float(latency_s)
        if math.isfinite(value) and value >= 0.0:
            self._values.append(value)

    def maximum(self) -> float:
        return max(self._values, default=0.0)

    def percentile(self, quantile: float) -> float:
        if not self._values:
            return 0.0
        return float(np.quantile(np.asarray(self._values), np.clip(quantile, 0.0, 1.0)))

    def __len__(self) -> int:
        return len(self._values)


def latency_to_steps(latency_s: float, action_period_s: float) -> int:
    """Convert wall-clock inference latency to fully elapsed action ticks."""

    if not math.isfinite(action_period_s) or action_period_s <= 0.0:
        raise ValueError("action_period_s must be finite and > 0")
    if not math.isfinite(latency_s) or latency_s <= 0.0:
        return 0
    return int(math.ceil(latency_s / action_period_s))


def normalize_prefix(actions: np.ndarray | None, target_steps: int) -> np.ndarray | None:
    """Pad or truncate an RTC model-space prefix to a stable compiled shape."""

    if actions is None:
        return None
    array = np.asarray(actions, dtype=np.float32)
    if array.ndim != 2:
        raise ValueError(f"RTC prefix must have shape [T,A], got {array.shape}")
    if target_steps <= 0:
        raise ValueError("target_steps must be > 0")
    if not np.all(np.isfinite(array)):
        raise ValueError("RTC prefix contains non-finite values")
    if len(array) >= target_steps:
        return array[:target_steps].copy()
    result = np.zeros((target_steps, array.shape[1]), dtype=np.float32)
    result[: len(array)] = array
    return result


def prefix_weights(start: int, end: int, total: int, schedule: str) -> np.ndarray:
    """Return LeRobot-compatible RTC overlap weights."""

    if total <= 0:
        raise ValueError("total must be > 0")
    if schedule not in RTC_SCHEDULES:
        raise ValueError(f"unknown RTC schedule: {schedule!r}")
    end = max(0, min(int(end), total))
    start = max(0, min(int(start), end))
    weights = np.zeros(total, dtype=np.float32)

    if schedule == "zeros":
        weights[:start] = 1.0
        return weights
    if schedule == "ones":
        weights[:end] = 1.0
        return weights

    weights[:start] = 1.0
    transition_steps = end - start
    if transition_steps:
        transition = np.linspace(1.0, 0.0, transition_steps + 2, dtype=np.float32)[1:-1]
        if schedule == "exp":
            transition = transition * np.expm1(transition) / np.float32(math.e - 1.0)
        weights[start:end] = transition
    return weights


class ActionQueue:
    """Thread-safe paired model-space/robot-space RTC action queue."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._original: np.ndarray | None = None
        self._processed: np.ndarray | None = None
        self._index = 0
        self._generation = 0
        self._last_merge_time: float | None = None

    def clear(self) -> None:
        with self._lock:
            self._original = None
            self._processed = None
            self._index = 0
            self._generation = 0
            self._last_merge_time = None

    def get(self) -> tuple[np.ndarray, int, int] | None:
        """Pop one processed robot action plus generation and chunk index."""

        with self._lock:
            if self._processed is None or self._index >= len(self._processed):
                return None
            index = self._index
            action = self._processed[index].copy()
            self._index += 1
            return action, self._generation, index

    def qsize(self) -> int:
        with self._lock:
            if self._processed is None:
                return 0
            return max(0, len(self._processed) - self._index)

    def action_index(self) -> int:
        with self._lock:
            return self._index

    def generation(self) -> int:
        with self._lock:
            return self._generation

    def leftover(self) -> np.ndarray | None:
        """Copy the unexecuted model-space tail used for the next RTC prefix."""

        with self._lock:
            if self._original is None:
                return None
            return self._original[self._index :].copy()

    def last_merge_time(self) -> float | None:
        with self._lock:
            return self._last_merge_time

    def merge(
        self,
        original_actions: np.ndarray,
        processed_actions: np.ndarray,
        real_delay: int,
        *,
        merged_at: float,
    ) -> tuple[int, int]:
        """Replace the queue and discard actions elapsed during inference.

        Returns ``(applied_delay, actions_consumed_during_inference)``. The
        latter is diagnostic; the latency-derived delay is authoritative, as
        in LeRobot's RTC queue.
        """

        original = np.asarray(original_actions, dtype=np.float32)
        processed = np.asarray(processed_actions, dtype=np.float64)
        if original.ndim != 2 or processed.ndim != 2:
            raise ValueError(
                "RTC actions must have shape [T,A], got "
                f"original={original.shape}, processed={processed.shape}"
            )
        if len(original) != len(processed) or len(original) == 0:
            raise ValueError("original and processed chunks must have the same non-zero horizon")
        if not np.all(np.isfinite(original)) or not np.all(np.isfinite(processed)):
            raise ValueError("RTC action chunk contains non-finite values")
        if real_delay < 0:
            raise ValueError("real_delay must be >= 0")
        if not math.isfinite(merged_at):
            raise ValueError("merged_at must be finite")

        with self._lock:
            consumed = self._index
            delay = min(int(real_delay), len(original), len(processed))
            self._original = original[delay:].copy()
            self._processed = processed[delay:].copy()
            self._index = 0
            self._generation += 1
            self._last_merge_time = float(merged_at)
            return delay, consumed


class PolicyClient(Protocol):
    def infer(self, observation: dict) -> dict: ...


class RTCInferenceEngine:
    """LeRobot-style asynchronous RTC producer around a synchronous policy client."""

    def __init__(
        self,
        policy: PolicyClient,
        rtc_config: RTCConfig,
        *,
        action_period_s: float,
        queue_threshold: int,
        max_consecutive_errors: int = 3,
        log: Callable[[str], None] | None = None,
    ) -> None:
        if action_period_s <= 0.0 or not math.isfinite(action_period_s):
            raise ValueError("action_period_s must be finite and > 0")
        if queue_threshold < 0:
            raise ValueError("queue_threshold must be >= 0")
        if max_consecutive_errors <= 0:
            raise ValueError("max_consecutive_errors must be > 0")
        self.policy = policy
        self.rtc_config = rtc_config
        self.action_period_s = action_period_s
        self.queue_threshold = queue_threshold
        self.max_consecutive_errors = max_consecutive_errors
        self.log = log or (lambda _message: None)

        self.queue = ActionQueue()
        self.latencies = LatencyTracker()
        self._observation: dict[str, Any] | None = None
        self._observation_lock = threading.Lock()
        self._stop = threading.Event()
        self._first_actions = threading.Event()
        self._thread: threading.Thread | None = None
        self._error: BaseException | None = None
        self._last_success_time: float | None = None

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            raise RuntimeError("RTC inference engine is already running")
        self.queue.clear()
        self.latencies.reset()
        self._stop.clear()
        self._first_actions.clear()
        self._error = None
        self._last_success_time = None
        self._thread = threading.Thread(target=self._loop, name="OpenPI-RTC", daemon=True)
        self._thread.start()

    def stop(self, timeout_s: float = 3.0) -> None:
        self._stop.set()
        thread = self._thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=timeout_s)
        self._thread = None

    def notify_observation(self, observation: dict | None) -> None:
        """Publish the latest fresh observation, or clear it when inputs are stale."""

        with self._observation_lock:
            self._observation = observation

    def wait_for_first_actions(self, timeout_s: float) -> bool:
        return self._first_actions.wait(timeout_s)

    def get_action(self) -> tuple[np.ndarray, int, int] | None:
        return self.queue.get()

    def failure(self) -> BaseException | None:
        return self._error

    def last_success_time(self) -> float | None:
        return self._last_success_time

    def _latest_observation(self) -> dict[str, Any] | None:
        with self._observation_lock:
            return self._observation

    def _request(self, observation: dict, previous: np.ndarray | None, delay: int) -> dict:
        request = dict(observation)
        request[RTC_REQUEST_KEY] = {
            "protocol_version": RTC_PROTOCOL_VERSION,
            "inference_delay": int(delay),
            "prev_chunk_left_over": previous,
        }
        return request

    def _loop(self) -> None:
        consecutive_errors = 0
        while not self._stop.is_set():
            observation = self._latest_observation()
            if observation is None or self.queue.qsize() > self.queue_threshold:
                self._stop.wait(0.005)
                continue

            previous = normalize_prefix(
                self.queue.leftover(), self.rtc_config.execution_horizon
            )
            predicted_delay = latency_to_steps(
                self.latencies.maximum(), self.action_period_s
            )
            started = time.monotonic()
            try:
                result = self.policy.infer(
                    self._request(observation, previous, predicted_delay)
                )
                latency_s = time.monotonic() - started
                original = np.asarray(result[RTC_ORIGINAL_ACTIONS_KEY], dtype=np.float32)
                processed = np.asarray(result["actions"], dtype=np.float64)
                info = result.get(RTC_RESPONSE_INFO_KEY, {})
                if previous is not None and not bool(info.get("rtc_applied", False)):
                    raise RuntimeError("server returned a non-RTC chunk for an RTC prefix request")

                # No actions execute during the initial blocking inference, so its
                # real execution delay is zero. Later generations use wall time.
                real_delay = (
                    0
                    if self.queue.generation() == 0
                    else latency_to_steps(latency_s, self.action_period_s)
                )
                applied_delay, consumed = self.queue.merge(
                    original,
                    processed,
                    real_delay,
                    merged_at=time.monotonic(),
                )
                self.latencies.add(latency_s)
                self._last_success_time = time.monotonic()
                self._first_actions.set()
                consecutive_errors = 0
                self.log(
                    "RTC generation=%d latency_ms=%.1f predicted_delay=%d "
                    "real_delay=%d consumed=%d queue=%d guided=%s"
                    % (
                        self.queue.generation(),
                        latency_s * 1000.0,
                        predicted_delay,
                        applied_delay,
                        consumed,
                        self.queue.qsize(),
                        previous is not None,
                    )
                )
            except BaseException as error:  # noqa: BLE001
                consecutive_errors += 1
                self.log(
                    f"RTC inference error {consecutive_errors}/"
                    f"{self.max_consecutive_errors}: {error}"
                )
                if consecutive_errors >= self.max_consecutive_errors:
                    self._error = error
                    self._first_actions.set()
                    return
                self._stop.wait(0.2)
