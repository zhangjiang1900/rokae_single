#!/usr/bin/env python3

import math
import time

import numpy as np
import pytest

from rtc_runtime import (
    RTCConfig,
    RTCInferenceEngine,
    RTC_ORIGINAL_ACTIONS_KEY,
    RTC_REQUEST_KEY,
    ActionQueue,
    LatencyTracker,
    latency_to_steps,
    normalize_prefix,
    prefix_weights,
)


def test_rtc_queue_tracks_original_tail_and_discards_real_delay():
    queue = ActionQueue()
    original = np.arange(30, dtype=np.float32).reshape(10, 3)
    processed = original[:, :2] + 100.0

    applied, consumed = queue.merge(original, processed, 2, merged_at=12.0)

    assert (applied, consumed) == (2, 0)
    assert queue.qsize() == 8
    action, generation, index = queue.get()
    np.testing.assert_array_equal(action, processed[2])
    assert (generation, index) == (1, 0)
    np.testing.assert_array_equal(queue.leftover(), original[3:])


def test_rtc_queue_replacement_is_aligned_after_concurrent_consumption():
    queue = ActionQueue()
    first = np.arange(20, dtype=np.float32).reshape(10, 2)
    queue.merge(first, first, 0, merged_at=1.0)
    for _ in range(4):
        assert queue.get() is not None

    second = first + 100.0
    applied, consumed = queue.merge(second, second, 3, merged_at=2.0)

    assert (applied, consumed) == (3, 4)
    np.testing.assert_array_equal(queue.leftover(), second[3:])
    assert queue.action_index() == 0
    assert queue.last_merge_time() == 2.0


def test_latency_tracker_and_step_rounding():
    tracker = LatencyTracker(maxlen=3)
    for value in (0.01, 0.12, 0.05, -1.0, math.nan):
        tracker.add(value)
    assert len(tracker) == 3
    assert tracker.maximum() == pytest.approx(0.12)
    assert latency_to_steps(tracker.maximum(), 1.0 / 30.0) == 4


def test_normalize_prefix_has_stable_shape():
    short = np.ones((2, 4), dtype=np.float32)
    normalized = normalize_prefix(short, 5)
    assert normalized.shape == (5, 4)
    np.testing.assert_array_equal(normalized[:2], short)
    np.testing.assert_array_equal(normalized[2:], 0.0)

    long = np.arange(28, dtype=np.float32).reshape(7, 4)
    np.testing.assert_array_equal(normalize_prefix(long, 5), long[:5])


def test_prefix_weight_schedules_match_rtc_contract():
    np.testing.assert_array_equal(prefix_weights(2, 5, 7, "zeros"), [1, 1, 0, 0, 0, 0, 0])
    np.testing.assert_array_equal(prefix_weights(2, 5, 7, "ones"), [1, 1, 1, 1, 1, 0, 0])
    linear = prefix_weights(2, 5, 7, "linear")
    np.testing.assert_allclose(linear, [1, 1, 0.75, 0.5, 0.25, 0, 0])
    exponential = prefix_weights(2, 5, 7, "exp")
    assert np.all(exponential[2:5] > 0)
    assert np.all(np.diff(exponential[:5]) <= 0)
    np.testing.assert_array_equal(exponential[5:], 0.0)


class _FakeRTCPolicy:
    def __init__(self):
        self.requests = []

    def infer(self, observation):
        self.requests.append(observation)
        generation = len(self.requests)
        actions = np.full((5, 3), generation, dtype=np.float32)
        previous = observation[RTC_REQUEST_KEY]["prev_chunk_left_over"]
        return {
            RTC_ORIGINAL_ACTIONS_KEY: actions,
            "actions": actions[:, :2],
            "rtc_info": {"rtc_applied": previous is not None},
        }


def _wait_for(predicate, timeout=1.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.005)
    return False


def test_async_engine_uses_model_space_leftover_for_next_generation():
    policy = _FakeRTCPolicy()
    engine = RTCInferenceEngine(
        policy,
        RTCConfig(execution_horizon=2),
        action_period_s=0.01,
        queue_threshold=2,
    )
    engine.notify_observation({"observation/state": np.zeros(2)})
    engine.start()
    try:
        assert engine.wait_for_first_actions(1.0)
        assert engine.failure() is None
        assert engine.queue.qsize() == 5  # Initial inference has no execution delay.
        for _ in range(3):
            assert engine.get_action() is not None
        assert _wait_for(lambda: len(policy.requests) >= 2)
        rtc_request = policy.requests[1][RTC_REQUEST_KEY]
        assert rtc_request["prev_chunk_left_over"].shape == (2, 3)
        np.testing.assert_array_equal(rtc_request["prev_chunk_left_over"], 1.0)
    finally:
        engine.stop()


def test_async_engine_does_not_reuse_an_observation_after_it_is_cleared():
    policy = _FakeRTCPolicy()
    engine = RTCInferenceEngine(
        policy,
        RTCConfig(execution_horizon=2),
        action_period_s=0.01,
        queue_threshold=2,
    )
    engine.notify_observation({"observation/state": np.zeros(2)})
    engine.start()
    try:
        assert engine.wait_for_first_actions(1.0)
        engine.notify_observation(None)
        for _ in range(3):
            assert engine.get_action() is not None
        time.sleep(0.05)
        assert len(policy.requests) == 1
    finally:
        engine.stop()
