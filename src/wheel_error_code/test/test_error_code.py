# Copyright (c) WheelLoong - All Rights Reserved.
#
# Unauthorized copying of this file, via any medium is strictly prohibited
# Proprietary and confidential


import threading

import pytest

from wheel_error_code.error_code_manager import (  # noqa: E402
    ErrorCodeManager,
    ErrorObject,
    WheelLoongError,
)
from wheel_error_code.error_code_types import (  # noqa: E402
    # ArmDriverErrorCode,
    # BridgeErrorCode,
    SystemErrorCode,
    # UserDefinedErrorCode,
)


# ===========================================================================
# Singleton tests
# ===========================================================================


class TestErrorCodeManagerSingleton:

    def test_same_instance_two_calls(self):
        """Two calls to ErrorCodeManager() must return the same object."""
        a = ErrorCodeManager()
        a.load_config()
        b = ErrorCodeManager()
        assert a is b

    def test_same_instance_three_calls(self):
        """Three calls to ErrorCodeManager() must return the same object."""
        a = ErrorCodeManager()
        a.load_config()
        b = ErrorCodeManager()
        c = ErrorCodeManager()
        assert a is b
        assert b is c

    def test_id_is_identical(self):
        """Confirm identical memory address via id()."""
        a = ErrorCodeManager()
        a.load_config()
        b = ErrorCodeManager()
        assert id(a) == id(b)

    def test_state_shared_across_references(self):
        """State written via one reference must be visible through another."""
        a = ErrorCodeManager()
        a.load_config()
        b = ErrorCodeManager()
        a._error_map["_test_key"] = "sentinel"
        assert b._error_map["_test_key"] == "sentinel"

    def test_new_assignment_does_not_break_singleton(self):
        """Assigning to a new variable must not create a new object."""
        a = ErrorCodeManager()
        a.load_config()
        c = a           # just another reference, not a new object
        d = ErrorCodeManager()
        assert c is d


# ===========================================================================
# Singleton tests — multi-thread
# ===========================================================================


class TestErrorCodeManagerSingletonThreaded:

    def test_same_instance_from_another_thread(self):
        """Instance from a child thread must be identical to main thread."""
        main_instance = ErrorCodeManager()
        result: dict = {}

        def worker():
            result["instance"] = ErrorCodeManager()
            result["id"] = id(result["instance"])

        t = threading.Thread(target=worker)
        t.start()
        t.join()

        assert result["instance"] is main_instance
        assert result["id"] == id(main_instance)

    def test_state_visible_across_threads(self):
        """State written in main thread must be visible in child thread."""
        mgr = ErrorCodeManager()
        mgr._error_map["_thread_key"] = "from_main"
        result: dict = {}

        def worker():
            child = ErrorCodeManager()
            result["value"] = child._error_map.get("_thread_key")

        t = threading.Thread(target=worker)
        t.start()
        t.join()

        assert result["value"] == "from_main"

    def test_concurrent_creation_returns_same_instance(self):
        """Concurrent creation across N threads must yield one object."""
        n_threads = 20
        instances: list = [None] * n_threads
        barrier = threading.Barrier(n_threads)

        def worker(idx):
            barrier.wait()          # 所有线程同时冲过来，最大化竞争
            instances[idx] = ErrorCodeManager()

        threads = [
            threading.Thread(target=worker, args=(i,))
            for i in range(n_threads)
        ]
        for t in threads:
            t.start()
        for t in threads:
            t.join()

        first = instances[0]
        assert all(inst is first for inst in instances), (
            "Not all threads got the same instance!"
        )


# ===========================================================================
# Instance content tests
# ===========================================================================


class TestErrorCodeManagerContent:

    def test_fresh_instance_not_initialized(self):
        """A brand-new instance must report _initialized as False."""
        # Reset so we can observe the pre-load_config state.
        ErrorCodeManager._instance = None
        mgr = ErrorCodeManager()
        assert mgr._initialized is False

    def test_fresh_instance_error_map_is_empty(self):
        """A brand-new instance must have an empty _error_map."""
        ErrorCodeManager._instance = None
        mgr = ErrorCodeManager()
        assert mgr._error_map == {}

    def test_load_config_returns_true(self):
        """load_config() must return True on success."""
        ErrorCodeManager._instance = None
        mgr = ErrorCodeManager()
        assert mgr.load_config() is True

    def test_load_config_sets_initialized(self):
        """After load_config(), _initialized must be True."""
        ErrorCodeManager._instance = None
        mgr = ErrorCodeManager()
        mgr.load_config()
        assert mgr._initialized is True

    def test_load_config_populates_error_map(self):
        """After load_config(), _error_map must contain at least one entry."""
        ErrorCodeManager._instance = None
        mgr = ErrorCodeManager()
        mgr.load_config()
        assert len(mgr._error_map) > 5

    def test_load_config_idempotent(self):
        """Calling load_config() twice must not change the map."""
        ErrorCodeManager._instance = None
        mgr = ErrorCodeManager()
        mgr.load_config()
        snapshot = dict(mgr._error_map)
        mgr.load_config()               # second call — should be a no-op
        assert mgr._error_map == snapshot

    def test_initialized_state_shared_via_singleton(self):
        """_initialized written by one reference must be seen by another."""
        ErrorCodeManager._instance = None
        a = ErrorCodeManager()
        a.load_config()
        b = ErrorCodeManager()          # same object
        assert b._initialized is True


# ===========================================================================
# ErrorObject tests
# ===========================================================================


class TestErrorObject:

    def test_frozen_rejects_mutation(self):
        """frozen=True must prevent field mutation after construction."""
        obj = ErrorObject(error_code=1)
        with pytest.raises((AttributeError, TypeError)):
            obj.error_code = 999  # type: ignore[misc]

    def test_equality_by_value(self):
        """Two ErrorObjects with identical fields must be equal."""
        a = ErrorObject(error_code=10001, key="X")
        b = ErrorObject(error_code=10001, key="X")
        assert a == b

    def test_inequality_on_different_code(self):
        """Errorobjects with different error_code must not be equal."""
        a = ErrorObject(error_code=10001)
        b = ErrorObject(error_code=20001)
        assert a != b


# ===========================================================================
# WheelLoongError tests
# ===========================================================================


class TestWheelLoongError:

    def test_default_is_success(self):
        """Default construction must represent a success state."""
        err = WheelLoongError()
        assert err.ok() is True
        assert err.error_code == 0
        assert err.extra_msg == ""

    def test_success_factory(self):
        """WheelLoongError.success() must return a success instance."""
        err = WheelLoongError.success()
        assert err.ok() is True
        assert err.error_code == 0

    def test_error_code_only(self):
        """Construction with only an error code must set ok() to False."""
        err = WheelLoongError(10001)
        assert err.ok() is False
        assert err.error_code == 10001
        assert err.extra_msg == ""

    def test_error_code_with_message(self):
        """extra_msg must be stored when error_code is non-zero."""
        err = WheelLoongError(10001, "details here")
        assert err.ok() is False
        assert err.extra_msg == "details here"

    def test_extra_msg_dropped_on_success(self):
        """extra_msg must be empty when error_code == 0."""
        err = WheelLoongError(0, "should be ignored")
        assert err.ok() is True
        assert err.extra_msg == ""

    def test_enum_as_error_code(self):
        """An IntEnum value must be accepted and stored as int."""
        err = WheelLoongError(SystemErrorCode.HEARTBEAT_ERROR)
        assert err.ok() is False

    def test_enum_success_value(self):
        """SUCCESS enum (value 0) must produce ok() == True."""
        err = WheelLoongError(SystemErrorCode.SUCCESS)
        assert err.ok() is True


if __name__ == "__main__":
    pytest.main([__file__, "-v"])
