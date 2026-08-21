"""Fail-closed Bottle Policy publication gate and envelope validation.

The actual held-out evaluator is deliberately injected.  This module owns the
transport-safe decision and retention semantics; it never substitutes an
automatic PASS when the fixed probe is unavailable.
"""

from __future__ import annotations

import copy
import dataclasses
import hashlib
import json
import re
import threading
from collections.abc import Mapping

import numpy as np


GATE_REVISION = "bottle-policy-gate-v1"
_SHA256_RE = re.compile(r"[0-9a-f]{64}")


def _json_value(value):
    if isinstance(value, Mapping):
        return {
            str(key): _json_value(value[key])
            for key in sorted(value, key=lambda item: str(item))
        }
    if isinstance(value, (list, tuple)):
        return [_json_value(item) for item in value]
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if value is None or isinstance(value, (str, int, float, bool)):
        return value
    return repr(value)


def _canonical_json(value):
    return json.dumps(
        _json_value(value),
        sort_keys=True,
        separators=(",", ":"),
        ensure_ascii=False,
        allow_nan=False,
    ).encode("utf-8")


def parameter_sha256(params):
    """Hash a parameter pytree without relying on pickle byte stability."""
    digest = hashlib.sha256()

    def visit(value):
        if isinstance(value, Mapping):
            digest.update(b"mapping[")
            for key in sorted(value, key=lambda item: str(item)):
                digest.update(_canonical_json(str(key)))
                visit(value[key])
            digest.update(b"]")
            return
        if isinstance(value, (tuple, list)):
            digest.update(b"sequence[")
            for item in value:
                visit(item)
            digest.update(b"]")
            return
        try:
            array = np.asarray(value)
        except Exception as exc:  # noqa: BLE001
            raise TypeError(
                f"unsupported parameter leaf {type(value).__name__}"
            ) from exc
        if array.dtype.hasobject:
            raise TypeError("object-valued parameter leaves are unsupported")
        contiguous = np.ascontiguousarray(array)
        digest.update(str(contiguous.dtype).encode("ascii"))
        digest.update(_canonical_json(list(contiguous.shape)))
        digest.update(contiguous.tobytes(order="C"))

    visit(params)
    return digest.hexdigest()


def gate_report_sha256(report):
    """Hash a normalized gate report with the transport canonicalization."""
    return hashlib.sha256(_canonical_json(_json_value(report))).hexdigest()


@dataclasses.dataclass(frozen=True)
class GateResult:
    passed: bool
    report: dict
    report_sha256: str

    @property
    def status(self):
        return "PASS" if self.passed else "FAIL"

    def as_dict(self):
        return {
            "status": self.status,
            "passed": self.passed,
            "report": self.report,
            "report_sha256": self.report_sha256,
        }


def _result(passed, report):
    normalized = _json_value(report)
    return GateResult(
        passed=bool(passed),
        report=normalized,
        report_sha256=gate_report_sha256(normalized),
    )


class PolicyGate:
    """Evaluate exact candidate parameters against injected held-out inputs."""

    def __init__(
        self,
        evaluator,
        *,
        probe_paths=(),
        probe_fingerprint,
        gate_revision=GATE_REVISION,
    ):
        self._evaluator = evaluator
        self.probe_paths = tuple(str(path) for path in (probe_paths or ()))
        self.probe_fingerprint = str(probe_fingerprint)
        self.gate_revision = str(gate_revision)

    def evaluate(self, params):
        base = {
            "gate_revision": self.gate_revision,
            "probe_fingerprint": self.probe_fingerprint,
        }
        try:
            params_digest = parameter_sha256(params)
        except Exception as exc:  # noqa: BLE001
            return _result(
                False,
                {**base, "reason": "parameter_hash_failed", "error": str(exc)},
            )
        base["params_sha256"] = params_digest
        if self._evaluator is None:
            return _result(
                False,
                {**base, "reason": "gate_evaluator_unavailable"},
            )
        if not self.probe_paths:
            return _result(
                False,
                {**base, "reason": "policy_gate_paths_unavailable"},
            )
        try:
            evaluator_report = self._evaluator(params, self.probe_paths)
            if not isinstance(evaluator_report, Mapping):
                raise TypeError("gate evaluator must return a mapping")
            passed = evaluator_report.get("passed")
            if not isinstance(passed, bool):
                raise TypeError("gate evaluator report requires an exact bool 'passed'")
            return _result(
                passed,
                {
                    **base,
                    "probe_paths": list(self.probe_paths),
                    "evaluator": dict(evaluator_report),
                },
            )
        except Exception as exc:  # noqa: BLE001
            return _result(
                False,
                {**base, "reason": "gate_evaluation_failed", "error": str(exc)},
            )


class PublicationController:
    """Retain only the latest gate-passing Policy publication envelope."""

    def __init__(self, run_contract_sha256, gate, *, generation=0):
        digest = str(run_contract_sha256)
        if _SHA256_RE.fullmatch(digest) is None:
            raise ValueError("run_contract_sha256 must be a lowercase SHA256")
        if isinstance(generation, bool) or not isinstance(generation, int):
            raise ValueError("generation must be an exact nonnegative integer")
        if generation < 0:
            raise ValueError("generation must be an exact nonnegative integer")
        self.run_contract_sha256 = digest
        self.gate = gate
        self.generation = generation
        self._last_accepted_envelope = None
        self._last_gate_result = None
        self._lock = threading.Lock()

    @property
    def last_accepted_envelope(self):
        with self._lock:
            return self._last_accepted_envelope

    @property
    def last_gate_result(self):
        with self._lock:
            return self._last_gate_result

    def seed_retained(self, envelope, *, expected_generation):
        """Restore one previously accepted envelope without incrementing it."""
        if not isinstance(envelope, Mapping):
            raise ValueError("retained policy envelope must be a mapping")
        generation = envelope.get("generation")
        if (
            isinstance(expected_generation, bool)
            or not isinstance(expected_generation, int)
            or expected_generation <= 0
            or generation != expected_generation
        ):
            raise ValueError("retained policy generation mismatch")
        if envelope.get("run_contract_sha256") != self.run_contract_sha256:
            raise ValueError("retained policy contract mismatch")
        if envelope.get("gate_passed") is not True:
            raise ValueError("retained policy must bind an exact PASS")
        gate_report = envelope.get("gate_report")
        if not isinstance(gate_report, Mapping):
            raise ValueError("retained policy gate report is invalid")
        expected_gate_hash = envelope.get("gate_report_sha256")
        if (
            not isinstance(expected_gate_hash, str)
            or _SHA256_RE.fullmatch(expected_gate_hash) is None
            or gate_report_sha256(gate_report) != expected_gate_hash
        ):
            raise ValueError("retained policy gate report hash mismatch")
        expected_params_hash = envelope.get("params_sha256")
        if (
            not isinstance(expected_params_hash, str)
            or _SHA256_RE.fullmatch(expected_params_hash) is None
            or "params" not in envelope
            or parameter_sha256(envelope["params"]) != expected_params_hash
            or gate_report.get("params_sha256") != expected_params_hash
        ):
            raise ValueError("retained policy parameter hash mismatch")
        evaluator_report = gate_report.get("evaluator")
        if (
            not isinstance(evaluator_report, Mapping)
            or evaluator_report.get("passed") is not True
        ):
            raise ValueError("retained policy report does not bind a PASS")

        result = self.gate.evaluate(envelope["params"])
        if (
            not result.passed
            or result.report_sha256 != expected_gate_hash
            or result.report != _json_value(gate_report)
        ):
            raise ValueError("retained policy does not reproduce its prior PASS")

        restored = {
            "params": envelope["params"],
            "run_contract_sha256": self.run_contract_sha256,
            "generation": generation,
            "gate_passed": True,
            "gate_report_sha256": result.report_sha256,
            "gate_report": result.report,
            "params_sha256": expected_params_hash,
        }
        with self._lock:
            if (
                self.generation != expected_generation
                or self._last_accepted_envelope is not None
                or self._last_gate_result is not None
            ):
                raise ValueError("retained policy controller is not pristine")
            self._last_accepted_envelope = restored
            self._last_gate_result = result
        return result

    def consider(
        self,
        params,
        *,
        expected_generation=None,
        expected_gate_hash=None,
        expected_params_sha256=None,
    ):
        result = self.gate.evaluate(params)
        actual_params_sha256 = result.report.get("params_sha256")
        if (
            expected_params_sha256 is not None
            and actual_params_sha256 != expected_params_sha256
        ):
            result = _result(
                False,
                {
                    "gate_revision": self.gate.gate_revision,
                    "probe_fingerprint": self.gate.probe_fingerprint,
                    "reason": "restored_parameter_hash_mismatch",
                    "expected_params_sha256": str(expected_params_sha256),
                    "actual_params_sha256": actual_params_sha256,
                },
            )
        if (
            expected_gate_hash is not None
            and result.report_sha256 != expected_gate_hash
        ):
            result = _result(
                False,
                {
                    "gate_revision": self.gate.gate_revision,
                    "probe_fingerprint": self.gate.probe_fingerprint,
                    "reason": "restored_gate_hash_mismatch",
                    "expected_gate_hash": str(expected_gate_hash),
                    "actual_gate_hash": result.report_sha256,
                },
            )
        if not result.passed:
            with self._lock:
                self._last_gate_result = result
            return result
        params_sha256 = result.report.get("params_sha256")
        if not isinstance(params_sha256, str) or _SHA256_RE.fullmatch(
            params_sha256
        ) is None:
            failed = _result(
                False,
                {
                    "gate_revision": self.gate.gate_revision,
                    "probe_fingerprint": self.gate.probe_fingerprint,
                    "reason": "passing_gate_missing_parameter_hash",
                },
            )
            with self._lock:
                self._last_gate_result = failed
            return failed

        with self._lock:
            if expected_generation is None:
                generation = self.generation + 1
            else:
                if (
                    isinstance(expected_generation, bool)
                    or not isinstance(expected_generation, int)
                    or expected_generation <= 0
                    or expected_generation != self.generation
                ):
                    failed = _result(
                        False,
                        {
                            "gate_revision": self.gate.gate_revision,
                            "probe_fingerprint": self.gate.probe_fingerprint,
                            "reason": "invalid_restored_generation",
                        },
                    )
                    self._last_gate_result = failed
                    return failed
                generation = expected_generation
            envelope = {
                "params": params,
                "run_contract_sha256": self.run_contract_sha256,
                "generation": generation,
                "gate_passed": True,
                "gate_report_sha256": result.report_sha256,
                "gate_report": result.report,
                "params_sha256": params_sha256,
            }
            self.generation = generation
            self._last_accepted_envelope = envelope
            self._last_gate_result = result
        return result

    def publish_last(self, publisher):
        with self._lock:
            envelope = self._last_accepted_envelope
        if envelope is None:
            return False
        publisher(envelope)
        return True

    def handle_request(self, request_type, payload, *, publisher=None):
        """Return/rebroadcast the retained envelope for a late Actor."""
        try:
            if request_type != "request-network" or not isinstance(payload, Mapping):
                return {"success": False, "message": "invalid policy request"}
            if payload.get("run_contract_sha256") != self.run_contract_sha256:
                return {"success": False, "message": "run contract mismatch"}
            with self._lock:
                envelope = self._last_accepted_envelope
            if envelope is None:
                return {"success": False, "message": "no accepted policy"}
            if publisher is not None:
                publisher(envelope)
            return {"success": True, "payload": envelope}
        except Exception as exc:  # noqa: BLE001 - request path fails closed
            return {"success": False, "message": f"rebroadcast failed: {exc}"}


class PolicyEnvelopeReceiver:
    """Validate learner publications before replacing Actor parameters."""

    def __init__(
        self,
        run_contract_sha256,
        apply_params,
        readiness_event,
        *,
        generation=0,
    ):
        digest = str(run_contract_sha256)
        if _SHA256_RE.fullmatch(digest) is None:
            raise ValueError("run_contract_sha256 must be a lowercase SHA256")
        if isinstance(generation, bool) or not isinstance(generation, int):
            raise ValueError("generation must be an exact nonnegative integer")
        if generation < 0:
            raise ValueError("generation must be an exact nonnegative integer")
        self.run_contract_sha256 = digest
        self.apply_params = apply_params
        self.readiness_event = readiness_event
        self.generation = generation
        self._pending_envelope = None
        self._lock = threading.Lock()

    def current_generation(self):
        """Return a lock-consistent token for in-flight proposal validation."""
        with self._lock:
            return self.generation

    def pending_generation(self):
        with self._lock:
            if self._pending_envelope is None:
                return None
            return self._pending_envelope["generation"]

    def has_pending(self):
        with self._lock:
            return self._pending_envelope is not None

    def proposal_status(self, proposal_generation):
        """Atomically linearize one final Policy-dispatch freshness check."""
        with self._lock:
            if self._pending_envelope is not None:
                return "pending"
            if not self.readiness_event.is_set():
                return "not_ready"
            if (
                isinstance(proposal_generation, bool)
                or not isinstance(proposal_generation, int)
                or proposal_generation != self.generation
            ):
                return "stale"
            return "current"

    def activate_pending(self):
        """Apply one privately staged envelope on the Actor thread."""
        with self._lock:
            envelope = self._pending_envelope
            if envelope is None:
                return False
            generation = envelope["generation"]
            if generation <= self.generation:
                return False
            try:
                self.apply_params(envelope["params"])
            except Exception:  # noqa: BLE001 - activation must fail closed
                return False
            self.generation = generation
            if (
                self._pending_envelope is not None
                and self._pending_envelope["generation"] == generation
            ):
                self._pending_envelope = None
            self.readiness_event.set()
        return True

    def receive(self, envelope):
        try:
            if not isinstance(envelope, Mapping):
                return False
            frozen = copy.deepcopy(dict(envelope))
            if frozen.get("run_contract_sha256") != self.run_contract_sha256:
                return False
            if frozen.get("gate_passed") is not True:
                return False
            gate_hash = frozen.get("gate_report_sha256")
            if not isinstance(gate_hash, str) or _SHA256_RE.fullmatch(gate_hash) is None:
                return False
            params_hash = frozen.get("params_sha256")
            if (
                not isinstance(params_hash, str)
                or _SHA256_RE.fullmatch(params_hash) is None
            ):
                return False
            gate_report = frozen.get("gate_report")
            if not isinstance(gate_report, Mapping):
                return False
            if gate_report_sha256(gate_report) != gate_hash:
                return False
            if gate_report.get("params_sha256") != params_hash:
                return False
            evaluator_report = gate_report.get("evaluator")
            if (
                not isinstance(evaluator_report, Mapping)
                or evaluator_report.get("passed") is not True
            ):
                return False
            generation = frozen.get("generation")
            if isinstance(generation, bool) or not isinstance(generation, int):
                return False
            if "params" not in frozen:
                return False
            if parameter_sha256(frozen["params"]) != params_hash:
                return False
            with self._lock:
                pending_generation = (
                    self._pending_envelope["generation"]
                    if self._pending_envelope is not None
                    else self.generation
                )
                if generation <= max(self.generation, pending_generation):
                    return False
                self._pending_envelope = frozen
            return True
        except Exception:  # noqa: BLE001 - transport callback fails closed
            return False
