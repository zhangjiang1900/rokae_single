"""Pure validation and metadata helpers for Arm/System control profiles."""

from __future__ import annotations

from typing import Any, Mapping


PROFILE_FIELDS = (
    "owner",
    "profile",
    "active",
    "mode",
    "period_s",
    "config_revision",
    "config_fingerprint",
)


def _result(ready: bool, reason: str, profile: str | None = None) -> dict:
    return {"ready": ready, "reason": reason, "profile": profile}


def validate_profile_pair(
    system: Mapping[str, Any] | None,
    arm: Mapping[str, Any] | None,
    now_monotonic: float,
    max_age_s: float = 1.0,
) -> dict:
    """Return whether a fresh, active Arm/System profile pair is recordable."""
    for owner, value in (("system", system), ("arm", arm)):
        if value is None:
            return _result(False, f"missing {owner} control profile")
        if value.get("owner") != owner:
            return _result(False, f"invalid {owner} profile owner")
        received = value.get("received_monotonic")
        if received is None or now_monotonic - float(received) > max_age_s:
            return _result(False, f"stale {owner} control profile")
        if not bool(value.get("active")):
            return _result(False, f"{owner} inactive")

    system_profile = str(system.get("profile", ""))
    arm_profile = str(arm.get("profile", ""))
    if not system_profile or system_profile == "none":
        return _result(False, "system profile is not selected")
    if system_profile != arm_profile:
        return _result(
            False,
            f"profile mismatch: system={system_profile} arm={arm_profile}",
        )

    system_revision = str(system.get("config_revision", ""))
    arm_revision = str(arm.get("config_revision", ""))
    system_fingerprint = str(system.get("config_fingerprint", ""))
    arm_fingerprint = str(arm.get("config_fingerprint", ""))
    if (
        not system_revision
        or not system_fingerprint
        or system_revision != arm_revision
        or system_fingerprint != arm_fingerprint
    ):
        return _result(
            False,
            "config mismatch: "
            f"system={system_revision}/{system_fingerprint} "
            f"arm={arm_revision}/{arm_fingerprint}",
        )

    return _result(True, f"ready: {system_profile}", system_profile)


def _serializable_profile(state: Mapping[str, Any]) -> dict:
    return {field: state.get(field) for field in PROFILE_FIELDS}


def build_control_profile_snapshot(
    system: Mapping[str, Any],
    arm: Mapping[str, Any],
    captured_at: str,
) -> dict:
    """Create the stable per-take metadata saved beside the immutable Bag."""
    profile = str(system.get("profile", ""))
    profiles_match = profile == str(arm.get("profile", ""))
    return {
        "schema_version": 1,
        "captured_at": captured_at,
        "profile": profile,
        "profiles_match": profiles_match,
        "profile_consistent": profiles_match,
        "system": _serializable_profile(system),
        "arm": _serializable_profile(arm),
        "events": [],
    }


def mark_profile_inconsistent(snapshot: dict, reason: str, captured_at: str) -> None:
    """Record a control-profile consistency failure without deleting the take."""
    snapshot["profile_consistent"] = False
    events = snapshot.setdefault("events", [])
    event = {"captured_at": captured_at, "reason": reason}
    if not events or events[-1].get("reason") != reason:
        events.append(event)


def action_space_for_profile(profile: str | None) -> str | None:
    if profile == "cartesian" or (profile and profile.endswith("_cart")):
        return "cartesian"
    if profile and profile.endswith("_joint"):
        return "joint"
    return None
