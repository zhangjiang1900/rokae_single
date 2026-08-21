"""Typed, startup-only loader for the shared ROKAE period configuration.

All durations are seconds. Runtime consumers intentionally load once at
process startup; changing the file while a servo is active is unsupported.
"""

from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Any


SUPPORTED_SCHEMA_VERSION = 2
DEFAULT_CONFIG_ROOT = Path("/home/zj/rokae_single/src")
RELATIVE_CONFIG_PATH = Path("config/period_config/period_config.json")
MAXIMUM_PERIOD_S = 1.0
MAXIMUM_LOOKAHEAD_S = 10.0
PROFILE_NAMES = (
    "vr_joint",
    "vr_cart",
    "vla_joint",
    "vla_cart",
    "rl_joint",
    "rl_cart",
    "cartesian",
)


@dataclass(frozen=True)
class ServoSdkTiming:
    servo_period_s: float
    lookahead_s: float
    gain: float


@dataclass(frozen=True)
class SystemControlTiming:
    control_period_s: float


@dataclass(frozen=True)
class ArmRuntimeTiming:
    state_receive_period_s: float
    state_publish_period_s: float


@dataclass(frozen=True)
class ArmTiming:
    vr_joint: ServoSdkTiming
    vr_cart: ServoSdkTiming
    vla_joint: ServoSdkTiming
    vla_cart: ServoSdkTiming
    rl_joint: ServoSdkTiming
    rl_cart: ServoSdkTiming
    cartesian: ServoSdkTiming
    runtime: ArmRuntimeTiming


@dataclass(frozen=True)
class SystemTiming:
    vr_joint: SystemControlTiming
    vr_cart: SystemControlTiming
    vla_joint: SystemControlTiming
    vla_cart: SystemControlTiming
    rl_joint: SystemControlTiming
    rl_cart: SystemControlTiming
    cartesian: SystemControlTiming


@dataclass(frozen=True)
class VlaInferenceTiming:
    action_period_s: float
    joint_writer_period_s: float
    cart_writer_period_s: float
    interpolation_period_s: float


@dataclass(frozen=True)
class VlaTiming:
    inference: VlaInferenceTiming


@dataclass(frozen=True)
class RlInferenceTiming:
    transition_period_s: float


@dataclass(frozen=True)
class RlDataTransformerTiming:
    demo_transition_period_s: float
    classifier_sample_period_s: float


@dataclass(frozen=True)
class RlTiming:
    inference: RlInferenceTiming
    data_transformer: RlDataTransformerTiming


@dataclass(frozen=True)
class PeriodConfig:
    schema_version: int
    revision: str
    source_path: Path
    fingerprint: str
    arm: ArmTiming
    system: SystemTiming
    vla: VlaTiming
    rl: RlTiming

    @property
    def profile_names(self) -> tuple[str, ...]:
        return PROFILE_NAMES

    def arm_profile(self, name: str) -> ServoSdkTiming:
        if name not in PROFILE_NAMES:
            raise ValueError(f"unknown period profile: {name}")
        return getattr(self.arm, name)

    def system_profile(self, name: str) -> SystemControlTiming:
        if name not in PROFILE_NAMES:
            raise ValueError(f"unknown period profile: {name}")
        return getattr(self.system, name)

    # Compatibility properties for current consumers during schema-v1 migration.
    @property
    def vr_joint(self) -> ServoSdkTiming:
        return self.arm.vr_joint

    @property
    def vla_joint(self) -> ServoSdkTiming:
        return self.arm.vla_joint

    @property
    def cartesian(self) -> ServoSdkTiming:
        return self.arm.cartesian

    @property
    def vla_action_period_s(self) -> float:
        return self.vla.inference.action_period_s

    @property
    def rl_transition_period_s(self) -> float:
        return self.rl.inference.transition_period_s

    @property
    def v5_interpolation_period_s(self) -> float:
        return self.vla.inference.interpolation_period_s

    @property
    def arm_state_publish_period_s(self) -> float:
        return self.arm.runtime.state_publish_period_s

    def summary(self) -> str:
        arm_profiles = " ".join(
            f"{name}{{servo_period_s={self.arm_profile(name).servo_period_s:g}, "
            f"lookahead_s={self.arm_profile(name).lookahead_s:g}, "
            f"gain={self.arm_profile(name).gain:g}}}"
            for name in PROFILE_NAMES
        )
        system_profiles = " ".join(
            f"{name}={self.system_profile(name).control_period_s:g}"
            for name in PROFILE_NAMES
        )
        return (
            f"period_config path={self.source_path} schema={self.schema_version} "
            f"revision={self.revision} fingerprint={self.fingerprint} "
            f"arm{{{arm_profiles} "
            f"state_receive_period_s={self.arm.runtime.state_receive_period_s:g} "
            f"state_publish_period_s={self.arm.runtime.state_publish_period_s:g}}} "
            f"system{{{system_profiles}}} "
            f"vla{{action_period_s={self.vla.inference.action_period_s:g} "
            f"joint_writer_period_s={self.vla.inference.joint_writer_period_s:g} "
            f"cart_writer_period_s={self.vla.inference.cart_writer_period_s:g} "
            f"interpolation_period_s={self.vla.inference.interpolation_period_s:g}}} "
            f"rl{{transition_period_s={self.rl.inference.transition_period_s:g} "
            f"demo_transition_period_s="
            f"{self.rl.data_transformer.demo_transition_period_s:g} "
            f"classifier_sample_period_s="
            f"{self.rl.data_transformer.classifier_sample_period_s:g}}}"
        )


def default_config_path() -> Path:
    config_root = Path(os.environ.get("WHEEL_CONFIG_HOME", str(DEFAULT_CONFIG_ROOT)))
    return (config_root / RELATIVE_CONFIG_PATH).expanduser().resolve()


def _require_mapping(value: Any, field: str) -> dict[str, Any]:
    if not isinstance(value, dict):
        raise ValueError(f"{field} must be an object")
    return value


def _require_key(root: dict[str, Any], key: str, field: str) -> Any:
    if key not in root:
        raise ValueError(f"missing field: {field}")
    return root[key]


def _require_float(
    root: dict[str, Any], key: str, field: str, minimum: float, maximum: float
) -> float:
    raw_value = _require_key(root, key, field)
    if isinstance(raw_value, bool) or not isinstance(raw_value, (int, float)):
        raise ValueError(f"{field} must be numeric")
    value = float(raw_value)
    if not math.isfinite(value) or value < minimum or value > maximum:
        raise ValueError(
            f"invalid {field}={value}; expected a finite value in "
            f"[{minimum}, {maximum}]"
        )
    return value


def _child(root: dict[str, Any], key: str, parent_field: str) -> dict[str, Any]:
    field = f"{parent_field}.{key}" if parent_field else key
    return _require_mapping(_require_key(root, key, field), field)


def _load_sdk_timing(owner: dict[str, Any], owner_name: str, profile: str) -> ServoSdkTiming:
    profile_field = f"{owner_name}.{profile}"
    profile_root = _require_mapping(
        _require_key(owner, profile, profile_field), profile_field
    )
    sdk = _child(profile_root, "sdk", profile_field)
    sdk_field = f"{profile_field}.sdk"
    return ServoSdkTiming(
        servo_period_s=_require_float(
            sdk, "servo_period_s", f"{sdk_field}.servo_period_s", 0.000001,
            MAXIMUM_PERIOD_S,
        ),
        lookahead_s=_require_float(
            sdk, "lookahead_s", f"{sdk_field}.lookahead_s", 0.0,
            MAXIMUM_LOOKAHEAD_S,
        ),
        gain=_require_float(sdk, "gain", f"{sdk_field}.gain", 0.0, float("inf")),
    )


def _load_system_timing(system: dict[str, Any], profile: str) -> SystemControlTiming:
    field = f"system.{profile}"
    profile_root = _require_mapping(_require_key(system, profile, field), field)
    return SystemControlTiming(
        control_period_s=_require_float(
            profile_root, "control_period_s", f"{field}.control_period_s",
            0.000001, MAXIMUM_PERIOD_S,
        )
    )


def _fnv1a_fingerprint(payload: bytes) -> str:
    value = 14695981039346656037
    for byte in payload:
        value ^= byte
        value = (value * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    return f"{value:016x}"


def load_period_config(path: str | os.PathLike[str] | None = None) -> PeriodConfig:
    source_path = default_config_path() if path is None else Path(path).expanduser().resolve()
    payload = source_path.read_bytes()
    root = _require_mapping(json.loads(payload), "root")

    schema_version = _require_key(root, "schema_version", "schema_version")
    if isinstance(schema_version, bool) or not isinstance(schema_version, int):
        raise ValueError("schema_version must be an integer")
    if schema_version != SUPPORTED_SCHEMA_VERSION:
        raise ValueError(
            f"unsupported period config schema_version={schema_version}; "
            f"expected {SUPPORTED_SCHEMA_VERSION}"
        )
    revision = _require_key(root, "revision", "revision")
    if not isinstance(revision, str) or not revision:
        raise ValueError("revision must be a non-empty string")

    arm_root = _child(root, "arm", "")
    system_root = _child(root, "system", "")
    vla_root = _child(root, "vla", "")
    rl_root = _child(root, "rl", "")
    arm_profiles = {name: _load_sdk_timing(arm_root, "arm", name) for name in PROFILE_NAMES}
    system_profiles = {
        name: _load_system_timing(system_root, name) for name in PROFILE_NAMES
    }

    arm_runtime_root = _child(arm_root, "runtime", "arm")
    arm_runtime = ArmRuntimeTiming(
        state_receive_period_s=_require_float(
            arm_runtime_root, "state_receive_period_s",
            "arm.runtime.state_receive_period_s", 0.000001, MAXIMUM_PERIOD_S,
        ),
        state_publish_period_s=_require_float(
            arm_runtime_root, "state_publish_period_s",
            "arm.runtime.state_publish_period_s", 0.000001, MAXIMUM_PERIOD_S,
        ),
    )
    vla_inference_root = _child(vla_root, "inference", "vla")
    vla_inference = VlaInferenceTiming(
        action_period_s=_require_float(
            vla_inference_root, "action_period_s", "vla.inference.action_period_s",
            0.000001, MAXIMUM_PERIOD_S,
        ),
        joint_writer_period_s=_require_float(
            vla_inference_root, "joint_writer_period_s",
            "vla.inference.joint_writer_period_s", 0.000001, MAXIMUM_PERIOD_S,
        ),
        cart_writer_period_s=_require_float(
            vla_inference_root, "cart_writer_period_s",
            "vla.inference.cart_writer_period_s", 0.000001, MAXIMUM_PERIOD_S,
        ),
        interpolation_period_s=_require_float(
            vla_inference_root, "interpolation_period_s",
            "vla.inference.interpolation_period_s", 0.000001, MAXIMUM_PERIOD_S,
        ),
    )
    rl_inference_root = _child(rl_root, "inference", "rl")
    rl_transformer_root = _child(rl_root, "data_transformer", "rl")
    rl_inference = RlInferenceTiming(
        transition_period_s=_require_float(
            rl_inference_root, "transition_period_s",
            "rl.inference.transition_period_s", 0.000001, MAXIMUM_PERIOD_S,
        )
    )
    rl_transformer = RlDataTransformerTiming(
        demo_transition_period_s=_require_float(
            rl_transformer_root, "demo_transition_period_s",
            "rl.data_transformer.demo_transition_period_s", 0.000001,
            MAXIMUM_PERIOD_S,
        ),
        classifier_sample_period_s=_require_float(
            rl_transformer_root, "classifier_sample_period_s",
            "rl.data_transformer.classifier_sample_period_s", 0.000001,
            MAXIMUM_PERIOD_S,
        ),
    )

    arm = ArmTiming(**arm_profiles, runtime=arm_runtime)
    system = SystemTiming(**system_profiles)
    return PeriodConfig(
        schema_version=schema_version,
        revision=revision,
        source_path=source_path,
        fingerprint=_fnv1a_fingerprint(payload),
        arm=arm,
        system=system,
        vla=VlaTiming(inference=vla_inference),
        rl=RlTiming(inference=rl_inference, data_transformer=rl_transformer),
    )


if __name__ == "__main__":
    print(load_period_config().summary())
