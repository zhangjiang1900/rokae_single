"""Normalized Cartesian action mappings shared by ROKAE data and runtime.

Official HIL-SERL/Franka uses the linear mapping ``delta = action * scale``
and assumes demonstrations already satisfy the configured bounds.  ROKAE
contract v6 additionally supports a component-wise signed-rational mapping.

ROKAE contract v8 maps each normalized three-vector in the closed cube to a
physical three-vector in a closed Euclidean ball of radius ``maximum``:

    delta = maximum * ||action||inf * action / ||action||2
    action = (delta / maximum) * ||delta / maximum||2
             / ||delta / maximum||inf

Zero maps to zero.  Legacy linear and signed-rational modes remain available
for old data and non-v8 tasks.
"""

from __future__ import annotations

import numpy as np


LINEAR_SCALE_CLIP_V1 = "linear_scale_clip_v1"
SIGNED_RATIONAL_V1 = "signed_rational_v1"
CUBE_TO_BALL_V1 = "cube_to_ball_v1"
SUPPORTED_NORMALIZATIONS = frozenset(
    (LINEAR_SCALE_CLIP_V1, SIGNED_RATIONAL_V1, CUBE_TO_BALL_V1)
)
DECODE_BOUNDARY_EPSILON = 1e-6


def _validated_values_and_scale(
    values: np.ndarray,
    scale: np.ndarray | float,
) -> tuple[np.ndarray, np.ndarray]:
    values_array = np.asarray(values, dtype=np.float64)
    scale_array = np.asarray(scale, dtype=np.float64)
    try:
        scale_array = np.broadcast_to(scale_array, values_array.shape)
    except ValueError as exc:
        raise ValueError(
            f"scale shape {scale_array.shape} cannot broadcast to "
            f"value shape {values_array.shape}"
        ) from exc
    if not np.all(np.isfinite(values_array)):
        raise ValueError("Cartesian action values must be finite")
    if not np.all(np.isfinite(scale_array)) or np.any(scale_array <= 0.0):
        raise ValueError("Cartesian action scales must be finite and positive")
    return values_array, scale_array


def _validated_ball_values_and_maximum(
    values: np.ndarray,
    maximum: np.ndarray | float,
) -> tuple[np.ndarray, float]:
    """Validate one or more 3-vectors and a scalar ball radius."""
    values_array = np.asarray(values, dtype=np.float64)
    if values_array.ndim == 0 or values_array.shape[-1] != 3:
        raise ValueError(
            "cube-to-ball values must have shape (..., 3), "
            f"got shape {values_array.shape}"
        )
    if not np.all(np.isfinite(values_array)):
        raise ValueError("cube-to-ball values must be finite")

    if isinstance(maximum, (bool, np.bool_)):
        raise ValueError(
            "cube-to-ball maximum must be a finite positive scalar"
        )
    maximum_array = np.asarray(maximum, dtype=np.float64)
    if maximum_array.ndim != 0:
        raise ValueError(
            "cube-to-ball maximum must be a finite positive scalar, "
            f"got shape {maximum_array.shape}"
        )
    maximum_value = float(maximum_array)
    if not np.isfinite(maximum_value) or maximum_value <= 0.0:
        raise ValueError(
            "cube-to-ball maximum must be a finite positive scalar, "
            f"got {maximum_value}"
        )
    return values_array, maximum_value


def _stable_l2_norm_3(values: np.ndarray) -> np.ndarray:
    """Return a last-axis 3D norm without square overflow or underflow."""
    absolute = np.abs(values)
    return np.hypot(
        np.hypot(absolute[..., 0], absolute[..., 1]),
        absolute[..., 2],
    )


def _encode_cube_to_ball(delta: np.ndarray, maximum: float) -> np.ndarray:
    delta_norm = _stable_l2_norm_3(delta)
    if np.any(delta_norm > maximum):
        raise ValueError(
            "physical Cartesian delta is outside the closed cube-to-ball "
            f"ball with maximum norm {maximum}"
        )

    delta_linf = np.max(np.abs(delta), axis=-1)
    direction_cube = np.zeros_like(delta)
    np.divide(
        delta,
        delta_linf[..., None],
        out=direction_cube,
        where=delta_linf[..., None] != 0.0,
    )
    radial = delta_norm / maximum
    return direction_cube * radial[..., None]


def _decode_cube_to_ball(action: np.ndarray, maximum: float) -> np.ndarray:
    if np.any(np.abs(action) > 1.0):
        raise ValueError(
            "normalized Cartesian action is outside the closed cube [-1, 1]"
        )

    action_l2 = _stable_l2_norm_3(action)
    action_linf = np.max(np.abs(action), axis=-1)
    unit = np.zeros_like(action)
    np.divide(
        action,
        action_l2[..., None],
        out=unit,
        where=action_l2[..., None] != 0.0,
    )
    target_norm = maximum * action_linf
    decoded = unit * target_norm[..., None]

    # Floating-point multiplication can place a mathematically in-ball decode
    # one ULP above its target radius.  Correct only that decode-side numerical
    # overshoot; encode validation remains strict and never admits or clips an
    # externally supplied vector whose computed norm exceeds ``maximum``.
    decoded_norm = _stable_l2_norm_3(decoded)
    overshoot = decoded_norm > target_norm
    if np.any(overshoot):
        correction = np.ones_like(decoded_norm)
        np.divide(
            np.nextafter(target_norm, 0.0),
            decoded_norm,
            out=correction,
            where=overshoot,
        )
        decoded = decoded * correction[..., None]
    return decoded


def encode_delta(
    delta: np.ndarray,
    scale: np.ndarray | float,
    normalization: str,
) -> np.ndarray:
    """Encode a physical Cartesian delta into normalized action coordinates."""
    mode = str(normalization).strip().lower()
    if mode == CUBE_TO_BALL_V1:
        delta_array, maximum = _validated_ball_values_and_maximum(delta, scale)
        return _encode_cube_to_ball(delta_array, maximum)

    delta_array, scale_array = _validated_values_and_scale(delta, scale)
    if mode == LINEAR_SCALE_CLIP_V1:
        return delta_array / scale_array
    if mode == SIGNED_RATIONAL_V1:
        return delta_array / (scale_array + np.abs(delta_array))
    raise ValueError(
        f"unsupported Cartesian action normalization {normalization!r}; "
        f"expected one of {sorted(SUPPORTED_NORMALIZATIONS)}"
    )


def decode_action(
    action: np.ndarray,
    scale: np.ndarray | float,
    normalization: str,
    *,
    boundary_epsilon: float = DECODE_BOUNDARY_EPSILON,
) -> np.ndarray:
    """Decode normalized action coordinates into a physical Cartesian delta.

    Policy networks may produce exactly +/-1 after float32 rounding.  The
    signed-rational inverse is unbounded there, so the numerical decode is
    limited to ``1 - boundary_epsilon``.  Real robot execution must apply its
    configured speed/rotation/gap limits to the decoded result.
    """
    mode = str(normalization).strip().lower()
    if mode == CUBE_TO_BALL_V1:
        action_array, maximum = _validated_ball_values_and_maximum(
            action, scale
        )
        return _decode_cube_to_ball(action_array, maximum)

    action_array, scale_array = _validated_values_and_scale(action, scale)
    if mode == LINEAR_SCALE_CLIP_V1:
        return action_array * scale_array
    if mode != SIGNED_RATIONAL_V1:
        raise ValueError(
            f"unsupported Cartesian action normalization {normalization!r}; "
            f"expected one of {sorted(SUPPORTED_NORMALIZATIONS)}"
        )
    epsilon = float(boundary_epsilon)
    if not np.isfinite(epsilon) or not 0.0 < epsilon < 1.0:
        raise ValueError(
            f"boundary_epsilon must be finite in (0,1), got {epsilon}"
        )
    bounded = np.clip(action_array, -1.0 + epsilon, 1.0 - epsilon)
    return scale_array * bounded / (1.0 - np.abs(bounded))
