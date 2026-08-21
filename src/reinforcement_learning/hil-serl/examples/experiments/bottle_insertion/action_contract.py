"""Lightweight action contract shared by bottle RL and offline conversion.

Keep this module dependency-free so dataset tools can load the exact task
scales without importing ROS, JAX, cameras, or the real robot environment.
"""

import math
import pathlib
import sys


_WORKSPACE_ROOT = pathlib.Path(__file__).resolve().parents[6]
_PERIOD_CONFIG_DIR = (
    _WORKSPACE_ROOT / "src" / "config" / "period_config"
)
if str(_PERIOD_CONFIG_DIR) not in sys.path:
    sys.path.insert(0, str(_PERIOD_CONFIG_DIR))

from period_config import load_period_config


_PERIOD_CONFIG = load_period_config()
PERIOD_CONFIG_SOURCE = str(_PERIOD_CONFIG.source_path)
PERIOD_CONFIG_REVISION = _PERIOD_CONFIG.revision
PERIOD_CONFIG_FINGERPRINT = _PERIOD_CONFIG.fingerprint
PERIOD_CONFIG_SUMMARY = _PERIOD_CONFIG.summary()


ACTION_CONTRACT_VERSION = 8
CARTESIAN_ACTION_FRAME = "eef_body"
CARTESIAN_ACTION_NORMALIZATION = "cube_to_ball_v1"
TRANSLATION_COMPOSITION = (
    "p_command_next = p_command + R_command @ dp_eef"
)
ROTATION_COMPOSITION = (
    "R_command_next = R_command @ Exp(drot_eef)"
)

CONTROL_PERIOD_S = _PERIOD_CONFIG.rl.inference.transition_period_s
CONTROL_HZ = int(round(1.0 / CONTROL_PERIOD_S))
if not math.isclose(
    CONTROL_PERIOD_S * CONTROL_HZ,
    1.0,
    rel_tol=1e-9,
    abs_tol=1e-9,
):
    raise ValueError(
        "RL transition period must resolve to an integer CONTROL_HZ; "
        f"got rl_transition_period_s={CONTROL_PERIOD_S}"
    )

DEMO_TRANSITION_PERIOD_S = (
    _PERIOD_CONFIG.rl.data_transformer.demo_transition_period_s
)
CLASSIFIER_SAMPLE_PERIOD_S = (
    _PERIOD_CONFIG.rl.data_transformer.classifier_sample_period_s
)
# v8 maps normalized translation and rotation-vector three-vectors to closed
# Euclidean balls.  These are hard per-transition maximum norms, not
# component-wise scales and not clipping thresholds.
EE_TRANSLATION_MAX_NORM_M = 0.03
EE_ROTATION_MAX_NORM_RAD = math.radians(2.0)

# Online execution guard only. It does not change Demo normalization. Policy
# execution pauses/shortens new translation commands before the outstanding
# base-frame armIn-to-armOut position gap would exceed 40 mm.
POLICY_MAX_COMMAND_FEEDBACK_TRANSLATION_GAP_M = 0.04
