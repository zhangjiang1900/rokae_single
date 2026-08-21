#!/usr/bin/env python3
"""Generate tiny, hardware-free examples of the two recording formats.

The examples mirror:

* third/hil-serl/examples/record_success_fail.py with the ram_insertion config;
* record.py -> bag_to_h5.py's camera-aligned HDF5 output.

They are structural examples, not robot demonstrations and not training data.
"""

from __future__ import annotations

import json
import pickle
from pathlib import Path

import cv2
import h5py
import numpy as np


HERE = Path(__file__).resolve().parent
N_ROKAE_FRAMES = 4


def _rgb_image(seed: int) -> np.ndarray:
    """Return a deterministic 128x128 RGB image for a HIL-SERL observation."""
    yy, xx = np.mgrid[:128, :128]
    return np.stack(
        (
            (xx + seed * 17) % 256,
            (yy * 2 + seed * 29) % 256,
            ((xx + yy) // 2 + seed * 43) % 256,
        ),
        axis=-1,
    ).astype(np.uint8)


def _hil_serl_observation(step: int) -> dict[str, np.ndarray]:
    # ChunkingWrapper(obs_horizon=1) adds the leading dimension.
    state = np.linspace(-0.2, 0.2, 19, dtype=np.float32) + step * 0.001
    return {
        "state": state[None, :],
        "wrist_1": _rgb_image(step)[None, ...],
        "wrist_2": _rgb_image(step + 10)[None, ...],
    }


def _hil_serl_transition(step: int) -> dict:
    return {
        "observations": _hil_serl_observation(step),
        "actions": np.zeros((6,), dtype=np.float64),
        "next_observations": _hil_serl_observation(step + 1),
        # record_success_fail.py stores the environment reward here. The manual
        # classifier label is inferred later from the success/failure file.
        "rewards": 0,
        "masks": 1.0,
        "dones": False,
    }


def write_hil_serl_examples() -> None:
    success = [_hil_serl_transition(20)]
    failures = [_hil_serl_transition(0), _hil_serl_transition(1)]
    with (HERE / "hil_serl_success_example.pkl").open("wb") as stream:
        pickle.dump(success, stream)
    with (HERE / "hil_serl_failure_example.pkl").open("wb") as stream:
        pickle.dump(failures, stream)


def _jpeg(camera_index: int, frame_index: int) -> np.ndarray:
    """Return one 640x480 BGR frame encoded as a uint8 JPEG byte vector."""
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    image[..., camera_index % 3] = 70 + frame_index * 35
    image[..., (camera_index + 1) % 3] = np.linspace(
        0, 255, image.shape[1], dtype=np.uint8
    )[None, :]
    cv2.putText(
        image,
        f"camera={camera_index} frame={frame_index}",
        (45, 250),
        cv2.FONT_HERSHEY_SIMPLEX,
        1.0,
        (255, 255, 255),
        2,
        cv2.LINE_AA,
    )
    ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 90])
    if not ok:
        raise RuntimeError("failed to encode example JPEG")
    return encoded.reshape(-1)


def _write_jpeg_stream(hf: h5py.File, camera: str, camera_index: int, ts: np.ndarray) -> None:
    group = hf.require_group(f"cameras/{camera}/color")
    variable_uint8 = h5py.vlen_dtype(np.dtype("uint8"))
    data = group.create_dataset("data", shape=(len(ts),), dtype=variable_uint8)
    for i in range(len(ts)):
        data[i] = _jpeg(camera_index, i)
    group.create_dataset("timestamp", data=ts)
    # In a real aligned file this records which native camera frame was selected.
    group.create_dataset("source_timestamp", data=ts + (camera_index - 1) * 1_000_000)


def write_rokae_example() -> None:
    path = HERE / "rokae_align_camera_example.h5"
    ts = np.arange(N_ROKAE_FRAMES, dtype=np.int64) * 33_333_333
    t = np.arange(N_ROKAE_FRAMES, dtype=np.float32)[:, None]
    joint_offset = np.arange(7, dtype=np.float32)[None, :] * 0.01
    state_arm = 0.1 + t * 0.002 + joint_offset
    action_arm = state_arm + 0.001
    state_position = np.column_stack(
        (
            0.40 + t[:, 0] * 0.001,
            np.full(N_ROKAE_FRAMES, 0.10, dtype=np.float32),
            0.25 + t[:, 0] * 0.002,
        )
    ).astype(np.float32)
    action_position = state_position.copy()
    action_position[:, 2] += 0.001
    orientation = np.tile(
        np.array([[1.0, 0.0, 0.0, 0.0]], dtype=np.float32),
        (N_ROKAE_FRAMES, 1),
    )

    with h5py.File(path, "w") as hf:
        for camera_index, camera in enumerate(("head", "left", "right")):
            _write_jpeg_stream(hf, camera, camera_index, ts)

        hf.create_dataset("timestamp", data=ts)
        hf.create_dataset("joints/timestamp", data=ts)
        hf.create_dataset("joints/source_timestamp", data=ts + 500_000)
        hf.create_dataset("joints/state/arm/position", data=state_arm)
        hf.create_dataset(
            "joints/state/arm/velocity",
            data=np.full((N_ROKAE_FRAMES, 7), 0.1, dtype=np.float32),
        )
        hf.create_dataset(
            "joints/state/arm/torque",
            data=np.full((N_ROKAE_FRAMES, 7), 0.2, dtype=np.float32),
        )
        hf.create_dataset(
            "joints/state/effector/position",
            data=np.zeros((N_ROKAE_FRAMES, 1), dtype=np.float32),
        )
        hf.create_dataset("joints/state/end/position", data=state_position)
        hf.create_dataset("joints/state/end/orientation", data=orientation)
        hf.create_dataset("joints/action/arm/position", data=action_arm)
        hf.create_dataset(
            "joints/action/effector/position",
            data=np.zeros((N_ROKAE_FRAMES, 1), dtype=np.float32),
        )
        hf.create_dataset("joints/action/end/position", data=action_position)
        hf.create_dataset("joints/action/end/orientation", data=orientation)

        reward = np.zeros((N_ROKAE_FRAMES,), dtype=np.float32)
        reward[-1] = 1.0
        hf.create_dataset("reward", data=reward)

        for camera in ("head", "left", "right"):
            params = {
                "manufacturer": "example",
                "mode": camera,
                "width": 640,
                "height": 480,
                "fps": 30,
            }
            hf.create_dataset(
                f"parameters/camera/{camera}.json", data=json.dumps(params)
            )

        metadata = {
            "ver": "1.0.0-example",
            "robot": "RokaeSingleArm-AR5",
            "arm_dof": 7,
            "bag_path": "STRUCTURAL_EXAMPLE_ONLY/bag",
            "time_align_info": {
                "mode": "align_camera",
                "aligned": True,
                "algorithm": "example_30fps",
                "fps": 30.0,
                "frame_count": N_ROKAE_FRAMES,
            },
            "notes": {
                "images": "variable-length JPEG uint8 byte vectors",
                "arm_units": "rad",
                "end_pos_units": "m + wxyz quaternion",
                "reward_semantics": "final row=1, all earlier rows=0",
                "structural_example": True,
            },
        }
        hf.create_dataset("metadata.json", data=json.dumps(metadata, indent=2))


def main() -> None:
    write_hil_serl_examples()
    write_rokae_example()
    print(f"Wrote examples to {HERE}")


if __name__ == "__main__":
    main()
