#!/usr/bin/env python3
"""Print the structure of the generated PKL and HDF5 examples."""

from __future__ import annotations

import argparse
import json
import pickle
from pathlib import Path

import h5py
import numpy as np


HERE = Path(__file__).resolve().parent


def describe(value, path: str = "root") -> None:
    if isinstance(value, dict):
        print(f"{path}: dict keys={list(value)}")
        for key, child in value.items():
            describe(child, f"{path}/{key}")
    elif isinstance(value, list):
        print(f"{path}: list len={len(value)}")
        if value:
            describe(value[0], f"{path}[0]")
    else:
        array = np.asarray(value)
        suffix = f" value={array.tolist()}" if array.size <= 8 else ""
        print(f"{path}: shape={array.shape} dtype={array.dtype}{suffix}")


def inspect_pickle(path: Path) -> None:
    print(f"\nPKL: {path.name}")
    # Only unpickle files that you trust. These files were generated locally.
    with path.open("rb") as stream:
        describe(pickle.load(stream))


def inspect_h5(path: Path) -> None:
    print(f"\nH5: {path.name}")
    with h5py.File(path, "r") as hf:
        def visitor(name, obj):
            if isinstance(obj, h5py.Dataset):
                print(f"root/{name}: shape={obj.shape} dtype={obj.dtype}")

        hf.visititems(visitor)
        metadata = hf["metadata.json"][()]
        if isinstance(metadata, bytes):
            metadata = metadata.decode("utf-8")
        print("metadata.json:")
        print(json.dumps(json.loads(metadata), indent=2, ensure_ascii=False))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "paths",
        nargs="*",
        type=Path,
        help="trusted .pkl or .h5 files; defaults to the three generated examples",
    )
    args = parser.parse_args()
    paths = args.paths or [
        HERE / "hil_serl_success_example.pkl",
        HERE / "hil_serl_failure_example.pkl",
        HERE / "rokae_align_camera_example.h5",
    ]
    for path in paths:
        path = path.expanduser().resolve()
        if path.suffix.lower() == ".pkl":
            inspect_pickle(path)
        elif path.suffix.lower() in (".h5", ".hdf5"):
            inspect_h5(path)
        else:
            parser.error(f"unsupported file extension: {path}")


if __name__ == "__main__":
    main()
