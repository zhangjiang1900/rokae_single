#!/usr/bin/env python
"""Build bootstrap reward-classifier data from already converted HIL-SERL demos.

This is an offline helper for Rokae bring-up. It does not replace the official
human-labelled success/failure collection loop, but it gives a first visual
classifier dataset before running the real actor.

Positive samples are taken from the last few next-observations of successful
episodes. Negative samples are taken from earlier non-success observations,
leaving a configurable tail gap before success to reduce ambiguous labels.
"""

import argparse
import copy
import glob
import os
import pickle
import random
from pathlib import Path

import numpy as np


def split_episodes(transitions):
    episode = []
    for trans in transitions:
        episode.append(trans)
        if bool(trans.get("dones", False)):
            yield episode
            episode = []
    if episode:
        yield episode


def as_classifier_transition(obs, label):
    return {
        "observations": copy.deepcopy(obs),
        "next_observations": copy.deepcopy(obs),
        "actions": np.zeros(1, dtype=np.float32),
        "rewards": float(label),
        "masks": 0.0 if label else 1.0,
        "dones": bool(label),
        "grasp_penalty": 0.0,
        "infos": {"bootstrap_classifier_label": "success" if label else "failure"},
    }


def load_transitions(paths):
    transitions = []
    for path in paths:
        with open(path, "rb") as f:
            data = pickle.load(f)
        transitions.extend(data)
    return transitions


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--demo_path",
        action="append",
        default=[],
        help="Converted HIL-SERL demo pkl. Can be passed multiple times.",
    )
    parser.add_argument(
        "--demo_glob",
        default="",
        help="Optional glob for converted HIL-SERL demo pkls.",
    )
    parser.add_argument(
        "--out_dir",
        default=os.path.join(
            os.path.dirname(os.path.abspath(__file__)),
            "experiments",
            "rokae_grasp",
            "classifier_data",
        ),
    )
    parser.add_argument("--prefix", default="rokae_grasp_bootstrap_from_demos")
    parser.add_argument("--success_tail_steps", type=int, default=6)
    parser.add_argument("--failure_stride", type=int, default=5)
    parser.add_argument("--failure_exclude_tail", type=int, default=30)
    parser.add_argument("--max_failures", type=int, default=600)
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()

    paths = list(args.demo_path)
    if args.demo_glob:
        paths.extend(glob.glob(args.demo_glob))
    paths = sorted({os.path.abspath(p) for p in paths})
    if not paths:
        raise SystemExit("no demo pkl files provided")

    transitions = load_transitions(paths)
    episodes = list(split_episodes(transitions))
    success_samples = []
    failure_candidates = []

    for episode in episodes:
        success_indices = [
            i for i, trans in enumerate(episode)
            if float(trans.get("rewards", 0.0)) > 0.5
            or bool(trans.get("infos", {}).get("succeed", False))
        ]
        if not success_indices:
            continue
        success_idx = success_indices[-1]
        start = max(0, success_idx - args.success_tail_steps + 1)
        for trans in episode[start:success_idx + 1]:
            success_samples.append(as_classifier_transition(trans["next_observations"], 1))

        stop = max(0, success_idx - args.failure_exclude_tail)
        for trans in episode[:stop:args.failure_stride]:
            failure_candidates.append(as_classifier_transition(trans["observations"], 0))

    rng = random.Random(args.seed)
    rng.shuffle(failure_candidates)
    failure_samples = failure_candidates[: args.max_failures]

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    success_path = out_dir / f"{args.prefix}_success.pkl"
    failure_path = out_dir / f"{args.prefix}_failure.pkl"
    with open(success_path, "wb") as f:
        pickle.dump(success_samples, f)
    with open(failure_path, "wb") as f:
        pickle.dump(failure_samples, f)

    print(f"demo files: {len(paths)}")
    print(f"episodes: {len(episodes)}")
    print(f"success samples: {len(success_samples)} -> {success_path}")
    print(f"failure samples: {len(failure_samples)} -> {failure_path}")
    if len(success_samples) == 0 or len(failure_samples) == 0:
        raise SystemExit("classifier dataset is empty; check demo labels and episode boundaries")


if __name__ == "__main__":
    main()
