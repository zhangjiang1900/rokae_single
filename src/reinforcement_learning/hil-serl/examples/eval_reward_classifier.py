#!/usr/bin/env python
"""Offline score report for a trained HIL-SERL reward classifier.

Run from an experiment directory, for example:

    cd examples/experiments/rokae_grasp
    TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python ../../eval_reward_classifier.py \
      --exp_name=rokae_grasp \
      --data_dir=classifier_data_human \
      --checkpoint_dir=classifier_ckpt \
      --threshold=0.95 \
      --require_gripper_closed
"""

from __future__ import annotations

import os
import pickle as pkl

from absl import app, flags
import jax
import numpy as np

from experiments.mappings import CONFIG_MAPPING
from serl_launcher.networks.reward_classifier import load_classifier_func
from reward_data_utils import discover_classifier_paths

FLAGS = flags.FLAGS
flags.DEFINE_string("exp_name", None, "Name of experiment corresponding to folder.")
flags.DEFINE_string("data_dir", "classifier_data", "Classifier data directory.")
flags.DEFINE_string("checkpoint_dir", "classifier_ckpt", "Classifier checkpoint directory.")
flags.DEFINE_float("threshold", 0.95, "Positive score threshold to evaluate.")
flags.DEFINE_bool(
    "require_gripper_closed",
    False,
    "When true, require the flattened ROKAE gripper state at state[0] to be >= 0.5.",
)
flags.DEFINE_integer("max_samples", 0, "Maximum samples per class to score. 0 means all.")
flags.DEFINE_string(
    "obs_key",
    "observations",
    "Transition observation key to score: observations or next_observations.",
)


def sigmoid(x):
    return 1.0 / (1.0 + np.exp(-x))


def load_labelled_samples(data_dir, max_samples):
    paths = []
    for label_name, label in (("success", 1), ("failure", 0)):
        for path in discover_classifier_paths(data_dir, label_name):
            paths.append((path, label))

    if not paths:
        raise SystemExit(f"no *success*.pkl or *failure*.pkl files found in {data_dir}")

    samples = []
    per_label_count = {0: 0, 1: 0}
    for path, label in paths:
        with open(path, "rb") as f:
            data = pkl.load(f)
        for trans in data:
            if FLAGS.obs_key not in trans:
                continue
            obs = trans[FLAGS.obs_key]
            if "images" in obs:
                continue
            if max_samples and per_label_count[label] >= max_samples:
                continue
            samples.append((path, label, obs))
            per_label_count[label] += 1
    if not samples:
        raise SystemExit(f"no usable classifier samples found in {data_dir}")
    return samples


def summarize(name, values):
    values = np.asarray(values, dtype=np.float64)
    if values.size == 0:
        return f"{name}: n=0"
    qs = np.quantile(values, [0.0, 0.1, 0.5, 0.9, 1.0])
    return (
        f"{name}: n={values.size} "
        f"min={qs[0]:.4f} p10={qs[1]:.4f} median={qs[2]:.4f} "
        f"p90={qs[3]:.4f} max={qs[4]:.4f} mean={values.mean():.4f}"
    )


def main(_):
    if FLAGS.exp_name is None:
        raise SystemExit("--exp_name is required")
    if FLAGS.obs_key not in ("observations", "next_observations"):
        raise SystemExit("--obs_key must be observations or next_observations")
    if FLAGS.exp_name not in CONFIG_MAPPING:
        raise SystemExit(f"unknown experiment: {FLAGS.exp_name}")

    data_dir = os.path.abspath(FLAGS.data_dir)
    checkpoint_dir = os.path.abspath(FLAGS.checkpoint_dir)
    if not os.path.isdir(checkpoint_dir) or not os.listdir(checkpoint_dir):
        raise SystemExit(f"classifier checkpoint dir is empty or missing: {checkpoint_dir}")

    config = CONFIG_MAPPING[FLAGS.exp_name]()
    env = config.get_environment(fake_env=True, save_video=False, classifier=False)
    classifier = load_classifier_func(
        key=jax.random.PRNGKey(0),
        sample=env.observation_space.sample(),
        image_keys=config.classifier_keys,
        checkpoint_path=checkpoint_dir,
    )

    samples = load_labelled_samples(data_dir, FLAGS.max_samples)
    rows = []
    for path, label, obs in samples:
        logits = classifier(obs)
        score = float(np.ravel(sigmoid(np.asarray(jax.device_get(logits))))[0])
        state = np.asarray(obs.get("state", []))
        # SERLObsWrapper's ROKAE flattened order is [gripper_pose, joint_pos[0:7]].
        gripper_closed = bool(state.size and float(np.ravel(state)[0]) >= 0.5)
        pred = score >= FLAGS.threshold
        if FLAGS.require_gripper_closed:
            pred = pred and gripper_closed
        rows.append(
            {
                "path": path,
                "label": label,
                "score": score,
                "pred": int(pred),
                "gripper_closed": gripper_closed,
            }
        )

    labels = np.asarray([r["label"] for r in rows], dtype=np.int32)
    preds = np.asarray([r["pred"] for r in rows], dtype=np.int32)
    scores = np.asarray([r["score"] for r in rows], dtype=np.float64)
    tp = int(np.sum((labels == 1) & (preds == 1)))
    tn = int(np.sum((labels == 0) & (preds == 0)))
    fp = int(np.sum((labels == 0) & (preds == 1)))
    fn = int(np.sum((labels == 1) & (preds == 0)))
    acc = (tp + tn) / max(1, len(rows))

    print(f"data_dir: {data_dir}")
    print(f"checkpoint_dir: {checkpoint_dir}")
    print(f"threshold: {FLAGS.threshold}")
    print(f"require_gripper_closed: {FLAGS.require_gripper_closed}")
    print(summarize("success_scores", scores[labels == 1]))
    print(summarize("failure_scores", scores[labels == 0]))
    print(f"confusion: tp={tp} tn={tn} fp={fp} fn={fn} acc={acc:.4f}")
    print(
        "gripper_closed_counts: "
        f"success={sum(r['gripper_closed'] for r in rows if r['label'] == 1)} "
        f"failure={sum(r['gripper_closed'] for r in rows if r['label'] == 0)}"
    )
    if fp:
        worst_fp = sorted((r for r in rows if r["label"] == 0 and r["pred"]), key=lambda x: -x["score"])[:5]
        print("top_false_positives:")
        for row in worst_fp:
            print(f"  score={row['score']:.4f} gripper_closed={row['gripper_closed']} path={row['path']}")
    if fn:
        worst_fn = sorted((r for r in rows if r["label"] == 1 and not r["pred"]), key=lambda x: x["score"])[:5]
        print("top_false_negatives:")
        for row in worst_fn:
            print(f"  score={row['score']:.4f} gripper_closed={row['gripper_closed']} path={row['path']}")


if __name__ == "__main__":
    app.run(main)
