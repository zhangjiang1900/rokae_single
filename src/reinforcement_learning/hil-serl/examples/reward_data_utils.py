from __future__ import annotations

import json
import pickle as pkl
from datetime import datetime
from pathlib import Path
from typing import Iterable


DEFAULT_DATA_ROOT = Path(__file__).resolve().parents[1] / "data"


def make_reward_session_dir(output_dir=None, output_root=None, now=None) -> Path:
    """Return the reward session directory.

    Default layout:
      <hil-serl>/data/reward/MM_DD/HH_MM

    `output_dir` is an explicit session directory override.
    `output_root` is the data root under which `reward/MM_DD/HH_MM` is created.
    """
    if output_dir:
        return Path(output_dir).expanduser()
    stamp = now or datetime.now()
    root = Path(output_root).expanduser() if output_root else DEFAULT_DATA_ROOT
    return root / "reward" / stamp.strftime("%m_%d") / stamp.strftime("%H_%M")


def _next_index(directory: Path, label: str) -> int:
    existing = []
    for path in directory.glob(f"*_{label}.pkl"):
        try:
            existing.append(int(path.name.split("_", 1)[0]))
        except ValueError:
            continue
    return (max(existing) + 1) if existing else 1


class RewardSampleWriter:
    """Write one classifier transition per pkl file and maintain a session manifest."""

    def __init__(self, session_dir: Path, exp_name: str):
        self.session_dir = Path(session_dir).expanduser()
        self.exp_name = exp_name
        self.success_dir = self.session_dir / "success"
        self.failure_dir = self.session_dir / "failure"
        self.success_dir.mkdir(parents=True, exist_ok=True)
        self.failure_dir.mkdir(parents=True, exist_ok=True)
        self.manifest_path = self.session_dir / "manifest.jsonl"
        self.started_at = datetime.now().isoformat(timespec="seconds")
        self._indices = {
            "success": _next_index(self.success_dir, "success") - 1,
            "failure": _next_index(self.failure_dir, "failure") - 1,
        }
        self._current_trial_paths: list[Path] = []
        self.cancel_count = 0

    @property
    def success_count(self) -> int:
        return self._indices["success"]

    @property
    def failure_count(self) -> int:
        return self._indices["failure"]

    def begin_trial(self):
        self._current_trial_paths = []

    def complete_trial(self):
        self._current_trial_paths = []

    def save(self, label: str, transition) -> Path:
        if label not in ("success", "failure"):
            raise ValueError("label must be 'success' or 'failure'")
        self._indices[label] += 1
        directory = self.success_dir if label == "success" else self.failure_dir
        path = directory / f"{self._indices[label]:06d}_{label}.pkl"
        with open(path, "wb") as f:
            pkl.dump([transition], f)
        row = {
            "timestamp": datetime.now().isoformat(timespec="seconds"),
            "exp_name": self.exp_name,
            "label": label,
            "index": self._indices[label],
            "path": str(path),
        }
        with open(self.manifest_path, "a", encoding="utf-8") as f:
            f.write(json.dumps(row, ensure_ascii=True) + "\n")
        self._current_trial_paths.append(path)
        return path

    def cancel_trial(self, *, reason: str) -> list[Path]:
        removed = []
        for path in list(self._current_trial_paths):
            if path.exists():
                path.unlink()
                removed.append(path)
                if path.parent == self.success_dir:
                    self._indices["success"] = max(0, self._indices["success"] - 1)
                elif path.parent == self.failure_dir:
                    self._indices["failure"] = max(0, self._indices["failure"] - 1)
        self._current_trial_paths = []
        self.cancel_count += 1
        row = {
            "timestamp": datetime.now().isoformat(timespec="seconds"),
            "event": "cancel_trial",
            "exp_name": self.exp_name,
            "reason": reason,
            "removed": [str(path) for path in removed],
        }
        with open(self.manifest_path, "a", encoding="utf-8") as f:
            f.write(json.dumps(row, ensure_ascii=True) + "\n")
        return removed

    def write_summary(self, *, complete: bool, reason: str) -> Path:
        summary = {
            "exp_name": self.exp_name,
            "session_dir": str(self.session_dir),
            "started_at": self.started_at,
            "ended_at": datetime.now().isoformat(timespec="seconds"),
            "complete": bool(complete),
            "reason": reason,
            "success_count": self.success_count,
            "failure_count": self.failure_count,
            "cancel_count": self.cancel_count,
            "manifest": str(self.manifest_path),
        }
        path = self.session_dir / "summary.json"
        with open(path, "w", encoding="utf-8") as f:
            json.dump(summary, f, indent=2, ensure_ascii=True)
            f.write("\n")
        return path


def discover_classifier_paths(data_dir, label_name: str) -> list[Path]:
    """Find legacy bundled pkl files and new per-sample pkl files recursively."""
    if label_name not in ("success", "failure"):
        raise ValueError("label_name must be 'success' or 'failure'")
    root = Path(data_dir).expanduser()
    direct = sorted(root.glob(f"*{label_name}*.pkl"))
    nested = sorted(
        path
        for path in root.rglob(f"*{label_name}*.pkl")
        if path.parent != root
    )
    return direct + nested


def stringify_paths(paths: Iterable[Path]) -> list[str]:
    return [str(path) for path in paths]
