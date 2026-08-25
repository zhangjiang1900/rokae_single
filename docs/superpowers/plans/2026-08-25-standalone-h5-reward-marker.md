# Standalone H5 Reward Marker Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Stop conversion-time reward creation and add a fully isolated Tkinter tool that writes atomically generated, reward-annotated copies with an operator-selected episode success result.

**Architecture:** Keep `record.py` unchanged and remove reward creation at its actual source in `bag_to_h5.py`. Put all reward-marker domain logic and GUI code in one standalone `reward_mark.py`; expose pure discovery, validation, array-building, output-path, and atomic-copy functions so H5 behavior is testable without opening a display.

**Tech Stack:** Python 3, `unittest`, `h5py`, NumPy, OpenCV, Tkinter, Pillow, `pathlib`, `tempfile`, `shutil`.

---

## File structure

- Modify `bag_to_h5.py`: remove conversion-time reward dataset and reward metadata only.
- Modify `tests/test_bag_to_h5_fk.py`: replace terminal-reward expectations with no-reward conversion expectations.
- Create `src/reinforcement_learning/reward_mark.py`: standalone domain functions, atomic H5 writer, and Tkinter GUI; no `rl_mark.py` import.
- Create `tests/test_reward_mark.py`: headless tests for discovery, validation, reward precedence, naming, copying, metadata, and failure safety.
- Update `docs/agent-plans/standalone-h5-reward-marker.md`: persistent progress, decisions, files, and validation results.

### Task 1: Remove conversion-time rewards

**Files:**
- Modify: `tests/test_bag_to_h5_fk.py:170-178,263-300`
- Modify: `bag_to_h5.py:31,490-496,693-765`

- [ ] **Step 1: Replace the obsolete helper test and conversion assertions**

Delete `test_terminal_reward_handles_empty_and_nonempty_timelines`. In
`test_convert_all_uses_explicit_output_names`, replace reads of `h["reward"]`
and terminal-value assertions with:

```python
self.assertNotIn("reward", h)
metadata = json.loads(h["metadata.json"][()].decode("utf-8"))
self.assertNotIn("reward_semantics", metadata["notes"])
self.assertNotIn("reward_timeline", metadata["notes"])
```

Add a focused metadata test that calls `write_params_meta` on an in-memory H5
and makes the same two `assertNotIn` checks.

- [ ] **Step 2: Run the focused tests and verify RED**

Run:

```bash
python3 -m unittest \
  tests.test_bag_to_h5_fk.BagToH5TimelineAlignmentTest.test_convert_all_uses_explicit_output_names
```

Expected: FAIL because converter outputs still contain `reward`.

- [ ] **Step 3: Remove the production behavior**

In `bag_to_h5.py`:

- remove the `reward` row from the module schema docstring;
- delete `_write_terminal_reward`;
- remove `reward_semantics` and `reward_timeline` from `meta["notes"]`;
- remove `_write_terminal_reward(hf, n_frames)` from `write_one`.

Do not change `record.py`, the three conversion timelines, output names, or any
other H5 dataset.

- [ ] **Step 4: Run the full focused converter suite and verify GREEN**

Run:

```bash
python3 -m unittest tests.test_bag_to_h5_fk
```

Expected: all tests pass with no failures or errors.

- [ ] **Step 5: Commit the converter change**

```bash
git add bag_to_h5.py tests/test_bag_to_h5_fk.py
git commit -m "fix: stop assigning rewards during H5 conversion"
```

### Task 2: Build and validate ordered reward rules

**Files:**
- Create: `tests/test_reward_mark.py`
- Create: `src/reinforcement_learning/reward_mark.py`

- [ ] **Step 1: Write failing pure-domain tests**

Create `tests/test_reward_mark.py`, loading the standalone module by adding
`src/reinforcement_learning` to `sys.path`. Define a temporary-H5 helper and
tests equivalent to:

```python
def make_source(root: Path, episode="16_18_59", alignment="camera", frames=6):
    episode_dir = root / episode
    episode_dir.mkdir(parents=True)
    suffix = "align_camera" if alignment == "camera" else "align_joint"
    path = episode_dir / f"{episode}_{suffix}.h5"
    with h5py.File(path, "w") as hf:
        hf.attrs["root_attr"] = "preserve-me"
        hf.create_dataset("timestamp", data=np.arange(frames, dtype=np.int64))
        hf.create_dataset("payload", data=np.arange(frames * 2).reshape(frames, 2))
        hf.create_dataset("reward", data=np.ones(frames, dtype=np.float32))
        hf.create_dataset("is_success", data=np.uint8(1))
        hf.create_dataset(
            "metadata.json",
            data=json.dumps({"notes": {
                "keep": "yes",
                "reward_semantics": "old",
                "reward_timeline": "timestamp",
            }}),
        )
    return path


class RewardRuleTest(unittest.TestCase):
    def test_later_inclusive_ranges_override_earlier_ranges(self):
        rules = [
            reward_mark.RewardRule(2, 5, 1.0),
            reward_mark.RewardRule(5, 5, 100.0),
        ]
        actual = reward_mark.build_reward_array(6, rules)
        np.testing.assert_array_equal(actual, [0, 1, 1, 1, 100, 0])
        self.assertEqual(actual.dtype, np.dtype(np.float32))

    def test_rule_validation_rejects_invalid_frames_and_nonfinite_values(self):
        invalid = [(0, 1, 1), (3, 2, 1), (1, 7, 1), (1, 1, np.nan)]
        for start, end, value in invalid:
            with self.subTest(start=start, end=end, value=value):
                with self.assertRaises(reward_mark.RewardMarkError):
                    reward_mark.validate_rule(start, end, value, frame_count=6)
```

- [ ] **Step 2: Run the rule tests and verify RED**

Run:

```bash
python3 -m unittest \
  tests.test_reward_mark.RewardRuleTest
```

Expected: import failure because `reward_mark.py` does not exist.

- [ ] **Step 3: Add minimal standalone types and rule functions**

Start `reward_mark.py` with no `rl_mark` import and these public contracts:

```python
ALIGNMENTS = ("camera", "joint")
CAMERAS = ("head", "left", "right")
ALIGNMENT_SUFFIX = {"camera": "align_camera", "joint": "align_joint"}


class RewardMarkError(ValueError):
    pass


@dataclass(frozen=True)
class EpisodeSource:
    episode: str
    episode_dir: Path
    h5_path: Path
    alignment: str


@dataclass(frozen=True)
class RewardRule:
    start_frame: int
    end_frame: int
    value: float


@dataclass(frozen=True)
class H5Summary:
    frame_count: int
    first_timestamp_ns: int
    last_timestamp_ns: int
    fps: float
    cameras: tuple[str, ...]


def validate_rule(start_frame, end_frame, value, frame_count):
    if any(isinstance(item, bool) for item in (start_frame, end_frame)):
        raise RewardMarkError("frame numbers must be integers")
    if not isinstance(start_frame, int) or not isinstance(end_frame, int):
        raise RewardMarkError("frame numbers must be integers")
    try:
        parsed_value = float(value)
    except (TypeError, ValueError) as exc:
        raise RewardMarkError("reward must be numeric") from exc
    if not np.isfinite(parsed_value):
        raise RewardMarkError("reward must be finite")
    if not 1 <= start_frame <= end_frame <= frame_count:
        raise RewardMarkError(
            f"range must satisfy 1 <= start <= end <= {frame_count}"
        )
    return RewardRule(start_frame, end_frame, parsed_value)


def build_reward_array(frame_count, rules):
    if isinstance(frame_count, bool) or not isinstance(frame_count, int) or frame_count < 1:
        raise RewardMarkError("frame_count must be a positive integer")
    rewards = np.zeros(frame_count, dtype=np.float32)
    for candidate in rules:
        rule = validate_rule(
            candidate.start_frame, candidate.end_frame, candidate.value, frame_count
        )
        rewards[rule.start_frame - 1:rule.end_frame] = np.float32(rule.value)
    return rewards


def validate_is_success(value):
    if isinstance(value, bool) or not isinstance(value, (int, np.integer)):
        raise RewardMarkError("is_success must be integer 0 or 1")
    if int(value) not in (0, 1):
        raise RewardMarkError("is_success must be integer 0 or 1")
    return np.uint8(value)
```

- [ ] **Step 4: Run the rule tests and verify GREEN**

Run `python3 -m unittest tests.test_reward_mark.RewardRuleTest`.

Expected: both tests pass.

- [ ] **Step 5: Commit pure reward rules**

```bash
git add src/reinforcement_learning/reward_mark.py tests/test_reward_mark.py
git commit -m "feat: add standalone reward range model"
```

### Task 3: Discover sources and atomically write complete reward copies

**Files:**
- Modify: `tests/test_reward_mark.py`
- Modify: `src/reinforcement_learning/reward_mark.py`

- [ ] **Step 1: Write failing discovery, output, and preservation tests**

Add tests that assert:

```python
sources = reward_mark.discover_episode_sources(root, "camera")
self.assertEqual([source.episode for source in sources], ["16_18_59"])
self.assertEqual(
    reward_mark.reward_output_path(root, sources[0]),
    root / "rollout" / "camera" / "16_18_59_camera_reward.h5",
)
```

Create both camera and joint inputs plus ignored `discard` and `rollout`
directories. Assert each alignment discovers only its matching source and two
matching files in one episode raises `RuntimeError`.

Then generate a copy:

```python
output = reward_mark.write_reward_copy(
    source,
    [reward_mark.RewardRule(2, 4, 1), reward_mark.RewardRule(4, 4, 100)],
    is_success=0,
)
with h5py.File(source.h5_path, "r") as original:
    np.testing.assert_array_equal(original["reward"][:], np.ones(6))
with h5py.File(output, "r") as marked:
    np.testing.assert_array_equal(marked["reward"][:], [0, 1, 1, 100, 0, 0])
    self.assertEqual(marked["is_success"].shape, ())
    self.assertEqual(marked["is_success"].dtype, np.dtype("uint8"))
    self.assertEqual(int(marked["is_success"][()]), 0)
    np.testing.assert_array_equal(marked["payload"][:], np.arange(12).reshape(6, 2))
    self.assertEqual(marked.attrs["root_attr"], "preserve-me")
    metadata = json.loads(marked["metadata.json"][()].decode("utf-8"))
    self.assertEqual(metadata["notes"]["keep"], "yes")
    self.assertNotEqual(metadata["notes"]["reward_semantics"], "old")
    self.assertEqual(metadata["reward_annotation"]["frame_index_base"], 1)
    self.assertEqual(metadata["reward_annotation"]["rules"][1]["value"], 100.0)
```

Also assert missing/invalid `is_success` is rejected, an existing destination
raises `FileExistsError` unless `overwrite=True`, and invalid input leaves the
bytes of an existing destination unchanged.

- [ ] **Step 2: Run the new tests and verify RED**

Run:

```bash
python3 -m unittest \
  tests.test_reward_mark.RewardSourceTest \
  tests.test_reward_mark.RewardWriterTest
```

Expected: FAIL because discovery and writer functions are absent.

- [ ] **Step 3: Implement discovery and source inspection**

Implement:

```python
def discover_episode_sources(data_dir, alignment):
    root = Path(data_dir).expanduser().resolve()
    if alignment not in ALIGNMENTS:
        raise RewardMarkError(f"alignment must be one of {ALIGNMENTS}")
    if not root.is_dir():
        raise FileNotFoundError(f"recording directory not found: {root}")
    suffix = ALIGNMENT_SUFFIX[alignment]
    sources = []
    for episode_dir in sorted(
        path for path in root.iterdir()
        if path.is_dir() and path.name not in {"discard", "rollout"}
    ):
        exact = episode_dir / f"{episode_dir.name}_{suffix}.h5"
        candidates = [exact] if exact.is_file() else sorted(
            episode_dir.glob(f"*_{suffix}.h5")
        )
        if len(candidates) > 1:
            raise RuntimeError(f"multiple {suffix} files in {episode_dir}")
        if candidates:
            sources.append(EpisodeSource(
                episode_dir.name, episode_dir, candidates[0], alignment
            ))
    return sources


def inspect_h5_source(source):
    with h5py.File(source.h5_path, "r") as hf:
        if "timestamp" not in hf:
            raise RewardMarkError(f"H5 has no root timestamp: {source.h5_path}")
        timestamps = np.asarray(hf["timestamp"][:], dtype=np.int64)
        if timestamps.ndim != 1 or len(timestamps) < 1:
            raise RewardMarkError("timestamp must be a non-empty 1D dataset")
        if np.any(np.diff(timestamps) < 0):
            raise RewardMarkError("timestamps are not monotonic")
        cameras = []
        for camera in CAMERAS:
            name = f"cameras/{camera}/color/data"
            if name in hf:
                if len(hf[name]) != len(timestamps):
                    raise RewardMarkError(f"{name} length does not match timestamp")
                cameras.append(camera)
        metadata = _read_metadata(hf)
        value = metadata.get("time_align_info", {}).get("fps")
        try:
            fps = float(value)
        except (TypeError, ValueError):
            duration = float(timestamps[-1] - timestamps[0]) / 1e9
            fps = (len(timestamps) - 1) / duration if duration > 0 else 0.0
        if not np.isfinite(fps) or fps <= 0:
            fps = 30.0 if source.alignment == "camera" else 50.0
        return H5Summary(
            len(timestamps), int(timestamps[0]), int(timestamps[-1]),
            fps, tuple(cameras),
        )


def reward_output_path(data_dir, source):
    root = Path(data_dir).expanduser().resolve()
    destination = (
        root / "rollout" / source.alignment /
        f"{source.episode}_{source.alignment}_reward.h5"
    )
    if destination.resolve() == source.h5_path.resolve():
        raise RewardMarkError("output path must differ from source path")
    return destination
```

Resolve the root; reject invalid alignment or missing root; iterate only
immediate child directories excluding `discard` and `rollout`; prefer the exact
`<episode>_<suffix>.h5`, otherwise accept exactly one `*_<suffix>.h5`; validate
root `timestamp`, monotonicity, camera dataset lengths, metadata FPS fallback,
and return `H5Summary`. Construct the exact approved rollout path and ensure it
does not resolve to the source.

- [ ] **Step 4: Implement atomic copy and metadata provenance**

Implement:

```python
def write_reward_copy(
    source, rules, is_success, output_path=None, overwrite=False
):
    summary = inspect_h5_source(source)
    normalized_rules = [
        validate_rule(r.start_frame, r.end_frame, r.value, summary.frame_count)
        for r in rules
    ]
    rewards = build_reward_array(summary.frame_count, normalized_rules)
    success_value = validate_is_success(is_success)
    destination = Path(output_path) if output_path else reward_output_path(
        source.episode_dir.parent, source
    )
    if destination.exists() and not overwrite:
        raise FileExistsError(destination)
    destination.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary_name = tempfile.mkstemp(
        prefix=f".{destination.stem}.", suffix=".tmp.h5", dir=destination.parent
    )
    os.close(fd)
    temporary = Path(temporary_name)
    try:
        shutil.copy2(source.h5_path, temporary)
        with h5py.File(temporary, "r+") as hf:
            if "reward" in hf:
                del hf["reward"]
            hf.create_dataset("reward", data=rewards, dtype=np.float32)
            if "is_success" in hf:
                del hf["is_success"]
            hf.create_dataset("is_success", data=success_value, dtype=np.uint8)
            _update_reward_metadata(
                hf, source, normalized_rules, int(success_value)
            )
            hf.flush()
        _validate_reward_output(temporary, summary.frame_count)
        os.replace(temporary, destination)
    except Exception:
        temporary.unlink(missing_ok=True)
        raise
    return destination
```

`_update_reward_metadata` decodes a dict-valued `metadata.json` when present,
preserves unrelated fields, replaces the two reward notes with accurate
marker-generated semantics, and writes:

```python
metadata["reward_annotation"] = {
    "schema": "rokae_h5_frame_reward",
    "schema_version": 1,
    "created_by": "reward_mark.py",
    "created_at": datetime.now().astimezone().isoformat(timespec="seconds"),
    "source_h5": source.h5_path.name,
    "alignment": source.alignment,
    "frame_index_base": 1,
    "overlap_policy": "later_rule_wins",
    "default_reward": 0.0,
    "is_success": is_success,
    "rules": [asdict(rule) for rule in rules],
}
```

Replace the scalar metadata dataset in the temporary copy while preserving its
H5 attributes. `_validate_reward_output` reopens the file read-only and checks
timestamp/reward shape equality, exact float32 dtype, and finite values.

- [ ] **Step 5: Run writer tests and verify GREEN**

Run `python3 -m unittest tests.test_reward_mark`.

Expected: all domain and writer tests pass.

- [ ] **Step 6: Commit H5 discovery and writer**

```bash
git add src/reinforcement_learning/reward_mark.py tests/test_reward_mark.py
git commit -m "feat: write isolated reward-marked H5 copies"
```

### Task 4: Add the standalone Tkinter marking GUI

**Files:**
- Modify: `src/reinforcement_learning/reward_mark.py`
- Modify: `tests/test_reward_mark.py`

- [ ] **Step 1: Write failing CLI/static-isolation tests**

Add tests for `build_arg_parser()` defaults and `--list-only`, plus a source
inspection assertion proving the file contains neither `import rl_mark` nor
`from rl_mark`:

```python
args = reward_mark.build_arg_parser().parse_args([str(root)])
self.assertEqual(args.alignment, "camera")
self.assertFalse(args.list_only)
self.assertNotIn("import rl_mark", Path(reward_mark.__file__).read_text())
self.assertNotIn("from rl_mark", Path(reward_mark.__file__).read_text())
```

Patch `launch_gui` in a CLI test so it verifies the resolved date directory and
selected alignment without opening a display. Test `--list-only` output for
camera and joint source names.

- [ ] **Step 2: Run the CLI tests and verify RED**

Run `python3 -m unittest tests.test_reward_mark.RewardCliTest`.

Expected: FAIL because parser, listing, and GUI entry points do not exist.

- [ ] **Step 3: Add CLI and headless listing**

Implement:

```python
def build_arg_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data_dir", type=Path)
    parser.add_argument("--alignment", choices=ALIGNMENTS, default="camera")
    parser.add_argument("--episode")
    parser.add_argument("--list-only", action="store_true")
    return parser


def main():
    args = build_arg_parser().parse_args()
    data_dir = args.data_dir.expanduser().resolve()
    if args.list_only:
        return print_listing(data_dir, args.alignment)
    launch_gui(data_dir, args.alignment, args.episode)
    return 0
```

Keep Tkinter and Pillow imports inside `launch_gui` so importing pure functions
and using `--list-only` remains headless-friendly.

- [ ] **Step 4: Implement the isolated GUI**

Inside `launch_gui`, define a `RewardMarkApp` that owns:

- source list, selected read-only H5 handle, timestamps, current index, playback
  state, ordered `list[RewardRule]`, dirty state, and Tk image references;
- camera/joint combobox and episode list;
- a head/left/right 2x2 preview grid decoded with `cv2.imdecode`;
- 1-based slider, timeline canvas, previous/next/play controls, and current
  frame reward label;
- rule entries for start/end/value, buttons for current-frame start/end, final
  frame, add, update, delete, and clear-all;
- a `ttk.Treeview` preserving rule order and showing start/end/value;
- required success/failure radio buttons backed by an initially-unset variable;
- `Generate Reward H5` and `Generate & Next` buttons;
- dirty-change confirmation on alignment, episode, and window close;
- destination overwrite confirmation before calling `write_reward_copy`;
- keyboard bindings for Space, Left/Right, Shift-Left/Right, and Control-S.

All rule mutations call `validate_rule`, rebuild the current reward array, mark
the episode dirty, redraw the timeline, and refresh the current-frame reward.
Generation reports the exact output path, clears dirty state only after success,
and leaves the source H5 read-only throughout. It refuses generation until the
operator selects success (`1`) or failure (`0`) and passes that integer to
`write_reward_copy`.

- [ ] **Step 5: Run tests and compilation**

Run:

```bash
python3 -m unittest tests.test_reward_mark
python3 -m py_compile src/reinforcement_learning/reward_mark.py
```

Expected: all tests pass and compilation exits zero.

- [ ] **Step 6: Commit the GUI**

```bash
git add src/reinforcement_learning/reward_mark.py tests/test_reward_mark.py
git commit -m "feat: add standalone H5 reward marker GUI"
```

### Task 5: Offline sample validation and documentation handoff

**Files:**
- Modify: `docs/agent-plans/standalone-h5-reward-marker.md`

- [ ] **Step 1: Run all focused automated checks**

```bash
python3 -m unittest tests.test_bag_to_h5_fk tests.test_reward_mark
python3 -m py_compile bag_to_h5.py src/reinforcement_learning/reward_mark.py
git diff --check
```

Expected: zero failures, errors, syntax errors, or whitespace errors.

- [ ] **Step 2: Validate the provided camera sample through a temporary output**

Run a short Python command that imports `reward_mark`, points an
`EpisodeSource` at
`record_data/2026-08-17/16_18_59/16_18_59_align_camera.h5`, hashes the source,
writes a temporary failure output with rules `2..4=1` and `131..131=100`, then asserts:

```python
assert source_hash_before == source_hash_after
assert len(output_h5["reward"]) == len(output_h5["timestamp"])
assert output_h5["reward"].dtype == np.dtype("float32")
assert output_h5["reward"][1:4].tolist() == [1.0, 1.0, 1.0]
assert output_h5["reward"][-1] == 100.0
assert output_h5["is_success"].shape == ()
assert output_h5["is_success"].dtype == np.dtype("uint8")
assert int(output_h5["is_success"][()]) == 0
```

Use `tempfile.TemporaryDirectory`; do not write under the real `rollout`
directory and do not modify the sample.

- [ ] **Step 3: Check the final diff and isolation boundary**

```bash
git status --short
git diff HEAD~3 --stat
git diff HEAD~3 -- record.py src/reinforcement_learning/rl_mark.py
rg -n "(^|\s)(from|import)\s+rl_mark" \
  src/reinforcement_learning/reward_mark.py
```

Expected: no diff for `record.py` or `rl_mark.py`, and no `rl_mark` import.

- [ ] **Step 4: Update the task ledger**

Mark completed success criteria and phases; record each commit, changed file,
exact validation command/result, sample source hash result, remaining untested
GUI-display behavior, and the operator command.

- [ ] **Step 5: Commit final ledger updates if needed**

```bash
git add docs/agent-plans/standalone-h5-reward-marker.md
git commit -m "docs: record reward marker validation"
```
