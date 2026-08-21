import pathlib
import sys
import tempfile
import unittest

import gymnasium as gym
import numpy as np


EXAMPLES_DIR = pathlib.Path(__file__).resolve().parents[2] / "examples"

if str(EXAMPLES_DIR) not in sys.path:
    sys.path.insert(0, str(EXAMPLES_DIR))

from train_hgdagger import (  # noqa: E402
    CountingMemoryEfficientReplayBufferDataStore,
    _dump_intervention_transitions,
    _saved_intervention_transition_count,
)


def _isolated_correction(marker):
    observation = {
        "state": np.full((1, 2), marker, dtype=np.float32),
        "head": np.full((1, 2, 2, 1), marker, dtype=np.uint8),
        "right": np.full((1, 2, 2, 1), marker + 1, dtype=np.uint8),
    }
    next_observation = {
        "state": np.full((1, 2), marker + 10, dtype=np.float32),
        "head": np.full((1, 2, 2, 1), marker + 10, dtype=np.uint8),
        "right": np.full((1, 2, 2, 1), marker + 11, dtype=np.uint8),
    }
    action = np.zeros(7, dtype=np.float32)
    action[0] = marker
    return {
        "observations": observation,
        "actions": action,
        "next_observations": next_observation,
        "rewards": np.float32(0.0),
        "masks": np.float32(0.0),
        "dones": True,
    }


class TrainImitationProtocolTest(unittest.TestCase):
    def test_sparse_dagger_corrections_keep_their_own_observation_pixels(self):
        observation_space = gym.spaces.Dict(
            {
                "state": gym.spaces.Box(
                    -np.inf,
                    np.inf,
                    shape=(1, 2),
                    dtype=np.float32,
                ),
                "head": gym.spaces.Box(
                    0,
                    255,
                    shape=(1, 2, 2, 1),
                    dtype=np.uint8,
                ),
                "right": gym.spaces.Box(
                    0,
                    255,
                    shape=(1, 2, 2, 1),
                    dtype=np.uint8,
                ),
            }
        )
        action_space = gym.spaces.Box(
            -1.0,
            1.0,
            shape=(7,),
            dtype=np.float32,
        )
        replay = CountingMemoryEfficientReplayBufferDataStore(
            observation_space,
            action_space,
            capacity=32,
            image_keys=("head", "right"),
        )
        replay.begin_counting_online_inserts()
        replay.insert(_isolated_correction(1))
        replay.insert(_isolated_correction(2))

        self.assertEqual(replay.online_insert_count, 2)
        batch = replay.sample(128)
        actions = np.asarray(batch["actions"])
        head = np.asarray(batch["observations"]["head"])
        next_head = np.asarray(batch["next_observations"]["head"])
        for index in range(actions.shape[0]):
            marker = int(round(float(actions[index, 0])))
            self.assertIn(marker, (1, 2))
            self.assertEqual(int(head[index, 0, 0, 0, 0]), marker)
            self.assertEqual(
                int(next_head[index, 0, 0, 0, 0]),
                marker + 10,
            )

    def test_correction_chunks_are_counted_and_never_overwritten(self):
        with tempfile.TemporaryDirectory() as tmp:
            transitions = [_isolated_correction(1)]
            path = _dump_intervention_transitions(tmp, 17, transitions)

            self.assertEqual(transitions, [])
            self.assertTrue(path.endswith("demo_buffer/transitions_17.pkl"))
            self.assertEqual(_saved_intervention_transition_count(tmp), 1)
            with self.assertRaisesRegex(RuntimeError, "overwrite"):
                _dump_intervention_transitions(
                    tmp,
                    17,
                    [_isolated_correction(2)],
                )


if __name__ == "__main__":
    unittest.main()
