import copy
import pathlib
import sys
import unittest


WORKSPACE_ROOT = pathlib.Path(__file__).resolve().parents[1]
BOTTLE_DIR = (
    WORKSPACE_ROOT
    / "src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion"
)
if str(BOTTLE_DIR) not in sys.path:
    sys.path.insert(0, str(BOTTLE_DIR))

import select_actor_crop
from rl_mark import validate_crop_config


def valid_crop_config(classifier_camera="left"):
    cameras = {}
    for camera in ("head", "left", "right"):
        cameras[camera] = {
            "mode": "full_frame",
            "top": 0,
            "left": 0,
            "height": 480,
            "width": 640,
            "source_height": 480,
            "source_width": 640,
        }
    return {
        "schema": "rokae_rl_crop_config",
        "schema_version": 1,
        "frame_index_base": 1,
        "source": {
            "episode": "10_58_47",
            "alignment": "align_camera",
            "h5_file": "10_58_47_align_camera.h5",
            "frame": 100,
            "frame_count": 300,
        },
        "output": {
            "width": 128,
            "height": 128,
            "color_order": "BGR",
        },
        "classifier_camera": classifier_camera,
        "cameras": cameras,
        "updated_at": "2026-07-20T10:00:00+08:00",
    }


class ActorLiveCropTest(unittest.TestCase):
    def test_replaces_only_classifier_camera_and_keeps_schema_compatible(self):
        base = valid_crop_config()
        original = copy.deepcopy(base)

        result = select_actor_crop.build_actor_crop_config(
            base,
            camera="left",
            image_shape=(480, 640, 3),
            roi=(80, 40, 320, 240),
            base_path="/data/demo/rl_crop.json",
            topic="/left/color/image_raw/compressed",
            captured_at="2026-07-23T12:00:00+08:00",
        )

        self.assertEqual(base, original)
        self.assertEqual(result["cameras"]["head"], original["cameras"]["head"])
        self.assertEqual(result["cameras"]["right"], original["cameras"]["right"])
        self.assertEqual(
            result["cameras"]["left"],
            {
                "mode": "roi",
                "top": 40,
                "left": 80,
                "height": 240,
                "width": 320,
                "source_height": 480,
                "source_width": 640,
            },
        )
        self.assertEqual(result["classifier_camera"], "left")
        self.assertEqual(
            result["actor_runtime_crop"]["topic"],
            "/left/color/image_raw/compressed",
        )
        validate_crop_config(result)

    def test_refuses_to_edit_a_non_classifier_camera(self):
        with self.assertRaisesRegex(ValueError, "must match classifier_camera"):
            select_actor_crop.build_actor_crop_config(
                valid_crop_config(),
                camera="right",
                image_shape=(480, 640, 3),
                roi=(0, 0, 100, 100),
                base_path="/data/demo/rl_crop.json",
                topic="/right/color/image_raw/compressed",
            )

    def test_right_classifier_camera_selects_right_camera_contract(self):
        result = select_actor_crop.build_actor_crop_config(
            valid_crop_config(classifier_camera="right"),
            camera="right",
            image_shape=(480, 640, 3),
            roi=(20, 30, 400, 300),
            base_path="/data/demo/rl_crop.json",
            topic=select_actor_crop.CAMERA_TOPICS["right"],
        )

        self.assertEqual(result["classifier_camera"], "right")
        self.assertEqual(
            result["actor_runtime_crop"]["topic"],
            "/right/color/image_raw/compressed",
        )
        validate_crop_config(result)


if __name__ == "__main__":
    unittest.main()
