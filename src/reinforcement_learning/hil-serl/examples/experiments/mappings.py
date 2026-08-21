CONFIG_MAPPING = {}

# Franka examples need the franka_env package + Franka-only hardware deps (pyspacemouse, pyrealsense,
# hidapi, ...). Guard them so a Rokae-only install can still load ROKAE tasks.
try:
    from experiments.ram_insertion.config import TrainConfig as RAMInsertionTrainConfig
    from experiments.usb_pickup_insertion.config import TrainConfig as USBPickupInsertionTrainConfig
    from experiments.object_handover.config import TrainConfig as ObjectHandoverTrainConfig
    from experiments.egg_flip.config import TrainConfig as EggFlipTrainConfig
    CONFIG_MAPPING.update({
        "ram_insertion": RAMInsertionTrainConfig,
        "usb_pickup_insertion": USBPickupInsertionTrainConfig,
        "object_handover": ObjectHandoverTrainConfig,
        "egg_flip": EggFlipTrainConfig,
    })
except Exception as e:  # noqa: BLE001
    print(f"[mappings] Franka configs unavailable ({e}); Rokae configs still load.")

from experiments.rokae_grasp.config import TrainConfig as RokaeGraspTrainConfig  # noqa: E402
from experiments.bottle_insertion.config import TrainConfig as BottleInsertionTrainConfig  # noqa: E402

CONFIG_MAPPING["rokae_grasp"] = RokaeGraspTrainConfig
CONFIG_MAPPING["bottle_insertion"] = BottleInsertionTrainConfig
