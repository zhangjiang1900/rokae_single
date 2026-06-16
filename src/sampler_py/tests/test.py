from typing import List, Union, Dict, Tuple
from multiprocessing import Process, Queue, Manager, cpu_count
from queue import Empty
import time

import cv2
import h5py
import numpy as np
import rosbag2_py
import toml
from cv_bridge import CvBridge
from pydantic import BaseModel
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage, Image
from datetime import datetime, timezone

bag_path = "LoongDataMiddleware/tmp/workspace/2025-10-30T1026.07/temp/bag"
storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id="sqlite3")
converter_options = rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr")
reader = rosbag2_py.SequentialReader()
reader.open(storage_options, converter_options)
mete_data = reader.get_metadata()
print(mete_data.starting_time)
print(mete_data.duration)
print(mete_data.message_count)


create_time = (
    datetime.fromtimestamp(mete_data.starting_time.nanoseconds / 1e9, tz=timezone.utc).astimezone().replace(microsecond=0)
)
duration_sec = mete_data.duration.nanoseconds / 1e9

print("创建时间:", create_time)
print("持续时间(秒):", duration_sec)
