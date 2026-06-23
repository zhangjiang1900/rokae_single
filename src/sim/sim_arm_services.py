#!/usr/bin/env python3
"""
Sim-side stand-in for the C++ arm driver's ROS *service/topic* surface.

Motion already flows through shared memory: `rokae_isaaclab_bridge.py` drives the Isaac arm from
shmArmIn and writes sim feedback to shmArmOut. This node re-creates ONLY the `/arm/*` ROS services
and the `/arm/get_info` topic that the rest of rokae_single (system VR node, RL env, VLA) expects
from the arm node — so those callers run UNCHANGED against the sim. Everything here is a sim no-op
that returns success; `set_joint` ramps shmArmIn so the sim moves to the requested pose.

Isolated under src/sim/; touches no other node and does NOT modify the C++ arm driver.

Run (ROS env, NOT Isaac python). Start the Isaac bridge FIRST (it creates the shm segments):
    source scripts/ros_setup.sh            # rclpy + arm_common on the path
    python3 src/sim/sim_arm_services.py
"""

import math
import os
import sys
import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sim_shm import ShmChannel, ArmStruct, MARK_ARM_IN, MARK_ARM_OUT  # noqa: E402

from arm_common.srv import (  # noqa: E402
    SwitchServo, SetJoints, SetEnable, ClearError, ServoMoveEnable, ServoMove,
)
from arm_common.msg import ArmInfo  # noqa: E402

ARM_DOF = 7
GET_INFO_HZ = 125.0          # matches the real arm node's publish_frequency default
RAMP_VMAX_RAD_S = 0.6        # set_joint ramp speed (constant-speed, no crawl); hand on e-stop first
RAMP_DT = 0.02
RAMP_SETTLE_S = 0.3


def _attach(mark, retries=600, delay=0.1):
    """Attach an existing shm segment (created by the Isaac bridge). Wait/retry for the bridge."""
    last = None
    for _ in range(retries):
        try:
            return ShmChannel(mark, ArmStruct, create=False)
        except OSError as e:
            last = e
            time.sleep(delay)
    raise last


class SimArmServices(Node):
    def __init__(self):
        super().__init__("sim_arm_services")
        self.cb = ReentrantCallbackGroup()
        self.get_logger().info("[sim_arm] waiting for Isaac bridge shm (start the bridge first) ...")
        self.arm_in = _attach(MARK_ARM_IN)     # we WRITE here (set_joint ramp)
        self.arm_out = _attach(MARK_ARM_OUT)   # we READ here (feedback -> get_info)
        self._write_lock = threading.Lock()
        self.get_logger().info("[sim_arm] attached shmArmIn / shmArmOut")

        # --- services: exact names/types from rokae_arm_driver_node_ar5.cpp ---
        self.create_service(SetJoints, "/arm/set_joint", self._set_joint, callback_group=self.cb)
        self.create_service(SetEnable, "/arm/set_enable", self._ok_set_enable, callback_group=self.cb)
        self.create_service(ClearError, "/arm/clear_error", self._ok_clear_error, callback_group=self.cb)
        self.create_service(SwitchServo, "/arm/switch_servo", self._ok_switch_servo, callback_group=self.cb)
        self.create_service(SwitchServo, "/arm/switch_servo_vla", self._ok_switch_servo, callback_group=self.cb)
        self.create_service(SwitchServo, "/arm/switch_servo_rl", self._ok_switch_servo, callback_group=self.cb)
        self.create_service(ServoMoveEnable, "/servo_move_enable", self._ok_servo_move_enable, callback_group=self.cb)
        self.create_service(ServoMove, "/servo_move", self._ok_servo_move, callback_group=self.cb)

        # --- /arm/get_info publisher (relative name -> /arm/get_info), 125 Hz ---
        self.info_pub = self.create_publisher(ArmInfo, "arm/get_info", 10)
        self.create_timer(1.0 / GET_INFO_HZ, self._publish_info, callback_group=self.cb)
        self.get_logger().info("[sim_arm] up: /arm/* services + /arm/get_info. Sim is the arm now.")

    # ---- shm helpers ----
    def _read(self, ch):
        return list(ch.read().left_arm_joints[:ARM_DOF])

    def _write_arm_in(self, joints_rad):
        with self._write_lock:
            s = ArmStruct()
            for i in range(ARM_DOF):
                s.left_arm_joints[i] = float(joints_rad[i])
            self.arm_in.set(s)

    # ---- get_info ----
    def _publish_info(self):
        m = ArmInfo()
        m.online = True
        m.enable = True
        m.arm_mode = 2  # 2 = 透传/servo (matches what callers expect while servoing)
        actual = self._read(self.arm_out)
        command = self._read(self.arm_in)
        for i in range(ARM_DOF):
            m.joints_left[i] = float(actual[i])
            m.command_joints_left[i] = float(command[i])
        # pose_left/pose_quat_left (FK) not available sim-side yet — left zero (see SIM_DROP_IN_PLAN.md).
        self.info_pub.publish(m)

    # ---- service handlers ----
    def _set_joint(self, req, resp):
        """SetJoints.joints_left is DEGREES (real driver deg2rad's). Ramp shmArmIn to it so the
        sim moves there; the bridge's PD follows. Constant-speed ramp = no crawl, like VLA/RL home."""
        target = [math.radians(float(req.joints_left[i])) for i in range(ARM_DOF)]
        cur = self._read(self.arm_out)
        guard = int(20.0 / RAMP_DT)
        for _ in range(guard):
            done = True
            for i in range(ARM_DOF):
                d = target[i] - cur[i]
                cur[i] += max(-RAMP_VMAX_RAD_S * RAMP_DT, min(RAMP_VMAX_RAD_S * RAMP_DT, d))
                if abs(target[i] - cur[i]) > 1e-3:
                    done = False
            self._write_arm_in(cur)
            time.sleep(RAMP_DT)
            if done:
                break
        time.sleep(RAMP_SETTLE_S)
        resp.success = True
        resp.message = "sim set_joint done"
        return resp

    def _ok_switch_servo(self, req, resp):
        resp.success = True
        resp.message = f"sim servo_mode={req.servo_mode}"
        return resp

    def _ok_set_enable(self, req, resp):
        resp.success = True
        resp.message = "sim set_enable"
        return resp

    def _ok_clear_error(self, req, resp):
        resp.success = True
        resp.message = "sim clear_error"
        return resp

    def _ok_servo_move_enable(self, req, resp):
        resp.error_code = 0
        resp.error_msg = "sim"
        return resp

    def _ok_servo_move(self, req, resp):
        resp.success = True
        resp.message = "sim servo_move"
        return resp


def main():
    rclpy.init()
    node = SimArmServices()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.arm_in.close()
        node.arm_out.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
