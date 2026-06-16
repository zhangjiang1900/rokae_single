#!/usr/bin/env python3

import math
import os
import time
from typing import Optional

import rclpy
from rclpy.node import Node

from arm_common.msg import ArmInfo
from bridge_common.msg import BridgeInfo
from remote_common.msg import VpControl
from system_common.msg import SystemInfo

EVENT_THRESHOLD_RAD = 0.03
CMD_ACT_CHANGE_LOG_EPS_RAD = 0.01
POSE_POS_EVENT_THRESHOLD_M = 0.003
POSE_ROT_EVENT_THRESHOLD_RAD = 0.03
BUTTON_ANALOG_EPS = 0.02
RENDER_INTERVAL_S = 0.2
REPO_ROOT = os.environ.get("ROKAE_HOME", os.path.join(os.path.expanduser("~"), "rokae"))
LOG_PATH = os.path.join(REPO_ROOT, "logs/vr_teleop_monitor_latest.txt")
LATEST_ARM_ERROR_PATH = os.path.join(REPO_ROOT, "logs/arm_latest_error.txt")
ARM_NODE_EVENT_LOG_PATH = os.path.join(REPO_ROOT, "logs/arm_node_vr_teleop_latest.txt")
ARM_NODE_CYCLE_LOG_PATH = os.path.join(REPO_ROOT, "logs/arm_node_vr_teleop_cycles_latest.csv")


def fmt_vec(values, precision=4):
    return "[" + ", ".join(f"{float(v): .{precision}f}" for v in values) + "]"


def fmt_xyz_mm(values, precision=1):
    return "[" + ", ".join(f"{float(v) * 1000.0: .{precision}f}" for v in values) + "]"


def fmt_pose_xyz_rpy_mm_deg(values, pos_precision=1, rot_precision=1):
    pose_display = [
        float(values[0]) * 1000.0,
        float(values[1]) * 1000.0,
        float(values[2]) * 1000.0,
        math.degrees(float(values[3])),
        math.degrees(float(values[4])),
        math.degrees(float(values[5])),
    ]
    return (
        "["
        + ", ".join(
            [
                f"{pose_display[0]: .{pos_precision}f}",
                f"{pose_display[1]: .{pos_precision}f}",
                f"{pose_display[2]: .{pos_precision}f}",
                f"{pose_display[3]: .{rot_precision}f}",
                f"{pose_display[4]: .{rot_precision}f}",
                f"{pose_display[5]: .{rot_precision}f}",
            ]
        )
        + "]"
    )


def fmt_joint_deg(values, precision=1):
    return "[" + ", ".join(f"{math.degrees(float(v)): .{precision}f}" for v in values) + "]"


def infer_active_controller(system_msg: Optional[SystemInfo], vr_msg: Optional[VpControl]) -> str:
    if system_msg is not None:
        msg_text = system_msg.msg.lower()
        if "left controller" in msg_text:
            return "left"
        if "right controller" in msg_text:
            return "right"
    if vr_msg is not None:
        if bool(vr_msg.button_lb) and not bool(vr_msg.button_rb):
            return "left"
        if bool(vr_msg.button_rb) and not bool(vr_msg.button_lb):
            return "right"
    return "unknown"


def max_abs_diff(a, b):
    return max(abs(float(x) - float(y)) for x, y in zip(a, b))


def vec_step_norm(a, b):
    return math.sqrt(sum((float(x) - float(y)) ** 2 for x, y in zip(a, b)))


def vec_step_max(a, b):
    return max(abs(float(x) - float(y)) for x, y in zip(a, b))


def buttons_snapshot(msg: VpControl):
    return {
        "A": bool(msg.button_a),
        "B": bool(msg.button_b),
        "X": bool(msg.button_x),
        "Y": bool(msg.button_y),
        "LB": bool(msg.button_lb),
        "RB": bool(msg.button_rb),
        "LT": float(msg.button_lt),
        "RT": float(msg.button_rt),
        "JL": int(msg.joystick_left),
        "JR": int(msg.joystick_right),
        "L_INIT": bool(msg.left_is_init_pos),
        "R_INIT": bool(msg.right_is_init_pos),
    }


def active_buttons_text(msg: VpControl) -> str:
    return (
        f"A={msg.button_a} B={msg.button_b} X={msg.button_x} Y={msg.button_y} "
        f"LB={msg.button_lb} RB={msg.button_rb} "
        f"LT={msg.button_lt:0.3f} RT={msg.button_rt:0.3f} "
        f"JL={msg.joystick_left} JR={msg.joystick_right} "
        f"L_INIT={msg.left_is_init_pos} R_INIT={msg.right_is_init_pos}"
    )


class VrTeleopMonitor(Node):
    def __init__(self):
        super().__init__("vr_teleop_monitor")

        self.bridge_msg: Optional[BridgeInfo] = None
        self.bridge_stamp = 0.0

        self.vr_msg: Optional[VpControl] = None
        self.vr_stamp = 0.0

        self.system_msg: Optional[SystemInfo] = None
        self.system_stamp = 0.0

        self.arm_msg: Optional[ArmInfo] = None
        self.arm_stamp = 0.0

        self.prev_vr_right_pos = None
        self.prev_vr_left_pos = None
        self.vr_right_step = 0.0
        self.vr_left_step = 0.0

        self.prev_cmd_left = None
        self.prev_ik_left = None
        self.prev_act_left = None
        self.cmd_left_step = 0.0
        self.ik_left_step = 0.0
        self.act_left_step = 0.0
        self.cmd_left_step_max = 0.0
        self.ik_left_step_max = 0.0
        self.act_left_step_max = 0.0
        self.prev_cmd_act_max = 0.0
        self.event_count = 0
        self.prev_button_snapshot = None
        self.prev_system_target_pose = None
        self.prev_system_msg_text = None
        self.prev_lb_pressed = False

        self.log_fp = open(LOG_PATH, "w", encoding="utf-8", buffering=1)
        self.log_fp.write(f"VR teleop monitor session start: {time.strftime('%F %T')}\n")
        self.log_fp.write(
            f"threshold_joint_deg={math.degrees(EVENT_THRESHOLD_RAD):.2f}\n\n"
        )
        self.log_fp.write(
            "teleop_chain=VR button -> system remote plan target "
            "[system_info arm_pose_left_exp / arm_joints_left_exp] "
            "-> shmArmIn.left_arm_joints -> arm RT final command "
            "[arm/get_info command_joints_left] -> arm actual joint [deg]\n"
        )
        self.log_fp.write(
            "note=current architecture is q_wheel-style: system side computes "
            "the left-arm joint target and arm side only follows shm joint target "
            "in RT servo mode\n\n"
        )
        self.log_fp.write(
            "arm-node official FK/IK detailed logs:\n"
            f"    events={ARM_NODE_EVENT_LOG_PATH}\n"
            f"    8ms_cycles={ARM_NODE_CYCLE_LOG_PATH}\n\n"
        )

        self.create_subscription(BridgeInfo, "/bridge/get_info", self.on_bridge, 10)
        self.create_subscription(VpControl, "/system_vr/vr_state", self.on_vr_state, 10)
        self.create_subscription(SystemInfo, "/system_vr/get_info", self.on_system, 10)
        self.create_subscription(ArmInfo, "/arm/get_info", self.on_arm, 10)

        self.create_timer(RENDER_INTERVAL_S, self.render)

    def on_bridge(self, msg: BridgeInfo):
        self.bridge_msg = msg
        self.bridge_stamp = time.monotonic()

    def on_vr_state(self, msg: VpControl):
        if self.prev_vr_right_pos is not None:
            self.vr_right_step = vec_step_norm(msg.right_pos, self.prev_vr_right_pos)
        if self.prev_vr_left_pos is not None:
            self.vr_left_step = vec_step_norm(msg.left_pos, self.prev_vr_left_pos)

        self.prev_vr_right_pos = list(msg.right_pos)
        self.prev_vr_left_pos = list(msg.left_pos)
        self.vr_msg = msg
        self.vr_stamp = time.monotonic()
        self.maybe_log_button_event(msg)

    def on_system(self, msg: SystemInfo):
        self.system_msg = msg
        self.system_stamp = time.monotonic()
        self.maybe_log_system_event(msg)

    def on_arm(self, msg: ArmInfo):
        if self.prev_cmd_left is not None:
            self.cmd_left_step = vec_step_norm(msg.command_joints_left, self.prev_cmd_left)
            self.cmd_left_step_max = vec_step_max(msg.command_joints_left, self.prev_cmd_left)
        if self.prev_ik_left is not None:
            self.ik_left_step = vec_step_norm(msg.command_joints_right, self.prev_ik_left)
            self.ik_left_step_max = vec_step_max(msg.command_joints_right, self.prev_ik_left)
        if self.prev_act_left is not None:
            self.act_left_step = vec_step_norm(msg.joints_left, self.prev_act_left)
            self.act_left_step_max = vec_step_max(msg.joints_left, self.prev_act_left)

        self.prev_cmd_left = list(msg.command_joints_left)
        self.prev_ik_left = list(msg.command_joints_right)
        self.prev_act_left = list(msg.joints_left)
        self.arm_msg = msg
        self.arm_stamp = time.monotonic()
        self.maybe_log_joint_event(msg)

    def read_latest_arm_error(self):
        data = {"id": "n/a", "timestamp": "", "content": "", "repair": ""}
        try:
            with open(LATEST_ARM_ERROR_PATH, "r", encoding="utf-8") as fp:
                for line in fp:
                    line = line.rstrip("\n")
                    if "=" not in line:
                        continue
                    k, v = line.split("=", 1)
                    if k in data:
                        data[k] = v
        except FileNotFoundError:
            pass
        return data

    def log_event(self, category: str, summary: str, extra_lines=None):
        self.event_count += 1
        self.log_fp.write(
            f"[{time.strftime('%F %T')}] event={self.event_count} type={category} {summary}\n"
        )
        if extra_lines:
            for line in extra_lines:
                self.log_fp.write(f"    {line}\n")

    def logging_enabled(self) -> bool:
        return True

    def maybe_log_button_event(self, msg: VpControl):
        snapshot = buttons_snapshot(msg)
        if self.prev_button_snapshot is None:
            self.prev_button_snapshot = snapshot
            return

        changes = []
        for key in ("A", "B", "X", "Y", "LB", "RB", "L_INIT", "R_INIT", "JL", "JR"):
            if snapshot[key] != self.prev_button_snapshot[key]:
                changes.append(f"{key}:{self.prev_button_snapshot[key]}->{snapshot[key]}")
        for key in ("LT", "RT"):
            if abs(snapshot[key] - self.prev_button_snapshot[key]) > BUTTON_ANALOG_EPS:
                changes.append(f"{key}:{self.prev_button_snapshot[key]:0.3f}->{snapshot[key]:0.3f}")

        self.prev_button_snapshot = snapshot
        interesting = any(
            token.startswith(("X:", "LB:", "RB:", "L_INIT:", "R_INIT:", "JL:", "JR:", "LT:", "RT:"))
            for token in changes
        )
        if not changes or not interesting:
            return

        self.log_event(
            "vr_button",
            "changes=" + ", ".join(changes),
            [
                f"buttons={active_buttons_text(msg)}",
            ],
        )

        if not self.prev_lb_pressed and bool(msg.button_lb):
            extra = [
                f"buttons={active_buttons_text(msg)}",
                "vr_left_abs_pos_m=" + fmt_vec(msg.left_pos, 5),
                "vr_left_abs_rot_xyz_rad=" + fmt_vec(msg.left_rot, 5),
                "vr_left_abs_rot_xyz_deg="
                + fmt_vec([math.degrees(float(v)) for v in msg.left_rot], 2),
            ]
            if self.system_msg is not None:
                extra.extend(
                    [
                        f"system_msg={self.system_msg.msg}",
                        "system_actual_pose_left_raw="
                        + fmt_vec(self.system_msg.arm_pose_left[:6], 4),
                        "system_target_joint_deg="
                        + fmt_joint_deg(self.system_msg.arm_joints_left_exp, 2),
                    ]
                )
            if self.arm_msg is not None:
                extra.extend(
                    [
                        "arm_actual_pose_left_raw="
                        + fmt_vec(self.arm_msg.pose_left[:6], 4),
                        "arm_actual_joint_deg="
                        + fmt_joint_deg(self.arm_msg.joints_left, 2),
                        "arm_rt_cmd_joint_deg="
                        + fmt_joint_deg(self.arm_msg.command_joints_left, 2),
                    ]
                )
            self.log_event("lb_press_snapshot", "LB rising edge snapshot", extra)

        self.prev_lb_pressed = bool(msg.button_lb)

    def maybe_log_system_event(self, msg: SystemInfo):
        target_pose = list(msg.arm_pose_left_exp[:6])
        target_pos_step = 0.0
        target_rot_step = 0.0
        if self.prev_system_target_pose is not None:
            target_pos_step = vec_step_max(target_pose[:3], self.prev_system_target_pose[:3])
            target_rot_step = vec_step_max(target_pose[3:], self.prev_system_target_pose[3:])

        status_changed = (self.prev_system_msg_text is not None and msg.msg != self.prev_system_msg_text)
        self.prev_system_target_pose = target_pose
        self.prev_system_msg_text = msg.msg

        if not self.logging_enabled():
            return

        should_log = False
        if self.prev_system_target_pose is None:
            should_log = True
        if target_pos_step > POSE_POS_EVENT_THRESHOLD_M:
            should_log = True
        if target_rot_step > POSE_ROT_EVENT_THRESHOLD_RAD:
            should_log = True
        if status_changed:
            should_log = True

        if not should_log:
            return

        extra = [
            f"system_msg={msg.msg}",
            "system_target_joint_deg=" + fmt_joint_deg(msg.arm_joints_left_exp, 1),
            "vr_target_kind=cartesian",
            "vr_target_xyz_rpy(mm,mm,mm,deg,deg,deg)="
            + fmt_pose_xyz_rpy_mm_deg(target_pose, 1, 1),
        ]

        self.log_event(
            "vr_target",
            f"pos_step_max_mm={target_pos_step * 1000.0:0.2f} "
            f"rpy_step_max_deg={math.degrees(target_rot_step):0.2f}",
            extra,
        )

    def maybe_log_joint_event(self, msg: ArmInfo):
        cmd_act_max = max_abs_diff(msg.command_joints_left, msg.joints_left)
        ik_act_max = max_abs_diff(msg.command_joints_right, msg.joints_left)
        ik_cmd_max = max_abs_diff(msg.command_joints_right, msg.command_joints_left)
        if not self.logging_enabled():
            self.prev_cmd_act_max = cmd_act_max
            return

        should_log = False

        if self.cmd_left_step_max > EVENT_THRESHOLD_RAD:
            should_log = True
        if self.act_left_step_max > EVENT_THRESHOLD_RAD:
            should_log = True
        if cmd_act_max > EVENT_THRESHOLD_RAD and (
            self.prev_cmd_act_max <= EVENT_THRESHOLD_RAD
            or abs(cmd_act_max - self.prev_cmd_act_max) > CMD_ACT_CHANGE_LOG_EPS_RAD
        ):
            should_log = True

        if not should_log:
            self.prev_cmd_act_max = cmd_act_max
            return

        vr_rb = self.vr_msg.button_rb if self.vr_msg is not None else False
        vr_lb = self.vr_msg.button_lb if self.vr_msg is not None else False
        vr_right_step = self.vr_right_step if self.vr_msg is not None else 0.0
        vr_left_step = self.vr_left_step if self.vr_msg is not None else 0.0
        system_msg = self.system_msg.msg if self.system_msg is not None else "n/a"
        controller = infer_active_controller(self.system_msg, self.vr_msg)
        target_pose = (
            list(self.system_msg.arm_pose_left_exp[:6])
            if self.system_msg is not None
            else [0.0] * 6
        )
        system_joint_target = (
            list(self.system_msg.arm_joints_left_exp)
            if self.system_msg is not None
            else [0.0] * 7
        )
        extra = [
            f"system_msg={system_msg}",
            "arm_ik_source="
            f"{controller}_controller"
            f" LB={vr_lb} RB={vr_rb}"
            f" left_step_m={vr_left_step:0.5f}"
            f" right_step_m={vr_right_step:0.5f}",
            f"system_target_joint_deg={fmt_joint_deg(system_joint_target, 1)}",
            "arm_ik_from_vr_target_xyz_rpy(mm,mm,mm,deg,deg,deg)="
            + fmt_pose_xyz_rpy_mm_deg(target_pose, 1, 1),
            "arm_actual_xyz_rpy(mm,mm,mm,deg,deg,deg)="
            + fmt_pose_xyz_rpy_mm_deg(msg.pose_left[:6], 1, 1),
            f"arm_ik_joint_deg={fmt_joint_deg(msg.command_joints_right, 1)}",
            f"arm_rt_cmd_joint_deg={fmt_joint_deg(msg.command_joints_left, 1)}",
            f"arm_actual_joint_deg={fmt_joint_deg(msg.joints_left, 1)}",
        ]
        latest_err = self.read_latest_arm_error()
        if latest_err["content"]:
            extra.append(
                f"arm_latest_error=id={latest_err['id']} content={latest_err['content']}"
            )
        self.log_event(
            "arm_state",
            f"cmd_step_max_deg={math.degrees(self.cmd_left_step_max):.2f} "
            f"ik_step_max_deg={math.degrees(self.ik_left_step_max):.2f} "
            f"act_step_max_deg={math.degrees(self.act_left_step_max):.2f} "
            f"cmd_act_max_deg={math.degrees(cmd_act_max):.2f} "
            f"ik_act_max_deg={math.degrees(ik_act_max):.2f} "
            f"ik_cmd_max_deg={math.degrees(ik_cmd_max):.2f} "
            f"err_l={msg.error_code_l}",
            extra,
        )
        self.prev_cmd_act_max = cmd_act_max

    def age(self, stamp):
        if stamp <= 0.0:
            return "n/a"
        return f"{time.monotonic() - stamp:0.3f}s"

    def render(self):
        os.system("clear")
        print("VR Teleop Monitor")
        print(f"time: {time.strftime('%F %T')}")
        print(f"log_path: {LOG_PATH}")
        print(f"log_threshold_joint_deg: {math.degrees(EVENT_THRESHOLD_RAD):.2f}")
        print(
            "teleop_chain: VR button -> system remote plan target "
            "[system_info arm_pose_left_exp / arm_joints_left_exp] "
            "-> shmArmIn.left_arm_joints -> arm/get_info command_joints_left "
            "-> arm actual joint [deg]"
        )
        print()

        if self.vr_msg is None:
            print("vr_state: waiting for /system_vr/vr_state")
        else:
            print(
                "vr_button:"
                f" online={self.vr_msg.online}"
                f" {active_buttons_text(self.vr_msg)}"
                f" age={self.age(self.vr_stamp)}"
            )

        if self.system_msg is None:
            print("system_vr: waiting for /system_vr/get_info")
        else:
            controller = infer_active_controller(self.system_msg, self.vr_msg)
            print(
                "vr_target:"
                f" arm_online={self.system_msg.arm_online}"
                f" enable={self.system_msg.enable}"
                f" controller={controller}"
                f" msg={self.system_msg.msg}"
                f" age={self.age(self.system_stamp)}"
            )
            print(
                "vr_target_xyz_rpy(mm,mm,mm,deg,deg,deg): "
                + fmt_pose_xyz_rpy_mm_deg(self.system_msg.arm_pose_left_exp[:6], 1, 1)
            )
            print(
                "system_target_joint_deg            : "
                + fmt_joint_deg(self.system_msg.arm_joints_left_exp, 1)
            )

        if self.arm_msg is None:
            print("arm: waiting for /arm/get_info")
            return

        cmd_act_max = max_abs_diff(self.arm_msg.command_joints_left, self.arm_msg.joints_left)
        ik_act_max = max_abs_diff(self.arm_msg.command_joints_right, self.arm_msg.joints_left)
        ik_cmd_max = max_abs_diff(self.arm_msg.command_joints_right, self.arm_msg.command_joints_left)
        latest_err = self.read_latest_arm_error()
        print(
            "arm:"
            f" online={self.arm_msg.online}"
            f" enable={self.arm_msg.enable}"
            f" mode={self.arm_msg.arm_mode}"
            f" err_l={self.arm_msg.error_code_l}"
            f" age={self.age(self.arm_stamp)}"
        )
        if latest_err["content"]:
            print(
                f"arm_latest_error: id={latest_err['id']} content={latest_err['content']}"
            )
        if self.system_msg is not None:
            print(
                "arm_ik_from_vr_target(mm,mm,mm,deg,deg,deg): "
                + fmt_pose_xyz_rpy_mm_deg(self.system_msg.arm_pose_left_exp[:6], 1, 1)
            )
        print(
            "arm_actual_xyz_rpy(mm,mm,mm,deg,deg,deg): "
            + fmt_pose_xyz_rpy_mm_deg(self.arm_msg.pose_left[:6], 1, 1)
        )
        print(
            "arm_ik_joint_deg                  : "
            + fmt_joint_deg(self.arm_msg.command_joints_right, 1)
        )
        print(
            "arm_rt_cmd_joint_deg              : "
            + fmt_joint_deg(self.arm_msg.command_joints_left, 1)
        )
        print(
            "arm_actual_joint_deg              : "
            + fmt_joint_deg(self.arm_msg.joints_left, 1)
        )
        print(
            "arm_joint_delta:"
            f" |rt-actual|_max={math.degrees(cmd_act_max):0.2f} deg"
            f" |ik-actual|_max={math.degrees(ik_act_max):0.2f} deg"
            f" |ik-rt|_max={math.degrees(ik_cmd_max):0.2f} deg"
            f" ik_step_deg={math.degrees(self.ik_left_step):0.2f}"
            f" ik_step_max_deg={math.degrees(self.ik_left_step_max):0.2f}"
            f" rt_step_deg={math.degrees(self.cmd_left_step):0.2f}"
            f" rt_step_max_deg={math.degrees(self.cmd_left_step_max):0.2f}"
            f" actual_step_deg={math.degrees(self.act_left_step):0.2f}"
            f" actual_step_max_deg={math.degrees(self.act_left_step_max):0.2f}"
        )
        print(f"log_events: {self.event_count}")
        print()
        print("Use this to judge:")
        print("1. 先看 vr_button，确认按键是否真的触发")
        print("2. 再看 vr_target / system_target_joint_deg，确认 system remote plan 的目标是否变化")
        print("3. 最后看 arm_state，分清 system 目标、arm RT 最终命令、机械臂实际关节")

    def destroy_node(self):
        try:
            if hasattr(self, "log_fp") and self.log_fp and not self.log_fp.closed:
                self.log_fp.write(f"\nVR teleop monitor session end: {time.strftime('%F %T')}\n")
                self.log_fp.close()
        finally:
            super().destroy_node()


def main():
    rclpy.init()
    node = VrTeleopMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
