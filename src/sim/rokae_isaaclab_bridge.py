"""
Isaac Lab <-> rokae_single shared-memory bridge.

Runs the Rokae AR5 (left) arm in Isaac Lab and makes it the SHM PEER of rokae_single: it creates
shmArmIn/Out + shmGripperIn/Out and, every physics step,
    reads shmArmIn (7 joint targets)  -> set_joint_position_target -> sim.step
    writes sim joint_pos              -> shmArmOut
So any rokae_single code that only talks to shared memory (monitor_arm_shm, the RL RokaeEnv's shm
writes, a teleop writer, ...) drives the SIM arm with ZERO changes — just don't run the real arm driver.

This is fully isolated under src/sim/ and touches nothing else. Gripper is NOT simulated (AR5 URDF is
arm-only): shmGripperIn is passed through to shmGripperOut so gripper reads still work.

Run:
    cd /home/zj/IsaacLab && ./isaaclab.sh -p /home/zj/rokae_single/src/sim/rokae_isaaclab_bridge.py
    (add --headless to run without a window)

Read-only trajectory-command test:
    cd /home/zj/IsaacLab
    ./isaaclab.sh -p /home/zj/rokae_single/src/sim/rokae_isaaclab_bridge.py -test_traj
"""

import argparse
import math
import os
import re

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description="Rokae AR5 Isaac Lab <-> shm bridge")
parser.add_argument("--urdf", default="/home/zj/rokae_single/src/URDF/"
                    "AR5-5_07L-W4C4A2_description/urdf/AR5-5_07L-W4C4A2.urdf")
parser.add_argument("--stiffness", type=float, default=600.0, help="joint PD stiffness (tune)")
parser.add_argument("--damping", type=float, default=60.0, help="joint PD damping (tune)")
parser.add_argument("--test_steps", type=int, default=0,
                    help="if >0, run this many physics steps then exit (safe self-test)")
parser.add_argument("-test_traj", "--test-traj", action="store_true",
                    help="read shmArmIn and drive Isaac, but do not create/write any shm. "
                         "Use this while the real arm driver owns shmArmOut.")
parser.add_argument("--test-traj-hz", type=float, default=125.0,
                    help="Isaac physics/read frequency in -test_traj mode; default 125Hz = 8ms")
parser.add_argument("--shm-wait-sec", type=float, default=60.0,
                    help="seconds to wait for shmArmIn in -test_traj mode")
parser.add_argument("--require-shm-at-start", action="store_true",
                    help="in -test_traj mode, fail at startup if shmArmIn is not available. "
                         "Default is lazy attach: start Isaac immediately and poll shmArmIn.")
parser.add_argument("--cameras", action="store_true",
                    help="render head/left/right cameras and write RGB to image shm for "
                         "sim_camera_publisher (ALSO pass --enable_cameras so Isaac renders sensors)")
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
if args_cli.test_traj_hz <= 0.0:
    parser.error("--test-traj-hz must be > 0")
if args_cli.shm_wait_sec < 0.0:
    parser.error("--shm-wait-sec must be >= 0")

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

# ---- everything below runs after the sim app is up ----
import numpy as np  # noqa: E402
import torch  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.assets import Articulation, ArticulationCfg  # noqa: E402
from isaaclab.actuators import ImplicitActuatorCfg  # noqa: E402
from isaaclab.sim import SimulationContext, SimulationCfg  # noqa: E402
from isaaclab.sim.converters import UrdfConverter, UrdfConverterCfg  # noqa: E402
from pxr import Sdf, UsdPhysics  # noqa: E402

import sys  # noqa: E402
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sim_shm import (  # noqa: E402
    ShmChannel, ArmStruct, GripperStruct, ImageChannel,
    MARK_ARM_IN, MARK_ARM_OUT, MARK_GRIPPER_IN, MARK_GRIPPER_OUT,
    MARK_CAM_HEAD, MARK_CAM_LEFT, MARK_CAM_RIGHT, IMG_W, IMG_H,
)

ARM_DOF = 7
JOINT_PREFIX = "AR5_5_07L_W4C4A2_joint_"   # USD-sanitized ('-' is invalid in USD prim names)
HOME_DEG = [0.0, 11.729, 0.0, 47.249, 0.0, 31.022, 0.0]   # = system init_joint_[0] / RL HOME_JOINTS_DEG
PHYSICS_SCENE_PATH = "/World/physicsScene"


def _sanitize_urdf_for_usd(src_urdf):
    """USD prim names can't contain '-', but the AR5 URDF names everything
    'AR5-5_07L-W4C4A2_*' AND the importer names geometry prims after the mesh-file
    basename. Both must be hyphen-free or URDF import hard-fails ('Used null prim' ->
    empty USD -> no articulation). Writes a sibling '.isaac_*.urdf' with:
      (1) '-'->'_' inside every link/joint name="" & parent/child link="" value, and
      (2) each mesh filename="" repointed at an absolute, hyphen-free symlink (the real
          on-disk .stl is left untouched; we just give it a USD-legal basename).
    Returns the sanitized URDF path."""
    src_dir = os.path.dirname(src_urdf)          # .../<pkg>/urdf
    pkg_root = os.path.dirname(src_dir)          # .../<pkg>   (package:// root)
    with open(src_urdf) as f:
        text = f.read()
    # (1) prim names: link/joint/robot 'name=' and parent/child 'link='
    text = re.sub(r'\b(name|link)="([^"]*)"',
                  lambda m: f'{m.group(1)}="{m.group(2).replace("-", "_")}"', text)
    # (2) mesh filenames -> hyphen-free symlinks (importer prim-names after basename)
    link_dir = os.path.join(src_dir, ".isaac_meshes")
    os.makedirs(link_dir, exist_ok=True)

    def _fix_mesh(m):
        ref = m.group(1)
        path = ref
        if path.startswith("package://"):           # package://<pkg>/rest -> pkg_root/rest
            rest = path[len("package://"):].split("/", 1)
            path = os.path.join(pkg_root, rest[1]) if len(rest) == 2 else os.path.join(pkg_root, rest[0])
        elif path.startswith("file://"):
            path = path[len("file://"):]
        if not os.path.isabs(path):
            path = os.path.join(src_dir, path)
        if not os.path.exists(path):                 # can't resolve -> leave original ref
            return m.group(0)
        link = os.path.join(link_dir, os.path.basename(path).replace("-", "_"))
        if not os.path.lexists(link):
            os.symlink(os.path.realpath(path), link)
        return f'filename="{link}"'

    text = re.sub(r'filename="([^"]*)"', _fix_mesh, text)
    dst = os.path.join(src_dir, ".isaac_" + os.path.basename(src_urdf))
    with open(dst, "w") as f:
        f.write(text)
    return dst


def _make_cameras():
    """3 world-fixed cameras (head/left/right) for the sim image pipeline.

    ⚠ UNVERIFIED (needs a GPU/Isaac run to tune): the camera POSES below are first-pass guesses and
    the `rot` quaternions are placeholders — aim them at the workspace in-sim. NOTE: ideally `head`
    is WRIST-mounted (true eye-in-hand, like the real D405) by setting its prim parent to the TCP
    link; it is world-fixed here so the pipeline runs without resolving the USD TCP link name (TODO).
    Requires launching with --enable_cameras so Isaac actually renders the sensors.
    """
    from isaaclab.sensors import Camera, CameraCfg
    spawn = sim_utils.PinholeCameraCfg(focal_length=18.0, clipping_range=(0.02, 20.0))
    common = dict(height=IMG_H, width=IMG_W, data_types=["rgb"], update_period=0.0, spawn=spawn)
    poses = {  # name: (pos xyz, rot quat wxyz) in world; rot are placeholders — adjust in-sim
        "head":  ((0.45, 0.00, 0.95), (0.0, 0.707, 0.0, 0.707)),   # top-down-ish over the table
        "left":  ((0.75, 0.55, 0.75), (0.0, 0.0, 0.0, 1.0)),
        "right": ((0.75, -0.55, 0.75), (0.0, 0.0, 0.0, 1.0)),
    }
    cams = {}
    for name, (pos, rot) in poses.items():
        cams[name] = Camera(CameraCfg(
            prim_path=f"/World/cam_{name}",
            offset=CameraCfg.OffsetCfg(pos=pos, rot=rot, convention="world"),
            **common))
    return cams


def _ensure_physics_scene(path: str) -> None:
    """Make the active stage's physics scene explicit before Articulation init."""
    import omni.usd
    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(path)
    if prim.IsValid() and prim.GetTypeName() == "PhysicsScene":
        print(f"[bridge] physics scene: {path}")
        return
    UsdPhysics.Scene.Define(stage, Sdf.Path(path))
    print(f"[bridge] created physics scene: {path}")


def main():
    # 1) URDF -> USD (cached). Sanitize link/joint names first ('-' is illegal in USD).
    src_urdf = _sanitize_urdf_for_usd(args_cli.urdf)
    print(f"[bridge] converting URDF -> USD: {args_cli.urdf}\n[bridge] USD-safe names -> {src_urdf}")
    cvt = UrdfConverter(UrdfConverterCfg(
        asset_path=src_urdf,
        fix_base=True,
        merge_fixed_joints=True,
        joint_drive=UrdfConverterCfg.JointDriveCfg(
            gains=UrdfConverterCfg.JointDriveCfg.PDGainsCfg(
                stiffness=args_cli.stiffness, damping=args_cli.damping)),
    ))
    usd_path = cvt.usd_path
    print(f"[bridge] USD: {usd_path}")

    # 2) sim + scene
    sim_hz = args_cli.test_traj_hz if args_cli.test_traj else 120.0
    sim = SimulationContext(SimulationCfg(
        dt=1.0 / sim_hz,
        device=args_cli.device,
        physics_prim_path=PHYSICS_SCENE_PATH,
    ))
    _ensure_physics_scene(PHYSICS_SCENE_PATH)
    print(f"[bridge] physics/read frequency: {sim_hz:.1f}Hz ({1000.0 / sim_hz:.3f}ms)")
    sim.set_camera_view([2.0, 2.0, 1.5], [0.0, 0.0, 0.4])
    sim_utils.GroundPlaneCfg().func("/World/ground", sim_utils.GroundPlaneCfg())
    sim_utils.DomeLightCfg(intensity=2500.0).func("/World/Light", sim_utils.DomeLightCfg(intensity=2500.0))

    # 3) AR5 articulation, started at HOME
    home_rad = {f"{JOINT_PREFIX}{i+1}": math.radians(HOME_DEG[i]) for i in range(ARM_DOF)}
    robot = Articulation(ArticulationCfg(
        prim_path="/World/Robot",
        spawn=sim_utils.UsdFileCfg(usd_path=usd_path),
        init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, 0.0), joint_pos=home_rad),
        actuators={"arm": ImplicitActuatorCfg(
            joint_names_expr=[".*"], stiffness=args_cli.stiffness, damping=args_cli.damping)},
    ))

    # 3b) optional cameras -> write rendered RGB to image shm for sim_camera_publisher
    cams = _make_cameras() if args_cli.cameras else {}
    if cams:
        print(f"[bridge] cameras: {list(cams)} (also pass --enable_cameras so Isaac renders them)")

    sim.reset()
    dt = sim.get_physics_dt()

    # 4) joint-name mapping: driver index di(0..6) -> sim dof index
    names = list(robot.data.joint_names)
    print(f"[bridge] sim joint order: {names}")
    try:
        order = [names.index(f"{JOINT_PREFIX}{i+1}") for i in range(ARM_DOF)]
    except ValueError as e:
        print(f"[bridge][FATAL] joint name mismatch: {e}\n  expected {JOINT_PREFIX}1..7, got {names}")
        return

    read_only_test = bool(args_cli.test_traj)
    if read_only_test:
        print("[bridge] -test_traj mode: READ shmArmIn only; do not create/write any shared memory.")
        print("[bridge] Isaac will hold HOME until shmArmIn appears, then follow the same commands as the real arm.")

    arm_in = arm_out = grip_in = grip_out = None
    if read_only_test:
        if args_cli.require_shm_at_start:
            print(f"[bridge] waiting up to {args_cli.shm_wait_sec:.1f}s for shmArmIn...")
            arm_in = ShmChannel(MARK_ARM_IN, ArmStruct, create=False, wait_sec=args_cli.shm_wait_sec)
            print("[bridge] attached shmArmIn read-only. Driving Isaac from the same commands as the real arm.")
        else:
            print("[bridge] lazy shm attach enabled: not waiting for shmArmIn at startup.")
    else:
        # 5) shm — the bridge CREATES the segments (no C++ driver in sim)
        arm_in = ShmChannel(MARK_ARM_IN, ArmStruct, create=True)
        arm_out = ShmChannel(MARK_ARM_OUT, ArmStruct, create=True)
        grip_in = ShmChannel(MARK_GRIPPER_IN, GripperStruct, create=True)
        grip_out = ShmChannel(MARK_GRIPPER_OUT, GripperStruct, create=True)

        # init shm to HOME so the first reads (by us AND by rokae_single) don't snap to 0
        home_vec = np.array([math.radians(d) for d in HOME_DEG], dtype=np.float64)
        init = ArmStruct()
        for di in range(ARM_DOF):
            init.left_arm_joints[di] = float(home_vec[di])
        arm_in.set(init)
        arm_out.set(init)
        print("[bridge] shm created (armIn/out, gripperIn/out) at HOME. Driving sim from shmArmIn now.")

    img_chans = {}
    if cams and not read_only_test:
        img_chans = {"head": ImageChannel(MARK_CAM_HEAD, create=True),
                     "left": ImageChannel(MARK_CAM_LEFT, create=True),
                     "right": ImageChannel(MARK_CAM_RIGHT, create=True)}
        print("[bridge] image shm created (head/left/right) - run sim_camera_publisher to republish.")
    elif cams:
        print("[bridge] -test_traj mode: camera image shm writes are disabled too.")

    # 6) main loop:
    #    normal mode: shmArmIn -> sim -> shmArmOut
    #    -test_traj: shmArmIn -> sim only, no shm writes
    step_count = 0
    next_attach_t = 0.0
    while simulation_app.is_running():
        if args_cli.test_steps > 0 and step_count >= args_cli.test_steps:
            print(f"[bridge] test_steps={args_cli.test_steps} reached — self-test OK, exiting.")
            break
        step_count += 1
        if read_only_test and arm_in is None:
            now = step_count * dt
            if now >= next_attach_t:
                next_attach_t = now + 1.0
                try:
                    arm_in = ShmChannel(MARK_ARM_IN, ArmStruct, create=False, wait_sec=0.0)
                    print("[bridge][test_traj] attached shmArmIn. Driving Isaac from real/VLA commands.")
                except OSError:
                    if step_count == 1 or step_count % int(max(1, sim_hz)) == 0:
                        print("[bridge][test_traj] shmArmIn not available yet; holding HOME.")

        if arm_in is None:
            cmd = np.array([math.radians(d) for d in HOME_DEG], dtype=np.float64)
        else:
            cmd = np.asarray(arm_in.read().left_arm_joints[:ARM_DOF], dtype=np.float64)

        if read_only_test and arm_in is not None and (step_count == 1 or step_count % 120 == 0):
            print("[bridge][test_traj] read shmArmIn cmd_deg=%s" % (
                np.array2string(np.degrees(cmd), precision=1, suppress_small=True),
            ))
        targets = robot.data.joint_pos.clone()
        for di in range(ARM_DOF):
            v = cmd[di]
            if math.isfinite(v):
                targets[0, order[di]] = float(v)
        robot.set_joint_position_target(targets)
        robot.write_data_to_sim()
        sim.step()
        robot.update(dt)

        jp = robot.data.joint_pos[0].detach().cpu().numpy()
        if not read_only_test:
            out = ArmStruct()
            for di in range(ARM_DOF):
                out.left_arm_joints[di] = float(jp[order[di]])
            arm_out.set(out)

            g = grip_in.read().gripper[0]      # gripper not simulated -> passthrough so reads work
            go = GripperStruct(); go.gripper[0] = float(g); go.gripper[1] = 0.0
            grip_out.set(go)

        # cameras: render -> image shm. UNVERIFIED Isaac API: output["rgb"] is (N,H,W,3|4) uint8.
        for name, cam in cams.items():
            cam.update(dt)
            out = cam.data.output.get("rgb")
            if img_chans and out is not None and len(out) > 0:
                img_chans[name].write_rgb(out[0, :, :, :3].detach().cpu().numpy().astype(np.uint8))

    for ch in (arm_in, arm_out, grip_in, grip_out, *img_chans.values()):
        if ch is not None:
            ch.close()


if __name__ == "__main__":
    main()
    simulation_app.close()
