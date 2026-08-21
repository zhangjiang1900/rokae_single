# Isaac Sim as a drop-in for the real arm — design & plan

Goal: run rokae_single **without the C++ arm node**, with every other node unchanged, and do
VR teleop / RL / data-recording / VLA **against the Isaac Sim arm**. Decision (locked):
**do NOT modify the C++ arm driver** — provide its ROS surface from a separate sim node.

## How the real arm node is replaced — two channels, two pieces

The real arm node does two separable things. We split them:

1. **Motion (shared memory)** — already done by `rokae_isaaclab_bridge.py`:
   reads `shmArmIn` (7 joint targets, rad) → drives the Isaac articulation → writes sim feedback
   to `shmArmOut`; gripper passthrough. This is byte-compatible with the real driver (`sim_shm.py`
   = same ftok "/home", marks 2192/2193/2196/2197, triple-buffer).
2. **ROS services + `/arm/get_info` topic** — NEW `sim_arm_services.py` (rclpy, runs in the ROS
   env, NOT Isaac python). Re-creates the EXACT `/arm/*` interface callers expect, as sim no-ops.

```
 writers of shmArmIn ───────────────►  rokae_isaaclab_bridge.py ──► Isaac arm ──► shmArmOut
 (system VR node / RL env / VLA)                                                   │
        │ call /arm/* services                                                     │ read
        ▼                                                                          ▼
   sim_arm_services.py  ── publishes /arm/get_info (from shmArmOut) ──►  RL / monitors
   (switch_servo*/set_joint/clear_error/set_enable/servo_move* = success; set_joint ramps shmArmIn)
 Isaac cameras ──► isaacsim.ros2.bridge ──► /head|/scene .../compressed ──► recording / VLA / RL
```

### Exact `/arm/*` surface to mirror (verified against `rokae_arm_driver_node_ar5.cpp`)
| name | srv type | sim behavior |
|---|---|---|
| `/arm/set_joint` | SetJoints (joints_left in **deg**) | ramp shmArmIn to target (rad), return success |
| `/arm/switch_servo` `/arm/switch_servo_vla` `/arm/switch_servo_rl` | SwitchServo | success (sim is always "servoed") |
| `/arm/set_enable` | SetEnable | success |
| `/arm/clear_error` | ClearError | success |
| `/servo_move_enable` | ServoMoveEnable | error_code 0 |
| `/servo_move` | ServoMove | success |
| `arm/get_info` (publisher, 125 Hz) | ArmInfo | joints_left=shmArmOut, command_joints_left=shmArmIn, online/enable=true, arm_mode=2 |

## VR teleop in sim — VERIFIED: zero new IK code, just the right node set

Earlier worry (VR IK in the arm node) was WRONG. VR IK lives in the **`system` node**
(`src/system/src/plan/remote_plan_rokae.cpp`, a `PlanBaseClass` in qwheel_motion): it reads
`shmArmOut`, runs the analytic IK locally (`rokae_kinematic_solver` `vfa7_*`), velocity-limits with
`ArmVelPlanner lowpass_filter_left_`, and writes `shmArmIn` + `shmGripperIn` directly. The arm node
is NOT in that loop. So **run the existing `system_node_vr` against the sim — no port**.

`system_node_vr` init handshake (verified in `system_node_vr.cpp`) needs three onlines, all satisfied
without the arm node:
- `arm.online`   ← `/arm/get_info.online` (our `sim_arm_services` publishes `online=true`) ✓
- `bridge.online`← `/bridge/get_info.online` (run `bridge_node` as usual; it also feeds VR input) ✓
- `chassis.online` ← hardcoded `true` in `system_node_vr.cpp` (single-arm) ✓
(gripper.online is NOT gated — the init_plan gripper checks are commented out.)

**VR-in-sim node set** (mirror `scripts/launch_all.sh` but swap the arm node):
| run | instead of | why |
|---|---|---|
| `rokae_isaaclab_bridge.py` (Isaac py) + `sim_arm_services.py` (ROS) | `rokae_arm_driver_node_ar5` | sim arm motion + arm ROS surface |
| `bridge_node` | (unchanged) | VR device input → `/bridge/get_info` |
| `system_node_vr` | (unchanged) | VR delta → IK → shmArmIn/GripperIn |
| `/arm/switch_servo` call | (unchanged) | engage; sim_arm_services returns success |
| `effector_node` | SKIP (no modbus HW) | gripper state still flows via bridge passthrough; not init-gated |

## Phases

- **Phase 1 — arm facade (this commit): `sim_arm_services.py`.** Validate with a joint-space writer
  (VLA-style push to shmArmIn) + `ros2 service call /arm/switch_servo_vla` + `ros2 topic echo
  /arm/get_info`. No cameras, no VR yet.
- **Phase 2 — sim cameras. [code DONE; needs a GPU/Isaac run to tune]** Instead of the C++
  `isaacsim.ros2.bridge` (drags ROS into Isaac-python → warp/rclpy segfault), images cross the
  boundary via SHM, mirroring the arm: `rokae_isaaclab_bridge.py --cameras --enable_cameras` renders
  head/left/right and `ImageChannel.write_rgb`s raw RGB to shm (marks 2201/2202/2203); the ROS-side
  `sim_camera_publisher.py` reads + republishes `CompressedImage` on
  `/head|/left|/right/color/image_raw/compressed` (640×480, BGR jpeg — byte-compatible with the real
  `rs_camera_node`, so recording/VLA/RL consume sim images UNCHANGED). VERIFIED offline: ImageChannel
  round-trip (pixels + seq) and all-file syntax. UNVERIFIED (needs GPU): camera prim poses/`rot`,
  making `head` wrist-mounted (eye-in-hand) instead of world-fixed, and the exact
  `Camera.data.output["rgb"]` tensor shape. Unblocks recording + VLA + RL obs.
- **Phase 3 — VLA, then RL in sim.** VLA: server + `execute_openpi_rokae.py` against sim shm+cameras.
  RL `rokae_env`: switch_servo via sim_arm_services, servo-ramp home (bridge follows), image reward.
  `pose_left` for the heuristic reward needs FK — provide EE pose from the bridge (sim knows the TCP
  link pose) into get_info, or rely on the image classifier reward.
- **VR in sim — last**, per the catch above.

## Open items to verify (don't assume)
1. VR IK location (arm node vs prebuilt `system` node) — decides VR approach.
2. `/arm/get_info.pose_left` FK source for RL reward.
3. sampler/recording non-camera deps (DriverPVTMsg pvt topic, EndPosMsg end_pos, `/system_vr/get_info`).
4. shm creation order: start the Isaac bridge FIRST (it creates segments); `sim_arm_services` attaches.
