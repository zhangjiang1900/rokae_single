# Task Ledger: ROS camera FPS isolation

## 0. Current Objective
Restore stable delivery of the three 30 Hz compressed camera topics during
HIL-SERL runs without changing robot motion or camera image semantics.

## 1. Success Criteria
- [ ] User-visible behavior: head/left/right topics remain at approximately
  30 Hz with Actor, Learner, sampler, and record preview running.
- [ ] Verification: no repeated 0.3--2.0 second topic gaps.
- [ ] Verification: UDP receive-buffer errors are no longer increasing at
  roughly 1900/s.
- [x] Must not change: robot control affinity, ServoL behavior, action contract,
  image size, JPEG quality, exposure, or camera hardware settings during
  diagnosis.

## 2. Scope
### In scope
- CPU/process/GPU/USB/DDS read-only diagnostics.
- ROS domain/interface isolation and socket-buffer recommendations.

### Out of scope
- Stopping active robot processes without operator coordination.
- Changing camera resolution, exposure, frame rate, or RL policy behavior.

## 3. Plan
### Phase 1: Discovery
- [x] Measure process CPU/thread/GPU use.
- [x] Measure three topic delivery rates.
- [x] Inspect USB topology, DDS participants, UDP counters, and socket queues.

### Phase 2: Isolation
- [x] Add one sourceable environment entry point for a private ROS domain and
  localhost-only discovery, shared by robot/camera and HIL-SERL terminals.
- [x] Restart the complete local ROS graph under one private domain and
  localhost-only discovery after the operator safely stops motion.
- [ ] If needed, enlarge default UDP socket buffers before restarting nodes.

### Phase 3: Verification
- [ ] Confirm only intended local nodes are visible.
- [ ] Re-measure all three camera topics and UDP errors.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-23 | Do not start with CPU pinning. | The 32-CPU system averaged 91.6% idle; only one P-core was intermittently busy. Learner/Actor later exited while camera delivery remained about 12--14 Hz. | Treating GPU0=100% or large thread counts as proof of camera CPU starvation. |
| 2026-07-23 | Isolate DDS traffic before changing camera code. | A remote `/ros_bridge` subscribes to all three camera topics, 31 unrelated ROS nodes are visible, Fast DDS advertises across five non-loopback interfaces, and UDP receive-buffer errors rise by about 1952/s. | Reducing camera resolution/JPEG quality or changing RealSense frame acquisition first. |
| 2026-07-23 | Use a sourceable, overridable transport environment rather than rewriting node commands. | Every ROS process must share the setting, while VR raw UDP and Agentlace must remain unchanged. | Hard-coding DDS settings into each individual launch command. |

## 5. Important Context
- Relevant files: `src/sampler_py/app/camera_publisher.py`, `record.py`,
  `src/reinforcement_learning/hil-serl/serl_robot_infra/rokae_env/rokae_env.py`.
- All three RealSense devices are USB 3 at 5000M on Bus 02; no new kernel USB
  reset/error message was found during the sample.
- Camera publishers use BEST_EFFORT depth 2 and one process per camera.
- Current processes use default `ROS_DOMAIN_ID=0`, `ROS_LOCALHOST_ONLY=0`, and
  allow CPUs 0--31.
- Network interfaces include Ethernet, Wi-Fi, TUN, Tailscale, and another tunnel.
- Fast DDS user sockets use the small 212,992-byte default receive/send buffer;
  camera participant sockets already show tens of thousands of dropped datagrams.
- `/ros_bridge` is not a local process but subscribes to head/left/right images.
- Known risk: changing ROS domain/locality requires a coordinated restart of all
  nodes that must communicate; inconsistent environments split the ROS graph.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Read-only resource diagnosis; no runtime settings changed. | None. | 32 CPUs, average 91.6% idle; Learner 136% CPU/GPU0 100%, Actor 16% CPU/GPU1 idle. |
| 2 | Directly sampled compressed topic delivery. | None. | Three-topic sample fell to about 20--22 Hz with gaps up to 0.62 s; later head-only sample was about 12--14 Hz with Actor/Learner absent. |
| 3 | Inspected transport and graph. | None. | About 1952 UDP errors/s; camera DDS sockets show 68k--75k drops; remote `/ros_bridge` subscribes to all three topics; 31 unrelated nodes visible. |
| 4 | Added the shared private-domain environment and wired it into the canonical robot and HIL-SERL environment setup. | `scripts/ros_local_domain.sh`, `scripts/ros_setup.sh`, `src/reinforcement_learning/hil-serl/env_hilserl.sh`, bottle `run_actor.sh`. | Bash syntax passed; clean, stale-Domain-0, and explicit override tests passed; robot and HIL-SERL setup subprocesses both produced Domain 37/local-only 1. |
| 5 | Operator restarted with the private domain and reported the camera issue resolved. Diagnosed the subsequent Actor refusal read-only. | No runtime code changes. | Actor received `ctrl_mode=4`; source maps default/joint to 4 and `remote_plan_type:=hil` to required mode 6. Current Domain 37 graph did not contain `/system_node_vr`, so System must be restarted correctly before Actor. |

## 7. Validation Commands
```bash
mpstat -P ALL 1 5
sar -n UDP,ETCP 1 10
lsusb -t
ros2 topic info -v /head/color/image_raw/compressed
ros2 topic hz --window 100 /head/color/image_raw/compressed
bash -n scripts/ros_local_domain.sh scripts/ros_setup.sh
```

## 8. Open Questions / Blockers
- [ ] Confirm the project does not intentionally require ROS 2 communication
  with another host; hardware SDK/VR network traffic is separate from ROS DDS.
- [ ] Coordinate a safe full local ROS restart before applying domain/locality
  isolation.

## 9. Next Step
Start `system_node_vr` in Domain 37 with
`--ros-args -p remote_plan_type:=hil`, verify its parameter and published
`ctrl_mode=6`, then start Learner and Actor. Quantitative camera Hz and UDP
counter verification remains desirable but is no longer blocking RL startup.
