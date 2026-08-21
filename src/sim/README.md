# src/sim — Isaac Lab simulation bridge for Rokae AR5

Run the Rokae AR5 (left) arm in **Isaac Lab** and let it stand in for the real robot, talking to
rokae_single through the **same shared memory** (shmArmIn/Out, shmGripperIn/Out). Any rokae_single
code that only uses shm drives the SIM with zero changes — just don't run the real arm driver.

**Fully isolated**: everything here is new and touches nothing else. Gripper is not simulated
(AR5 URDF is arm-only); shmGripperIn is passed through to shmGripperOut.

## How it works
```
rokae_single (RokaeEnv / monitor_arm_shm / teleop writer)  ──shmArmIn──▶  bridge ──▶ Isaac Lab arm
                                                           ◀─shmArmOut──  bridge ◀──  sim joint_pos
```
The bridge CREATES the shm segments (in sim there is no C++ driver to create them), starts the arm
at HOME, and every physics step: read shmArmIn → joint position targets → step → shmArmOut.

## Run
1. **Bridge** (Isaac Lab python; needs GPU):
   ```bash
   cd /home/zj/IsaacLab
   ./isaaclab.sh -p /home/zj/rokae_single/src/sim/rokae_isaaclab_bridge.py
   # add --headless for no window;  --stiffness/--damping to tune tracking
   ```
   Wait for `[bridge] shm created ... Driving sim from shmArmIn now.`

2. **Minimal test** (any python + numpy; another terminal):
   ```bash
   python /home/zj/rokae_single/src/sim/shm_test_writer.py
   ```
   The sim arm's joint_1 should swing; shmArmOut tracks the command.

3. **Read-only command test** (Isaac reads shmArmIn, writes no shared memory):
   ```bash
   cd /home/zj/IsaacLab
   ./isaaclab.sh -p /home/zj/rokae_single/src/sim/rokae_isaaclab_bridge.py -test_traj
   ```
   In this mode the bridge attaches to the existing `shmArmIn` created by the real arm driver and
   drives the Isaac arm from the same joint commands. It does not create or write `shmArmOut`,
   `shmGripperIn`, or `shmGripperOut`, so the real arm keeps ownership of feedback. The default
   read/physics rate is 125 Hz (8 ms); override with `--test-traj-hz`.

4. Or read with the existing tool: `python src/tools/monitor_arm_shm.py` (reads shmArmOut).

## Notes / likely iteration points
- **Mesh resolution**: the URDF uses `package://AR5-..._description/meshes/*.stl`. If conversion can't
  find meshes, point the importer at the package or pre-convert the URDF once.
- **Joint mapping** is by name (`AR5-5_07L-W4C4A2_joint_1..7`); the bridge prints the sim joint order.
- **PD tuning**: `--stiffness/--damping` (default 600/60). Too soft → lags the commands; too stiff → jitter.
- **Not yet wired for the full RokaeEnv**: RokaeEnv also needs `/arm/switch_servo_rl`, `/head`,`/scene`
  cameras and `/arm/get_info` (ROS). This bridge is the shm motion layer only; a ROS shim (dummy
  switch_servo + sim cameras + get_info) is a follow-up to run RokaeEnv end-to-end in sim.
