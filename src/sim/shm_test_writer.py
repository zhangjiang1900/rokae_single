"""
Minimal test of the Isaac Lab bridge — proves rokae_single's shm convention drives the SIM arm.
Run the bridge FIRST (it creates the shm), then this (any python with numpy; no ROS, no IsaacLab):

    python src/sim/shm_test_writer.py

It writes a slow sine on joint_1 (around HOME) into shmArmIn and prints shmArmOut, so you should see
the sim arm's joint_1 swing and shmArmOut track the command.
"""

import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sim_shm import ShmChannel, ArmStruct, MARK_ARM_IN, MARK_ARM_OUT  # noqa: E402

ARM_DOF = 7
HOME_DEG = [0.0, 11.729, 0.0, 47.249, 0.0, 31.022, 0.0]
AMP_DEG = 20.0     # joint_1 swing amplitude
PERIOD_S = 4.0


def main():
    arm_in = ShmChannel(MARK_ARM_IN, ArmStruct, create=False)    # attach to bridge-created shm
    arm_out = ShmChannel(MARK_ARM_OUT, ArmStruct, create=False)
    home = np.radians(HOME_DEG)
    print("writing sine on joint_1 to shmArmIn; reading shmArmOut. Ctrl-C to stop.")
    t0 = time.time()
    try:
        while True:
            t = time.time() - t0
            target = home.copy()
            target[0] += math.radians(AMP_DEG) * math.sin(2 * math.pi * t / PERIOD_S)
            cmd = ArmStruct()
            for i in range(ARM_DOF):
                cmd.left_arm_joints[i] = float(target[i])
            arm_in.set(cmd)

            actual = np.asarray(arm_out.read().left_arm_joints[:ARM_DOF])
            if int(t * 20) % 10 == 0:
                print(f"t={t:5.1f}s  cmd j1={math.degrees(target[0]):6.1f}deg  "
                      f"actual j1={math.degrees(actual[0]):6.1f}deg  "
                      f"|cmd-act|max={np.max(np.abs(target-actual)):.4f}rad")
            time.sleep(0.02)   # 50Hz
    except KeyboardInterrupt:
        pass
    finally:
        arm_in.close(); arm_out.close()


if __name__ == "__main__":
    main()
