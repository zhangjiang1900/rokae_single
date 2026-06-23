#!/bin/bash
# Bring up the ROS-side nodes for running rokae_single on the Isaac Sim arm (VR teleop), WITHOUT the
# C++ arm node. Mirrors scripts/launch_all.sh but swaps the arm driver for the sim stand-ins.
#
# Two pieces run OUTSIDE this script (different env / long-running):
#   1. Isaac bridge — in its own terminal, Isaac python, NO ROS on PYTHONPATH:
#        cd /home/zj/IsaacLab && env -u PYTHONPATH -u ROS_DISTRO PYTHONUNBUFFERED=1 \
#          ./isaaclab.sh -p /home/zj/rokae_single/src/sim/rokae_isaaclab_bridge.py --headless
#      It CREATES the shm segments, so start it FIRST.
#   2. The VR device feeding bridge_node (as usual).
#
# This script (run in the ROS env) starts: sim_arm_services + bridge_node, then tells you the two
# manual steps (switch_servo, system_node_vr) — same order as launch_all.sh. Do NOT run the arm node.
# NOTE: no `set -u` — ROS's /opt/ros/humble/setup.bash references unbound vars
# (AMENT_TRACE_SETUP_FILES) and aborts under nounset.
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"

echo "[sim-stack] cleaning stale nodes (incl. the real arm node — must NOT run in sim) ..."
for p in \
  "install/rokae_arm/lib/rokae_arm/rokae_arm_driver_node_ar5" \
  "sim/sim_arm_services.py" \
  "install/system/lib/system/system_node_vr" \
  "install/bridge/lib/bridge/bridge_node" ; do
  pkill -9 -f "$p" 2>/dev/null || true
done
sleep 1

source "$ROOT/scripts/ros_setup.sh"

# bridge_node defaults to ~/rokae/src/config/... (the OTHER repo copy) when WHEEL_CONFIG_HOME is
# unset. Point it at THIS repo so it loads rokae_single's bridge_config/vr_udp.json (VR broadcast IP).
export WHEEL_CONFIG_HOME="$ROOT/src"
echo "[sim-stack] WHEEL_CONFIG_HOME=$WHEEL_CONFIG_HOME (bridge_node loads $ROOT/src/config/bridge_config/vr_udp.json)"

# shm must already exist (Isaac bridge creates it). sim_arm_services waits/retries on attach.
echo "[sim-stack] starting sim_arm_services (/arm/* services + /arm/get_info) ..."
python3 "$ROOT/src/sim/sim_arm_services.py" &
SIM_SVC_PID=$!

echo "[sim-stack] starting bridge_node (VR input -> /bridge/get_info) ..."
ros2 run bridge bridge_node &
BRIDGE_PID=$!

cat <<EOF

[sim-stack] up. PIDs: sim_arm_services=$SIM_SVC_PID bridge_node=$BRIDGE_PID
Make sure the Isaac bridge is already running (it creates the shm).

Manual steps (same order as launch_all.sh), in another ROS terminal:
  1) engage servo:   ros2 service call /arm/switch_servo arm_common/srv/SwitchServo "{servo_mode: true}"
  2) start VR plan:  ros2 run system system_node_vr
Then teleop with the VR device. effector_node is intentionally skipped (no modbus HW in sim;
gripper state still flows shmGripperIn -> bridge passthrough -> shmGripperOut).

Ctrl-C here to stop sim_arm_services + bridge_node.
EOF

cleanup() {
  echo ""
  echo "[sim-stack] stopping sim_arm_services + bridge_node ..."
  # ros2 run forks the node, so kill the wrappers' CHILD trees too, then the wrappers.
  pkill -9 -P "$BRIDGE_PID"  2>/dev/null
  pkill -9 -P "$SIM_SVC_PID" 2>/dev/null
  kill -9 "$SIM_SVC_PID" "$BRIDGE_PID" 2>/dev/null
  # backstop pattern-kill (brackets avoid pkill matching THIS script's own cmdline).
  pkill -9 -f 'sim_arm[_]services\.py'  2>/dev/null
  pkill -9 -f 'lib/bridge/bridge[_]node' 2>/dev/null
  exit 0
}
trap cleanup INT TERM
wait
