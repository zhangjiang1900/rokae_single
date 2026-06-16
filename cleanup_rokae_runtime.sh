#!/usr/bin/env bash

set -euo pipefail

FTOK_PATH="/home"
ARM_IN_MARK=2179
ARM_OUT_MARK=2180

PROCESS_PATTERNS=(
  "rokae_arm_driver_node_ar5"
  "system_node_vr"
  "monitor_arm_shm.py"
  "monitor_vr_teleop.py"
  "arm_shm_two_joint_writer"
  "rokae_servoj_smoke"
)

echo "[cleanup] stopping residual processes"
for pattern in "${PROCESS_PATTERNS[@]}"; do
  if pgrep -af "$pattern" >/dev/null 2>&1; then
    echo "[cleanup] pkill -f $pattern"
    pkill -f "$pattern" || true
  fi
done

sleep 1

echo "[cleanup] remaining matching processes"
ps -ef | grep -E 'rokae_arm_driver_node_ar5|system_node_vr|bridge_node|monitor_arm_shm.py|monitor_vr_teleop.py|arm_shm_two_joint_writer|rokae_servoj_smoke' | grep -v grep || true

py_ftok_key() {
  python3 - "$1" <<'PY'
import ctypes
import sys

ftok_path = b"/home"
proj_id = int(sys.argv[1])
libc = ctypes.CDLL("libc.so.6", use_errno=True)
libc.ftok.argtypes = [ctypes.c_char_p, ctypes.c_int]
libc.ftok.restype = ctypes.c_int
key = libc.ftok(ftok_path, proj_id)
if key == -1:
    err = ctypes.get_errno()
    raise OSError(err, f"ftok failed for proj_id={proj_id}")
print(key)
PY
}

remove_shm_by_mark() {
  local mark="$1"
  local label="$2"
  local key_dec
  local key_hex
  local shmid

  key_dec="$(py_ftok_key "$mark")"
  key_hex="$(printf '0x%08x' "$(( key_dec & 0xffffffff ))")"
  shmid="$(ipcs -m | awk -v key="$key_hex" '$1 == key {print $2}')"

  if [[ -n "${shmid:-}" ]]; then
    echo "[cleanup] removing $label shm: mark=$mark key=$key_hex shmid=$shmid"
    ipcrm -m "$shmid"
  else
    echo "[cleanup] $label shm not found: mark=$mark key=$key_hex"
  fi
}

echo "[cleanup] removing arm shared memory"
remove_shm_by_mark "$ARM_IN_MARK" "shmArmIn"
remove_shm_by_mark "$ARM_OUT_MARK" "shmArmOut"

echo "[cleanup] final arm shm check"
ipcs -m | awk 'NR==1 || NR==2 || $1=="0x83040001" || $1=="0x84040001"'

echo "[cleanup] done"
