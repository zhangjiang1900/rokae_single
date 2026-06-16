#!/usr/bin/env bash
set -eo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="${ROOT_DIR}/arm"
BUILD_DIR="${PROJECT_DIR}/build"
BINARY="${BUILD_DIR}/rokae_arm_driver_node_ar5"

MODE="${1:-demo}"

SAFE_POINT_A='[1.1984224905356572e-06, 0.52361854956939269, 0.0, 1.0472093756318377, 8.9881686790174287e-07, 1.5708220928784431, 4.4940843395087144e-06]'
SAFE_POINT_B='[0.10617136433502926, 0.55044104254131654, 0.0, 0.84072621388700408, 7.4901405658478573e-06, 1.7504871958145678, 0.10617573857711973]'
# RIGHT_ZERO='[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]'
TOPIC_NAME="/arm/get_info"

POINT_A=""
POINT_B=""
RIGHT_ZERO='[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]'


source_ros() {
  if [[ -n "${ROS_DISTRO:-}" && -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
    # shellcheck disable=SC1090
    source "/opt/ros/${ROS_DISTRO}/setup.bash"
  elif [[ -f "/opt/ros/humble/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "/opt/ros/humble/setup.bash"
  else
    echo "Cannot find ROS 2 setup.bash" >&2
    exit 1
  fi

  if [[ -f "${ROOT_DIR}/common/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${ROOT_DIR}/common/install/setup.bash"
  else
    echo "Missing ${ROOT_DIR}/common/install/setup.bash" >&2
    echo "Build arm_common first." >&2
    exit 1
  fi
}

wait_for_arm_online() {
  local retries=30

  for ((i=0; i<retries; ++i)); do
    local online
    online="$(ros2 topic echo --once --field online "${TOPIC_NAME}" 2>/dev/null | tr -d '[:space:]')"
    if [[ "${online}" == "true" ]]; then
      return 0
    fi
    sleep 1
  done

  echo "Timed out waiting for ${TOPIC_NAME} online=true" >&2
  return 1
}

build_demo_points() {
  POINT_A="${SAFE_POINT_A}"
  POINT_B="${SAFE_POINT_B}"

  echo "Using SDK POINT_A=${POINT_A}"
  echo "Using SDK POINT_B=${POINT_B}"
}

wait_for_no_error() {
  # 当前 /arm/get_info.error_code_l 来自 queryControllerLog()，
  # 读到的是控制器历史日志，不适合拿来阻塞 demo 发指令。
  return 0
}



build_main() {
  echo "[1/3] Configuring ${PROJECT_DIR}"
  cmake -S "${PROJECT_DIR}" -B "${BUILD_DIR}"

  echo "[2/3] Building arm main"
  cmake --build "${BUILD_DIR}" -j
}

wait_for_service() {
  local service_name="$1"
  local retries=30

  for ((i=0; i<retries; ++i)); do
    if ros2 service list | grep -qx "${service_name}"; then
      return 0
    fi
    sleep 1
  done

  echo "Timed out waiting for service ${service_name}" >&2
  return 1
}

call_set_joint() {
  local joints_left="$1"
  ros2 service call /arm/set_joint arm_common/srv/SetJoints \
    "{key: 1, start: true, joints_left: ${joints_left}, joints_right: ${RIGHT_ZERO}, zone: 0.0}"
}

cleanup() {
  if [[ -n "${NODE_PID:-}" ]] && kill -0 "${NODE_PID}" 2>/dev/null; then
    kill "${NODE_PID}" 2>/dev/null || true
    wait "${NODE_PID}" 2>/dev/null || true
  fi
}

trap cleanup EXIT INT TERM

source_ros
build_main

if [[ ! -x "${BINARY}" ]]; then
  echo "Binary not found: ${BINARY}" >&2
  exit 1
fi

echo "[3/3] Starting ${BINARY}"
"${BINARY}" &
NODE_PID=$!

wait_for_service "/arm/set_joint"
sleep 2

if [[ "${MODE}" == "node-only" ]]; then
  echo "Node is running. You can call /arm/set_joint from another terminal."
  wait "${NODE_PID}"
  exit 0
fi

# echo "Demo mode: robot will alternate between POINT_A and POINT_B"
# while true; do
#   call_set_joint "${POINT_A}"
#   sleep 1
#   call_set_joint "${POINT_B}"
#   sleep 1
# done
wait_for_arm_online
build_demo_points

echo "Demo mode: robot will alternate between two fixed SDK safe points"
while true; do
  call_set_joint "${POINT_A}"
  sleep 1

  call_set_joint "${POINT_B}"
  sleep 1
done

