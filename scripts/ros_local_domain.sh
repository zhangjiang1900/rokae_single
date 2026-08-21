#!/usr/bin/env bash
# Shared ROS 2 transport settings for the local ROKAE stack.
#
# Source this file in every terminal that launches a ROS node. Restricting DDS
# discovery to localhost prevents unrelated machines from subscribing to the
# three high-bandwidth camera topics. VR raw UDP and Agentlace are not ROS DDS
# traffic, so these settings do not change either transport.

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    echo "[ros_local_domain][ERROR] source this file; do not execute it:" >&2
    echo "  source /home/zj/rokae_single/scripts/ros_local_domain.sh" >&2
    exit 2
fi

# Project-specific overrides avoid accidentally inheriting a stale Domain 0
# from an old shell. Set these two ROKAE_* variables consistently in every
# terminal only when a different private domain is deliberately required.
ROS_DOMAIN_ID="${ROKAE_ROS_DOMAIN_ID:-37}"
ROS_LOCALHOST_ONLY="${ROKAE_ROS_LOCALHOST_ONLY:-1}"
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY

if [[ ! "$ROS_DOMAIN_ID" =~ ^[0-9]+$ ]] || (( 10#$ROS_DOMAIN_ID > 232 )); then
    echo "[ros_local_domain][ERROR] ROS_DOMAIN_ID must be an integer in [0, 232]; got '$ROS_DOMAIN_ID'" >&2
    return 2
fi

if [[ "$ROS_LOCALHOST_ONLY" != "0" && "$ROS_LOCALHOST_ONLY" != "1" ]]; then
    echo "[ros_local_domain][ERROR] ROS_LOCALHOST_ONLY must be 0 or 1; got '$ROS_LOCALHOST_ONLY'" >&2
    return 2
fi

echo "[ros_local_domain] ROS_DOMAIN_ID=$ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY"
