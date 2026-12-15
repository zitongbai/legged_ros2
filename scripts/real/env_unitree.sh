#!/usr/bin/env bash
# Source in each real-robot terminal. Optional first argument: wired interface.
if [[ -n "${ZSH_VERSION:-}" && "$ZSH_EVAL_CONTEXT" == *:file ]]; then
  _unitree_shell=zsh
  _unitree_file="${(%):-%x}"
elif [[ -n "${BASH_VERSION:-}" && "${BASH_SOURCE[0]}" != "$0" ]]; then
  _unitree_shell=bash
  _unitree_file="${BASH_SOURCE[0]}"
else
  echo "Use: source scripts/real/env_unitree.sh [interface] in Bash or Zsh" >&2
  exit 2
fi

_unitree_iface="${1:-enp8s0}"
_unitree_setup="$(builtin cd "$(dirname "$_unitree_file")/../../../.." >/dev/null && pwd)/install/local_setup.$_unitree_shell"
unset _unitree_file
if [[ ! -d "/sys/class/net/$_unitree_iface" ]]; then
  echo "Unknown interface: $_unitree_iface. Pass the robot network interface to source." >&2
  unset _unitree_iface _unitree_setup _unitree_shell
  return 1
fi
if [[ ! -f "$_unitree_setup" ]]; then
  echo "Missing $_unitree_setup. Build the ROS 2 workspace first." >&2
  unset _unitree_iface _unitree_setup _unitree_shell
  return 1
fi

source "/opt/ros/humble/setup.$_unitree_shell" || return 1
source "$_unitree_setup" || return 1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$_unitree_iface\" priority=\"default\" multicast=\"default\" /></Interfaces></General></Domain></CycloneDDS>"
unset _unitree_iface _unitree_setup _unitree_shell
