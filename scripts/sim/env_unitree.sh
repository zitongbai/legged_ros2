#!/usr/bin/env bash
# Source in each ROS 2 terminal, separate from the simulator process.
if [[ -n "${ZSH_VERSION:-}" && "$ZSH_EVAL_CONTEXT" == *:file ]]; then
  _unitree_shell=zsh
  _unitree_file="${(%):-%x}"
elif [[ -n "${BASH_VERSION:-}" && "${BASH_SOURCE[0]}" != "$0" ]]; then
  _unitree_shell=bash
  _unitree_file="${BASH_SOURCE[0]}"
else
  echo "Use: source scripts/sim/env_unitree.sh in Bash or Zsh" >&2
  exit 2
fi

_unitree_setup="$(builtin cd "$(dirname "$_unitree_file")/../../../.." >/dev/null && pwd)/install/setup.$_unitree_shell"
unset _unitree_file
if [[ ! -f "$_unitree_setup" ]]; then
  echo "Missing $_unitree_setup. Build the ROS 2 workspace first." >&2
  unset _unitree_setup _unitree_shell
  return 1
fi
source "/opt/ros/humble/setup.$_unitree_shell" || return 1
source "$_unitree_setup" || return 1
unset _unitree_setup _unitree_shell
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-1}"
# Allow concurrent controller spawners and CLI clients on unicast-only loopback.
export CYCLONEDDS_URI='<CycloneDDS><Domain>
  <General><Interfaces><NetworkInterface name="lo" priority="default" multicast="default" /></Interfaces></General>
  <Discovery><MaxAutoParticipantIndex>32</MaxAutoParticipantIndex></Discovery>
</Domain></CycloneDDS>'
