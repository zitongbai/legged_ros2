#!/usr/bin/env bash
# Run from a sourced G1 Livox terminal. Never start drivers or controllers here.
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
ws=$(cd "$root/../.." && pwd)
run="$ws/work_dirs/open_loop/g1/$(date +%Y%m%d_%H%M%S)"
topics=(
  /livox/lidar /livox/imu /imu_state_broadcaster/imu /secondary_imu /imu_in_torso/data
  /joint_states /Odometry /cloud_registered_body /fast_lio/state /fast_lio/imu_odometry
  /odom /anchor_pose /anchor_pose_propagated /height_scan /legged_elevation/valid_ratio
  /tf /tf_static /robot_description
)
if [[ "${1:-}" == --topics ]]; then
  printf '%s\n' "${topics[@]}"
  exit 0
fi
if (( $# )); then echo "Usage: $0 [--topics]" >&2; exit 2; fi
share=$(ros2 pkg prefix --share g1_description)
ros2 interface show fast_lio/msg/LioState >/dev/null
mkdir -p "$(dirname "$run")"
mkdir "$run"
mkdir "$run/config"
cp -rL "$share/config/"{sensors,calibration,perception} "$run/config/"
git -C "$root" rev-parse HEAD >"$run/legged_ros2.rev"
git -C "$root" status --short >"$run/legged_ros2.status"
git -C "$root/third_party/FAST_LIO" rev-parse HEAD >"$run/fast_lio.rev"
printf '%s\n' "${topics[@]}" >"$run/topics.txt"
cat >"$run/qos.yaml" <<'YAML'
/tf_static: &latched
  reliability: reliable
  durability: transient_local
  history: keep_last
  depth: 100
/robot_description: *latched
YAML
echo "Recording G1 Livox to $run/bag (Ctrl+C to finish)"
exec ros2 bag record -s sqlite3 -o "$run/bag" --qos-profile-overrides-path "$run/qos.yaml" "${topics[@]}"
