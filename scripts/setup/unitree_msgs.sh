#!/usr/bin/env bash
set -eo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
ws="$(cd "$root/../.." && pwd)"
tp="$root/third_party"

mkdir -p "$tp"
touch "$tp/COLCON_IGNORE"

if [[ ! -d "$tp/unitree_ros2/cyclonedds_ws/src/unitree" ]]; then
  python3 -c '
import sys, yaml
with open(sys.argv[1]) as f:
    data = yaml.safe_load(f)
repo = data["repositories"]["unitree_ros2"]
yaml.safe_dump({"repositories": {"unitree_ros2": repo}}, sys.stdout)
' "$root/deps.repos" | vcs import --skip-existing "$tp"
fi

cd "$ws"
source /opt/ros/humble/setup.bash
if [[ -n "${UNITREE_SETUP:-}" ]]; then
  source "$UNITREE_SETUP"
fi
colcon build --symlink-install \
  --base-paths "$tp/unitree_ros2/cyclonedds_ws/src/unitree" \
  --packages-select unitree_api unitree_go unitree_hg \
  "$@"
