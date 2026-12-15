#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
ws=$(cd "$root/../.." && pwd)
tp=$root/third_party
prefix=$ws/install/livox_sdk
cd "$ws"
mkdir -p "$tp"
touch "$tp/COLCON_IGNORE"
python3 - "$root/deps.repos" <<'PYTHON' | vcs import --skip-existing "$tp"
import sys, yaml
with open(sys.argv[1]) as f:
    repos = yaml.safe_load(f)['repositories']
names = ('Livox-SDK2', 'livox_ros_driver2', 'FAST_LIO')
yaml.safe_dump({'repositories': {name: repos[name] for name in names}}, sys.stdout)
PYTHON
git -C "$tp/FAST_LIO" submodule update --init --recursive

export MAKEFLAGS="-j${JOBS:-4}"
# Keep the SDK's bundled logger isolated from ROS 2's system spdlog.
cmake -S "$tp/Livox-SDK2" -B build/livox-sdk -DCMAKE_INSTALL_PREFIX="$prefix" \
  -DCMAKE_SHARED_LINKER_FLAGS="-Wl,--version-script=$root/scripts/setup/livox_sdk.map"
cmake --build build/livox-sdk --target install --parallel "${JOBS:-4}"

build_ros() {
  source /opt/ros/humble/setup.bash
  if [[ -n "${UNITREE_SETUP:-}" && -f "$UNITREE_SETUP" ]]; then
    source "$UNITREE_SETUP"
  elif [[ -f "$ws/install/setup.bash" ]]; then
    source "$ws/install/setup.bash"
  elif [[ -f "$HOME/repos/unitree_ros2/cyclonedds_ws/install/setup.bash" ]]; then
    source "$HOME/repos/unitree_ros2/cyclonedds_ws/install/setup.bash"
  fi
  colcon build --symlink-install "$@"
}
driver=$tp/livox_ros_driver2
cp "$driver/package_ROS2.xml" "$driver/package.xml"
build_ros --paths "$driver" --packages-select livox_ros_driver2 \
  --cmake-args -DROS_EDITION=ROS2 -DHUMBLE_ROS=humble \
  -DLIVOX_LIDAR_SDK_LIBRARY="$prefix/lib/liblivox_lidar_sdk_shared.so" \
  -DLIVOX_LIDAR_SDK_INCLUDE_DIR="$prefix/include" -DCMAKE_INSTALL_RPATH="$prefix/lib"
# Prefer this workspace's driver even when the underlay includes another Livox build.
build_ros --paths "$tp/FAST_LIO" --packages-select fast_lio \
  --cmake-args -Dlivox_ros_driver2_DIR="$ws/install/livox_ros_driver2/share/livox_ros_driver2/cmake"
build_ros --packages-up-to legged_mapping legged_elevation
