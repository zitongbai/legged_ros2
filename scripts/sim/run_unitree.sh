#!/usr/bin/env bash
set -euo pipefail

base="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/third_party"
build="$base/unitree_mujoco/simulate/build"
robot="${1:-g1}"
usage="Usage: $0 [g1|go2] [scene.xml] [--elastic-band] [extra args...]"
case "$robot" in
  g1) scene=scene_29dof.xml ;;
  go2) scene=scene.xml ;;
  -h|--help) echo "$usage"; exit 0 ;;
  *) echo "$usage" >&2; exit 2 ;;
esac
if (( $# )); then shift; fi
if (( $# )) && [[ "$1" != -* ]]; then scene="$1"; shift; fi
if [[ ! -x "$build/unitree_mujoco" ]]; then
  echo "Run scripts/setup/unitree_sim.sh first." >&2
  exit 1
fi

export LD_LIBRARY_PATH="$base/mujoco-3.3.6/lib:$base/unitree_sdk2/install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cd "$build"
if [[ "${1:-}" == --elastic-band ]]; then
  shift
  # Upstream locates config.yaml relative to /proc/self/exe. A hard link
  # gives this launch its own config without changing the checkout.
  mkdir -p elastic-band/bin
  if [[ ! unitree_mujoco -ef elastic-band/bin/unitree_mujoco ]]; then
    ln -fT unitree_mujoco elastic-band/bin/unitree_mujoco
  fi
  sed 's/^enable_elastic_band:.*/enable_elastic_band: 1/' ../config.yaml > elastic-band/config.yaml
  if [[ "$scene" != /* ]]; then scene="$base/unitree_mujoco/unitree_robots/$robot/$scene"; fi
  exec ./elastic-band/bin/unitree_mujoco -r "$robot" -s "$scene" "$@"
fi
exec ./unitree_mujoco -r "$robot" -s "$scene" "$@"
