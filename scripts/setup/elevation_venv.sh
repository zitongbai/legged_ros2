#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
ws=$(cd "$root/../.." && pwd)
venv=$(realpath -m "${LEGGED_ELEVATION_VENV:-$ws/.venv_elevation}")
case "$venv/" in
  "$ws/src/"*) echo "The elevation venv must be outside src/" >&2; exit 1 ;;
esac
pkg=$root/perception/legged_elevation
export PYTHONNOUSERSITE=1
/usr/bin/python3.10 -m venv --system-site-packages --without-pip "$venv"
touch "$venv/COLCON_IGNORE"
# Keep ~/.local user-site packages (e.g. other CuPy builds) out of this venv even without PYTHONNOUSERSITE=1.
echo "import site, sys; u = site.getusersitepackages(); sys.path.remove(u) if u in sys.path else None" \
  > "$venv/lib/python3.10/site-packages/00_no_user_site.pth"
py=$venv/bin/python
# Reuse a clean pinned checkout on repeated setups, including offline builds.
commit=667587dc380cc6c23d694a3f662f50d1d586d27d
core=$ws/build/elevation-core
if [[ ! -d "$core/.git" ]]; then
  git clone https://github.com/leggedrobotics/elevation_mapping_cupy_core.git "$core"
  git -C "$core" checkout --detach "$commit"
fi
if [[ $(git -C "$core" rev-parse HEAD) != "$commit" ]] || ! git -C "$core" diff --quiet HEAD; then
  echo "Expected a clean elevation_mapping_cupy_core at $commit in $core" >&2
  exit 1
fi
if command -v uv >/dev/null; then
  uv pip install --python "$py" "numpy<2" -r "$pkg/requirements.txt" "$core"
else
  "$py" -m pip install "numpy<2" -r "$pkg/requirements.txt" "$core"
fi
nv=$venv/lib/python3.10/site-packages/nvidia
if [[ -d "$nv/cuda_nvrtc" ]]; then
  export CUDA_PATH="$nv/cuda_runtime"
  export LD_LIBRARY_PATH="$nv/cuda_nvrtc/lib:$CUDA_PATH/lib:${LD_LIBRARY_PATH:-}"
fi
"$py" "$pkg/smoke.py"
echo "Verified elevation environment: $venv"
