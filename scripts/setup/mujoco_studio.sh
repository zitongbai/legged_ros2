#!/usr/bin/env bash
# Build the optional native frontend separately from the ROS workspace.
set -euo pipefail
repo="$(cd "$(dirname "$0")/../.." && pwd)"
version=4.1.0
[[ "${MUJOCO_VERSION:-$version}" == "$version" ]] || {
  echo "The C++ Studio frontend targets MuJoCo $version" >&2
  exit 2
}
prefix="$repo/third_party/legged-studio-$version"
src="$prefix/mujoco-$version"
mkdir -p "$prefix"
if [[ ! -f "$src/CMakeLists.txt" ]]; then
  archive="$prefix/mujoco.tgz"
  curl -fsSL --retry 3 "https://codeload.github.com/google-deepmind/mujoco/tar.gz/refs/tags/$version" -o "$archive"
  echo "9d99e3066fa5901b6cdaf98efd768779b1f6fff18d2f4765ee30f8e2f374b59e  $archive" | sha256sum -c -
  tar -xzf "$archive" -C "$prefix"
fi

# Prefer a local CMake installation when the host distribution ships an older version.
export PATH="$prefix/cmake/bin:$PATH"
export CXXFLAGS="${CXXFLAGS:-} -Wno-error=deprecated-declarations"
cmake -S "$src" -B "$prefix/build" -G Ninja \
  -DCMAKE_PROJECT_mujoco_INCLUDE="$repo/sim/legged_mujoco_studio/studio.cmake" \
  -DMUJOCO_BUILD_STUDIO=ON -DMUJOCO_USE_FILAMENT=ON -DUSE_STATIC_LIBCXX=OFF \
  -DMUJOCO_BUILD_TESTS=OFF -DMUJOCO_TEST_PYTHON_UTIL=OFF \
  -DMUJOCO_BUILD_EXAMPLES=OFF -DMUJOCO_BUILD_SIMULATE=OFF -DBUILD_SHARED_LIBS=ON \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INTERPROCEDURAL_OPTIMIZATION=OFF \
  -DCMAKE_CXX_FLAGS_RELEASE="-O1 -DNDEBUG" -DCMAKE_C_FLAGS_RELEASE="-O2 -DNDEBUG" "$@"
cmake --build "$prefix/build" --target legged_mujoco_studio -j "${JOBS:-6}"
cmake --install "$prefix/build" --prefix "$prefix" --component legged_studio
