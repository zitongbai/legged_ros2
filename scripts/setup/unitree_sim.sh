#!/usr/bin/env bash
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
base="$root/third_party"
version=3.3.6
target="$base/mujoco-$version"
sdk="$base/unitree_sdk2"
sim="$base/unitree_mujoco/simulate"
usage="Usage: $0 [--mujoco-tarball PATH]"
archive=""
case "${1:-}" in
  -h|--help) echo "$usage"; exit 0 ;;
  --mujoco-tarball)
    [[ $# -eq 2 ]] || { echo "$usage" >&2; exit 2; }
    archive="$2"
    [[ -f "$archive" ]] || { echo "Archive not found: $archive" >&2; exit 1; } ;;
  "") ;;
  *) echo "$usage" >&2; exit 2 ;;
esac

arch="$(uname -m)"
case "$arch" in
  x86_64) machine=62 ;;
  aarch64) machine=183 ;;
  *) echo "Unsupported architecture: $arch" >&2; exit 1 ;;
esac
name="mujoco-$version-linux-$arch.tar.gz"
missing=()
for tool in cmake vcs tar pkg-config git sha256sum g++ python3; do
  command -v "$tool" >/dev/null || missing+=("$tool")
done
if (( ${#missing[@]} )) ||
   ! pkg-config --exists glfw3 yaml-cpp spdlog ||
   [[ ! -f /usr/include/boost/program_options.hpp ]] ||
   [[ ! -f "$(g++ -print-file-name=libboost_program_options.so)" ]]; then
  if (( ${#missing[@]} )); then echo "Missing tools: ${missing[*]}" >&2; fi
  echo "sudo apt install libyaml-cpp-dev libspdlog-dev libboost-all-dev libglfw3-dev python3-vcstool cmake pkg-config git build-essential tar coreutils" >&2
  exit 1
fi

valid_mujoco() {
  [[ -f "$1/include/mujoco/mujoco.h" && -f "$1/lib/libmujoco.so" &&
     -f "$1/lib/libmujoco.so.$version" && -f "$1/simulate/simulate.cc" &&
     "$(od -An -tu2 -j18 -N2 "$1/lib/libmujoco.so" | tr -d ' ')" == "$machine" ]]
}

mkdir -p "$base"
if [[ ! -e "$target" ]]; then
  stage="$(mktemp -d "$base/.mujoco.XXXXXXXX")"
  trap 'rm -rf -- "$stage"' EXIT
  if [[ -z "$archive" ]]; then
    for dir in "$base" "$HOME" "$HOME/下载" "$HOME/Downloads" "$PWD"; do
      if [[ -f "$dir/$name" ]]; then archive="$dir/$name"; break; fi
    done
  fi
  if [[ -z "$archive" ]]; then
    archive="$stage/$name"
    url="https://github.com/google-deepmind/mujoco/releases/download/$version/$name"
    if command -v curl >/dev/null; then
      curl -fL --retry 3 -o "$archive" "$url"
    elif command -v wget >/dev/null; then
      wget -O "$archive" "$url"
    else
      echo "Install curl or wget, or supply --mujoco-tarball PATH." >&2
      exit 1
    fi
  fi
  echo "Installing $archive"
  if [[ "$arch" == x86_64 ]]; then
    printf '%s  %s\n' 049204172901afad251070385a6badf46d795ebe47403d093f8469557eeeab5a "$archive" | sha256sum -c -
  else
    echo "No pinned SHA-256 for $arch. Check the archive source before use." >&2
  fi
  tar --no-same-owner -xzf "$archive" -C "$stage" "mujoco-$version/"
  valid_mujoco "$stage/mujoco-$version" || { echo "Invalid MuJoCo archive" >&2; exit 1; }
  mv -T "$stage/mujoco-$version" "$target"
elif ! valid_mujoco "$target"; then
  echo "Incomplete MuJoCo installation at $target. Move it aside before retrying." >&2
  exit 1
fi
touch "$target/COLCON_IGNORE"

manifest="$root/unitree_sim.repos"
if [[ ! -d "$sdk" || ! -d "$base/unitree_mujoco" ]]; then
  vcs import --skip-existing "$base" < "$manifest"
fi
for repo in unitree_sdk2 unitree_mujoco; do
  pin="$(python3 -c 'import sys, yaml; print(yaml.safe_load(sys.stdin)["repositories"][sys.argv[1]]["version"])' "$repo" < "$manifest")"
  if [[ "$(git -C "$base/$repo" rev-parse HEAD)" != "$pin" ]]; then
    echo "Expected $repo at $pin. Check the existing checkout in $base/$repo." >&2
    exit 1
  fi
  touch "$base/$repo/COLCON_IGNORE"
done

jobs="${JOBS:-$(nproc)}"
cmake -S "$sdk" -B "$sdk/build" -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF \
  -DCMAKE_INSTALL_PREFIX="$sdk/install" -DCMAKE_INSTALL_LIBDIR=lib
cmake --build "$sdk/build" --parallel "$jobs"
cmake --install "$sdk/build" --prefix "$sdk/install"

ln -sfnT "../../mujoco-$version" "$sim/mujoco"
cmake -S "$sim" -B "$sim/build" -DCMAKE_BUILD_TYPE=Release \
  -Dunitree_sdk2_DIR="$sdk/install/lib/cmake/unitree_sdk2" \
  -DCMAKE_PREFIX_PATH="$sdk/install" \
  -DCMAKE_BUILD_RPATH="$target/lib;$sdk/install/lib"
cmake --build "$sim/build" --parallel "$jobs"
echo "Ready: $sim/build/unitree_mujoco"
