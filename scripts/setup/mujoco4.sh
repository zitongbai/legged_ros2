#!/usr/bin/env bash
set -euo pipefail
base="$(cd "$(dirname "$0")/../../third_party" && pwd)"
version="${MUJOCO_VERSION:-4.1.0}"
[[ "$version" =~ ^4\.[0-9]+\.[0-9]+$ ]] || { echo 'Expected MUJOCO_VERSION=4.x.y' >&2; exit 2; }
arch="$(uname -m)"
case "$arch" in
  x86_64) machine=62 ;;
  aarch64) machine=183 ;;
  *) echo "Unsupported architecture: $arch" >&2; exit 1 ;;
esac
target="$base/mujoco-$version"
name="mujoco-$version-linux-$arch.tar.gz"
url="https://github.com/google-deepmind/mujoco/releases/download/$version/$name"
archive=''
case "$#:${1:-}" in
  0:) ;;
  2:--tarball) archive="$2"; [[ -f "$archive" ]] || { echo "Missing $archive" >&2; exit 1; } ;;
  1:--help) echo "Usage: $0 [--tarball PATH]"; exit ;;
  *) echo "Usage: $0 [--tarball PATH]" >&2; exit 2 ;;
esac
valid_runtime() {
  [[ -f "$1/include/mujoco/mujoco.h" && -f "$1/lib/libmujoco.so.$version" &&
     "$1/lib/libmujoco.so" -ef "$1/lib/libmujoco.so.$version" &&
     "$(od -An -tx1 -N4 "$1/lib/libmujoco.so" | tr -d ' ')" == 7f454c46 &&
     "$(od -An -tu2 -j18 -N2 "$1/lib/libmujoco.so" | tr -d ' ')" == "$machine" ]]
}
if [[ -e "$target" ]]; then
  valid_runtime "$target" || { echo "Invalid installation at $target" >&2; exit 1; }
  echo "Already installed: $target"
  exit 0
fi
stage="$(mktemp -d "$base/.mujoco4.XXXXXXXX")"
trap 'rm -rf "$stage"' EXIT
if [[ -z "$archive" ]]; then
  for dir in "$base" "$HOME" "$HOME/下载" "$HOME/Downloads" "$PWD"; do
    if [[ -f "$dir/$name" ]]; then archive="$dir/$name"; break; fi
  done
fi
if [[ -z "$archive" ]]; then
  archive="$stage/$name"
  curl -fsSL --retry 3 "$url" -o "$archive"
fi
if [[ "$version:$arch" == 4.1.0:x86_64 ]]; then
  hash=37ccefc17bbd880239337c1a51622140b19287769130acb619ceccf921eae8a7
elif [[ "$version:$arch" == 4.1.0:aarch64 ]]; then
  hash=622b605b48805efc24ddc536d5e4bddcd555840290823f96e0ae5070c213b2af
elif [[ -f "$archive.sha256" ]]; then
  hash="$(awk 'NR==1 {print $1}' "$archive.sha256")"
else
  hash="$(curl -fsSL --retry 3 "$url.sha256" | awk 'NR==1 {print $1}')"
fi
[[ "$hash" =~ ^[0-9a-f]{64}$ ]]
printf '%s  %s\n' "$hash" "$archive" | sha256sum -c -
tar --no-same-owner -xzf "$archive" -C "$stage" "mujoco-$version/"
valid_runtime "$stage/mujoco-$version" || { echo "Invalid MuJoCo runtime" >&2; exit 1; }
mv -T "$stage/mujoco-$version" "$target"
echo "Installed $target"
