#!/usr/bin/env bash
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
base="$root/third_party"
target="$base/onnxruntime"
version="${ONNX_VERSION:-1.22.0}"
case "$(uname -m)" in
  x86_64) arch=x64 ;;
  aarch64) arch=aarch64 ;;
  *) echo "Unsupported architecture: $(uname -m)" >&2; exit 1 ;;
esac
name="onnxruntime-linux-$arch-$version"
case "${1:-}" in
  -h|--help) echo "Usage: $0 [--tarball PATH | PATH]"; exit 0 ;;
  --tarball) shift; [[ $# -eq 1 ]] || exit 2 ;;
esac
[[ $# -le 1 ]] || exit 2
archive="${1:-}"
if [[ $# -eq 1 && ! -f "$archive" ]]; then
  echo "Archive not found: $archive" >&2
  exit 1
fi

valid_runtime() {
  [[ -f "$1/include/onnxruntime_cxx_api.h" && -f "$1/lib/libonnxruntime.so" &&
     -f "$1/VERSION_NUMBER" && "$(cat "$1/VERSION_NUMBER")" == "$version" ]] || return 1
  local machine
  machine="$(od -An -tu2 -j18 -N2 "$1/lib/libonnxruntime.so" | tr -d ' ')"
  [[ "$arch:$machine" == x64:62 || "$arch:$machine" == aarch64:183 ]]
}

mkdir -p "$base"
touch "$base/COLCON_IGNORE"
if [[ -e "$target" ]]; then
  if valid_runtime "$target"; then
    echo "Already installed: $target ($arch $version)"
    exit 0
  fi
  echo "Different or incomplete runtime at $target. Move it aside before installing." >&2
  exit 1
fi
stage="$(mktemp -d "$base/.onnx.XXXXXXXX")"
trap 'rm -rf -- "$stage"' EXIT
if [[ -z "$archive" ]]; then
  for candidate in "$base/$name.tgz" "$HOME/$name.tgz" "$PWD/$name.tgz"; do
    if [[ -f "$candidate" ]]; then archive="$candidate"; break; fi
  done
fi
if [[ -z "$archive" ]]; then
  archive="$stage/$name.tgz"
  url="https://github.com/microsoft/onnxruntime/releases/download/v$version/$name.tgz"
  if command -v curl >/dev/null; then
    curl -fL --retry 3 -o "$archive" "$url"
  else
    wget -O "$archive" "$url"
  fi
fi
echo "Installing $archive"
if [[ "$arch:$version" == x64:1.22.0 ]]; then
  printf '%s  %s\n' 8344d55f93d5bc5021ce342db50f62079daf39aaafb5d311a451846228be49b3 "$archive" | sha256sum -c -
fi
tar --no-same-owner -xzf "$archive" -C "$stage" "$name/"
valid_runtime "$stage/$name" || { echo "Invalid runtime for $arch $version" >&2; exit 1; }
mv -T "$stage/$name" "$target"
echo "Installed $target"
