#!/bin/bash
# Optional local overlay on an existing Ubuntu 24.04 ROS Jazzy desktop.
# Skip this on systems where the packages are already installed normally.
set -eo pipefail
cd "$(dirname "$0")"
root=$PWD
prefix="$root/.deps/opt/ros/jazzy"
mkdir -p .deps
touch .deps/COLCON_IGNORE
cache=$(mktemp -d)
trap 'rm -rf "$cache"' EXIT
cd "$cache"
apt-get -s --no-install-recommends install $(cat "$root/packages.txt") |
  awk '/^Inst /{print $2}' | xargs -r -P6 -n4 apt-get download
for deb in *.deb; do
  [[ -e "$deb" ]] && dpkg-deb -x "$deb" "$root/.deps"
done
cd "$root"
if [[ -d "$prefix/opt" ]]; then
  find "$prefix/opt" -type f \( -path '*/share/gz/*.yaml' -o -path '*/ruby/gz/*.rb' \) \
    -exec sed -i "s|/opt/ros/jazzy/|$prefix/|g" {} +
  # The Noble Ogre2 plugin contains a fixed-length absolute renderer path.
  # Relocate only this workspace's extracted copy using an equal-length prefix.
  ln -sfn .deps/opt/ros/jazzy .local_jazzy
  python3 - "$prefix" <<'PY'
import sys
from pathlib import Path
lib = Path(sys.argv[1])/'opt/gz_rendering_vendor/lib/gz-rendering-8/engine-plugins/libgz-rendering-ogre2.so'
if lib.exists():
    lib.write_bytes(lib.read_bytes().replace(b'/opt/ros/jazzy',b'./.local_jazzy'))
PY
fi
