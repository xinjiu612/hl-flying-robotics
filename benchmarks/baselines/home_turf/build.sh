#!/usr/bin/env bash
# Build separate catkin trees. FUEL and EPIC use overlapping package names.
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/noetic/setup.bash
mkdir -p build
for pair in fuel:FUEL epic:EPIC; do
  ws="$PWD/build/${pair%:*}_ws"
  upstream=${pair#*:}
  mkdir -p "$ws/src"
  cp -a "../../third_party/$upstream" "$ws/src/"
  (cd "$ws" && catkin_make -j2 -DCMAKE_BUILD_TYPE=Release -DNLOPT_ROOT="${NLOPT_ROOT:-/usr}")
done
bash compile.sh
