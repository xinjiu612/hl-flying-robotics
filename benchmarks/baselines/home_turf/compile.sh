#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/noetic/setup.bash
mkdir -p build
CXX=${CXX:-g++}
flags=(-std=c++17 -O3 -ffp-contract=off -I../../envs/core -I../../envs/tasks/autonomous_exploration -I/usr/include/eigen3)
for tool in grid clearance; do
  "$CXX" "${flags[@]}" "$tool.cpp" -o "build/$tool"
done
compile() {
  local output=$1 file=$2
  shift 2
  "$CXX" "${flags[@]}" $(pkg-config --cflags roscpp) "$file" -o "build/$output" "$@" $(pkg-config --libs roscpp) -pthread
}
compile eval node.cpp
for variant in perf compact; do
  for mode in lidar depth; do
    header="hl_exp_${mode}_${variant}.hpp"
    cp "../../../python/cpp/autonomous_exploration/$header" build/
    opt=(-DPERIOD=20)
    ws=fuel
    file=node.cpp
    if [[ $mode == lidar ]]; then
      ws=epic
      file=lidar.cpp
    elif [[ $variant == perf ]]; then
      opt=(-fno-access-control -DDEPTH_PERF)
    fi
    compile "$mode-$variant" "$file" "-DPOLICY=\"build/$header\"" "-Ibuild/${ws}_ws/devel/include" "${opt[@]}"
  done
done
