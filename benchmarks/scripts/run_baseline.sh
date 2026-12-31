#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
root=$PWD
name=${1:-}
suite=${2:-dev}
limit=${3:-1}
mode=lidar
extra=()
case "$name" in
  ego_planner)
    task=static_avoidance
    policy=ego
    make -C tasks/$task -j2 BASELINE=ego ;;
  yopo)
    task=static_avoidance
    policy=yopo
    mode=depth
    test -s assets/yopo/epoch50.pth || { echo 'Run scripts/fetch_baselines.sh yopo first.' >&2; exit 1; }
    make -C tasks/$task -j2 MODE=depth
    extra=(--external-cmd "python3 ../../baselines/obstacle_avoidance/yopo/yopo_bridge.py") ;;
  elastic_tracker)
    task=target_tracking
    policy=elastic_shared
    make -C tasks/$task -j2 all build/libtt.a
    make -C baselines/$task -j2
    extra=(--worker "$root/baselines/$task/build/$policy") ;;
  fast_racing|monorace)
    task=drone_racing
    policy=Fast-Racing
    exe=sim_runner
    if [[ $name == monorace ]]; then
      test -s assets/monorace/M16/M16.c || { echo 'Run scripts/fetch_baselines.sh monorace first.' >&2; exit 1; }
      policy=M16
      exe=net_runner
    fi
    make -C baselines/$task -j2 "build/$exe"
    extra=(--runner "$root/baselines/$task/build/$exe") ;;
  fuel|epic)
    task=exploration
    policy=$name
    if [[ $name == fuel ]]; then mode=depth; fi
    make -C tasks/$task -j2 MODE="$mode"
    make -C "baselines/autonomous_exploration/$name" -j2
    cp "baselines/autonomous_exploration/$name/build/$name" "tasks/$task/build/" ;;
  *) echo "Usage: $0 {ego_planner|yopo|elastic_tracker|fast_racing|monorace|fuel|epic} [dev|dev_rot] [limit]" >&2; exit 2 ;;
esac
cd "tasks/$task"
python3 ../../scripts/evaluate.py "$task" "$mode" "$suite" "$limit" results 1 --baseline "$policy" ${extra[@]+"${extra[@]}"}
