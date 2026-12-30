#!/usr/bin/env bash
set -eo pipefail
workspace=$(dirname "$(dirname "$(realpath "$0")")")
cd "$workspace"
source /opt/ros/noetic/setup.bash
source devel/setup.bash
# Each group owns a private ROS master. Serial execution is the default.
if [[ ${1:-all} == all && ${HL_SMOKE_JOBS:-1} =~ ^[2-5]$ ]]; then
  printf '%s\n' racing tracking exploration static dynamic |
    xargs -n1 -P "$HL_SMOKE_JOBS" scripts/smoke_test.sh
  exit
fi
if [[ $(wc -l < policies.sha256) != 16 ]] || [[ -n "$(find src scripts -type l -print -quit)" ]]; then
  echo "Expected 16 frozen policies and no symlinks" >&2
  exit 1
fi
diff -u <(find src -path '*/policies/*.hpp' ! -name interface.hpp | sort) <(awk '{print $2}' policies.sha256 | sort)
sha256sum -c policies.sha256
export ROS_IP=127.0.0.1
unset ROS_HOSTNAME
# Keep the master outside Linux's ephemeral range so a node cannot claim
# its port between the availability check and roslaunch starting rosmaster.
port=$(python3 -c '
import random, socket
for port in random.sample(range(15000, 30000), 100):
    with socket.socket() as s:
        try:
            s.bind(("127.0.0.1", port))
        except OSError:
            continue
        print(port)
        break
else:
    raise RuntimeError("No available local master port")')
export ROS_MASTER_URI="http://127.0.0.1:$port"
logdir=$(mktemp -d)
echo "Launch logs $logdir"
launch_pid=
stop_launch() {
  if [[ -n "$launch_pid" ]]; then
    kill -INT "$launch_pid" 2>/dev/null || true
    wait "$launch_pid" || true
    launch_pid=
  fi
}
trap stop_launch EXIT
trap 'exit 130' INT TERM
run_case() {
  local pkg=$1 policy=$2 mode=$3 length=$4
  shift 4
  local log="$logdir/$policy-$mode-$length-$RANDOM.log"
  local launch=run_in_sim.launch
  local test=(scripts/task_test.py "$pkg" "$mode" "$length")
  if [[ $pkg == hl_planner ]]; then
    test=(scripts/flight_test.py "$policy" "$mode" "$length")
    if [[ $length == dynamic ]]; then
      launch=run_in_sim_dynamic.launch
      if [[ $policy != dynamic_* ]]; then
        set -- dynamic_shape:=spheres num_dynamic:=10 dyn_speed:=1.5 v_max:=4.0 a_max:=5.0 "$@"
      fi
    fi
    set -- map_type:="$mode" "$@"
  fi
  if [[ $pkg == hl_exploration ]]; then
    test=(src/hl_exploration/test/smoke.py "$policy" "$mode" "$length")
    launch=run_exploration.launch
    set -- map_family:="$mode" sim_speed:=0 "$@"
  elif [[ $pkg == hl_racing ]]; then
    launch=run_racing.launch
  fi
  echo "Testing $policy $mode $length $*"
  roslaunch -p "$port" "$pkg" "$launch" rviz:=false policy:="$policy" "$@" >"$log" 2>&1 &
  launch_pid=$!
  for attempt in {1..150}; do
    if (exec 9<>"/dev/tcp/127.0.0.1/$port") 2>/dev/null; then break; fi
    if ! kill -0 "$launch_pid" 2>/dev/null; then tail -80 "$log"; return 1; fi
    sleep .1
  done
  if ! timeout 145 python3 -u "${test[@]}"; then
    stop_launch
    tail -80 "$log"
    return 1
  fi
  if [[ $pkg == hl_racing ]]; then
    for attempt in {1..60}; do
      if ! kill -0 "$launch_pid" 2>/dev/null; then break; fi
      sleep .1
    done
    if kill -0 "$launch_pid" 2>/dev/null; then echo "Race failed to stop"; return 1; fi
  fi
  stop_launch
  if grep -E 'COLLISION|Target motion stopped|process has died|FATAL|ERROR: cannot launch|RLException' "$log"; then return 1; fi
  grep -E 'Generated .*seed=|first gate NED' "$log" || true
}
static_cases() {
  for p in lidar_perf depth_perf lidar_compact depth_compact; do
    run_case hl_planner "$p" forest static
  done
  run_case hl_planner lidar_perf pillars static seed:=43 density:=0.6
}
cylinder_cases() {
  run_case hl_planner dynamic_lidar_compact forest dynamic
  run_case hl_planner dynamic_lidar_perf open dynamic
  run_case hl_planner dynamic_depth_compact forest dynamic num_dynamic:=10 dyn_speed:=1.5
  run_case hl_planner dynamic_depth_perf forest dynamic num_dynamic:=10 dyn_speed:=1.5
}
dynamic_cases() {
  cylinder_cases
  run_case hl_planner lidar_perf forest dynamic dynamic_obstacles:=true
  run_case hl_planner depth_perf forest dynamic
}
tracking_cases() {
  for terrain in pillars forest walls; do
    run_case hl_tracking tracking_perf agile_evader 20 map_type:="$terrain"
  done
  run_case hl_tracking tracking_compact agile_evader 12 map_type:=forest
  run_case hl_tracking tracking_perf interactive 8 target_mode:=interactive
  run_case hl_tracking tracking_perf slalom 16 target_mode:=slalom
  run_case hl_tracking tracking_compact slalom 16 target_mode:=slalom
  run_case hl_tracking tracking_perf cover_turn 4 target_mode:=cover_turn map_type:=walls map_seed:=87 density:=0.8
  run_case hl_tracking tracking_perf wall_escape 4 target_mode:=wall_escape map_seed:=72
}
racing_cases() {
  local p f seed
  for p in racing_perf racing_compact; do
    run_case hl_racing "$p" official 3 track_type:=official realtime_scale:=4 loop_demo:=false
    run_case hl_racing "$p" official 3 track_type:=official realtime_scale:=4 stress:=true stress_seed:=43000 loop_demo:=false
    for f in slalom_loop figure8_3d split_s_stack; do
      case $f in
        slalom_loop) seed=620005 ;;
        figure8_3d) seed=620013 ;;
        split_s_stack) seed=620018 ;;
      esac
      run_case hl_racing "$p" "$f" 3 track_type:=random track_family:="$f" track_seed:="$seed" realtime_scale:=4 loop_demo:=false
    done
  done
  run_case hl_racing racing_perf oval_sweep 3 track_type:=random track_family:=oval_sweep track_seed:=620000 stress:=true stress_seed:=620000 realtime_scale:=4 loop_demo:=false
  run_case hl_racing racing_perf hairpin_circuit 3 track_type:=random track_family:=hairpin_circuit track_seed:=620009 realtime_scale:=4 loop_demo:=false
  run_case hl_racing racing_perf random_polygon_3d 3 track_type:=random track_family:=random_polygon_3d track_seed:=620023 realtime_scale:=4 loop_demo:=false
  run_case hl_racing racing_perf slalom_loop 3 track_type:=random track_family:=any track_seed:=-18 realtime_scale:=4 loop_demo:=false
  run_case hl_racing racing_perf rotated 1 laps:=1 track_type:=rotated track_seed:=73 realtime_scale:=2 loop_demo:=false
  run_case hl_racing racing_perf perturbed 1 laps:=1 track_type:=perturbed track_seed:=84 realtime_scale:=2 loop_demo:=false
}
exploration_cases() {
  local p
  for p in lidar_perf lidar_compact depth_perf depth_compact; do
    run_case hl_exploration "$p" rooms 95 map_seed:=100000
    run_case hl_exploration "$p" cave 95 map_seed:=104000
  done
  run_case hl_exploration lidar_perf office active map_seed:=101000
  run_case hl_exploration depth_perf pillar_hall active map_seed:=102000
  run_case hl_exploration lidar_compact maze3d active map_seed:=103000
  run_case hl_exploration depth_compact cave active map_seed:=104000
}
case "${1:-all}" in
 all) static_cases; dynamic_cases; tracking_cases; racing_cases; exploration_cases ;;
 static) static_cases ;;
 dynamic) dynamic_cases ;;
 cylinders) cylinder_cases ;;
 tracking) tracking_cases ;;
 racing) racing_cases ;;
 exploration) exploration_cases ;;
 dynamic_*) run_case hl_planner "$1" "${2:-forest}" dynamic ;;
 lidar_*|depth_*) run_case hl_planner "$1" "${2:-forest}" static ;;
 *) echo "Use all, static, dynamic, cylinders, tracking, racing, exploration, or a planner policy [map]" >&2; exit 2 ;;
esac
