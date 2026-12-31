#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
case ${1:-} in
  office|office2|office3|pillar) ws=fuel; mode=depth ;;
  factory|garage|cave) ws=epic; mode=lidar ;;
  *) echo 'Choose office, office2, office3, pillar, factory, garage or cave' >&2; exit 2 ;;
esac
case ${2:-} in
  base) method=base ;;
  perf|compact) method="$mode-$2" ;;
  *) echo 'Choose base, perf or compact' >&2; exit 2 ;;
esac
source "build/${ws}_ws/devel/setup.bash"
export ROS_IP=127.0.0.1 OPENBLAS_NUM_THREADS=1
unset ROS_HOSTNAME
port=$(python3 -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1",0)); print(s.getsockname()[1])')
export ROS_MASTER_URI="http://127.0.0.1:$port"
tag="${1}_${2}_$(date +%Y%m%d-%H%M%S)"
duration=${HL_FLIGHT_SECONDS:-180}
if [[ ! $duration =~ ^[1-9][0-9]{0,2}$ ]] || (( duration > 180 )); then
  echo 'HL_FLIGHT_SECONDS must be an integer from 1 to 180.' >&2
  exit 2
fi
python3 -u flight.py "$1" "$method" "$tag" "$duration"
python3 score.py "$tag"
python3 - "$tag" <<'PY'
import sys, json, pathlib
result = json.loads((pathlib.Path("runs") / sys.argv[1] / "result.json").read_text())
if result["status"] not in ("fsm_finish", "deadline") or "coverage_pct" not in result:
    sys.exit("Incomplete flight. Inspect runs/" + sys.argv[1])
PY
