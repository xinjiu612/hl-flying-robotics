#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd -P)
if [[ $# -lt 1 || $# -gt 2 || ! "$1" =~ ^[a-z_]+$ || ! -f "$here/tasks/$1/PROMPT.md" ]]; then
  echo "Usage: $0 <task_name> [new_sandbox_dir]" >&2
  ls -1 "$here/tasks" >&2
  exit 2
fi
sandbox=${2:-"$PWD/workspaces/$1"}
python3 - "$here" "$1" "$sandbox" <<'PY'
from pathlib import Path
import shutil
import sys

here, name, dest = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3]).resolve()
source = here.parent
task = name.rsplit("_", 1)[0] if name.endswith(("_lidar", "_depth")) else name
env = {"static_avoidance": "obstacle_avoidance", "dynamic_avoidance": "dynamic_oa",
       "exploration": "autonomous_exploration"}.get(task, task)
if dest.exists():
    sys.exit("Choose a new directory. The destination already exists.")
dest.mkdir(parents=True)
for p in (here / "tasks" / name).iterdir():
    if p.is_file():
        shutil.copy2(p, dest / p.name)
shutil.copy2(here / "SKILL.md", dest)
# Copy only the public simulator and the selected task. The tracker uses
# the fixed obstacle-avoidance controller to generate its evader, never as a tracker.
files = ["benchmarks/envs/core", "benchmarks/envs/tasks/" + env,
         "benchmarks/tasks/common.mk", "benchmarks/tasks/" + task,
         "benchmarks/scripts/evaluate.py", "python/cpp/eigen"]
if task != "drone_racing":
    files.append("python/cpp/tree.ply")
if task == "target_tracking":
    files += ["benchmarks/envs/tasks/obstacle_avoidance/interface.hpp",
              "python/cpp/obstacle_avoidance/hl_lidar_perf.hpp"]
for path in files:
    src, dst = source / path, dest / "engine" / path
    dst.parent.mkdir(exist_ok=True, parents=True)
    if src.is_dir():
        shutil.copytree(src, dst, ignore=shutil.ignore_patterns("build", "results", "__pycache__", "*.o"))
    else:
        shutil.copy2(src, dst)
PY
cd "$sandbox"
./eval.sh dev 1
printf '\nWorkspace ready. Choose one command.\n'
printf 'cd %q && codex "$(cat PROMPT.md)"\n' "$PWD"
printf 'cd %q && claude "$(cat PROMPT.md)"\n' "$PWD"
echo 'Other agents: open this directory and follow PROMPT.md.'
