#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
root=engine
if [[ ! -d "$root" ]]; then root=../../..; fi
task="$root/benchmarks/tasks/dynamic_avoidance"
make -s -j2 -C "$task" eval_hl MODE=depth POLICY_HEADER="$PWD/starter_policy.hpp" SUITE="${1:-dev}" LIMIT="${2:-1}" OUT="$PWD/results"
