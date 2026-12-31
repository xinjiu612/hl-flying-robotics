# Evolve an exploration LiDAR policy

Reach safe 95% coverage quickly using observed LiDAR evidence only. Build a sparse multi-scale map. Use unsigned 64-bit products and flattened keys before checking bounds. Delta IDs are unsigned 32-bit, x fastest. Keep a rays-only path for larger domains. Never allocate an entire fine grid for a large cave.

Read `SKILL.md` and `API.md`. Edit only `starter_policy.hpp`. Preserve `ExplorationPolicy`, its signatures and the sensor boundary. Start from hover and implement your own deterministic causal controller. Do not copy a finished policy or inspect evaluator internals, input scenarios or future trace rows during a flight.

1. Run `./eval.sh` for a one-case baseline. Read the printed metrics and inspect `*/coverage.jsonl` in the result directory after the flight.
2. Consume the reset scan once. Use scan_updated, step and sim_time for scheduling. Compare safe coverage, AUC, memory, p95 decision time, jerk RMS, tilt rates and repeated turns. State a hypothesis, change one decision and rerun the same case.
3. Compare `./eval.sh dev 0` and `./eval.sh dev_rot 0` against the previous best. Zero requests every public case. Report all collisions, unsuccessful runs and regressions.
4. Finish with a repeatable improvement on both suites. Freeze the best header, record its SHA-256, commands and scorecard, and describe remaining failures. Never change the simulator, traces or scoring rules.
