# Evolve an exploration depth policy

Reach 95% of reachable free voxels safely before the map horizon. Use only delivered depth rays and evidence deltas. Reset all state per episode. Treat unknown space and free space separately.

Read `SKILL.md` and `API.md`. Edit only `starter_policy.hpp`. Preserve `ExplorationPolicy`, its signatures and the sensor boundary. Start from hover and implement your own deterministic causal controller. Do not copy a finished policy or inspect evaluator internals, input scenarios or future trace rows during a flight.

1. Run `./eval.sh` for a one-case baseline. Read the printed metrics and inspect `*/coverage.jsonl` in the result directory after the flight.
2. Inspect stalled discovery and turns into unseen space. Compare safe coverage, time to 95%, AUC, jerk RMS and yaw rates. State a hypothesis, change one decision and rerun the same case.
3. Compare `./eval.sh dev 0` and `./eval.sh dev_rot 0` against the previous best. Zero requests every public case. Report all collisions, unsuccessful runs and regressions.
4. Finish with a repeatable improvement on both suites. Freeze the best header, record its SHA-256, commands and scorecard, and describe remaining failures. Never change the simulator, traces or scoring rules.
