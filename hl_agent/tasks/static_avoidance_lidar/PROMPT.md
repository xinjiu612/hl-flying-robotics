# Evolve a static avoidance LiDAR policy

Reach the goal ball (0.5 m) before timeout without contact. Compare path length, minimum clearance, normalized jerk and p95 decision time. Use only the accumulated LiDAR GridMap, never the source world. Treat unmapped space conservatively.

Read `SKILL.md` and `API.md`. Edit only `starter_policy.hpp`. Preserve `ego_native::HLPolicy`, its signatures and the sensor boundary. Start from hover and implement your own deterministic causal controller. Do not copy a finished policy or inspect evaluator internals, input scenarios or future trace rows during a flight.

1. Run `./eval.sh` for a one-case baseline. Read the printed metrics and inspect `trajectories/*.json` in the result directory after the flight.
2. Compare a direct route and a blocked ray. Measure braking distance and map inflation before changing steering. State a hypothesis, change one decision and rerun the same case.
3. Compare `./eval.sh dev 0` and `./eval.sh dev_rot 0` against the previous best. Zero requests every public case. Report all collisions, unsuccessful runs and regressions.
4. Finish with a repeatable improvement on both suites. Freeze the best header, record its SHA-256, commands and scorecard, and describe remaining failures. Never change the simulator, traces or scoring rules.
