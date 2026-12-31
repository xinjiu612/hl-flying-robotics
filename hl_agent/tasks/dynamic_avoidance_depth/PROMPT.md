# Evolve a dynamic avoidance depth policy

Reach the 0.5 m goal ball safely on forward depth alone. Prefer direct safe routes. Estimate motion only from image history, pose and optical depth. Do not use known trajectories, LiDAR hits or a truth map.

Read `SKILL.md` and `API.md`. Edit only `starter_policy.hpp`. Preserve `dynamic_oa::DepthPolicy`, its signatures and the sensor boundary. Start from hover and implement your own deterministic causal controller. Do not copy a finished policy or inspect evaluator internals, input scenarios or future trace rows during a flight.

1. Run `./eval.sh` for a one-case baseline. Read the printed metrics and inspect `trace-0.csv` in the result directory after the flight.
2. Separate static hits, moving hits and timeouts. Shorten unnecessary detours and reduce RMS jerk and normalized jerk without trading away clearance. State a hypothesis, change one decision and rerun the same case.
3. Compare `./eval.sh dev 0` and `./eval.sh dev_rot 0` against the previous best. Zero requests every public case. Report all collisions, unsuccessful runs and regressions.
4. Finish with a repeatable improvement on both suites. Freeze the best header, record its SHA-256, commands and scorecard, and describe remaining failures. Never change the simulator, traces or scoring rules.
