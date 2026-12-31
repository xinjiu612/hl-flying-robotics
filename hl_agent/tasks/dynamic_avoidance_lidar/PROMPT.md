# Evolve a dynamic avoidance LiDAR policy

Reach the 0.5 m goal ball without static or moving contact. Infer movement only from successive world-frame returns. For radius fitting, use a realistic 7–8 mm residual tolerance and test clutter rejection. Never query true mover states.

Read `SKILL.md` and `API.md`. Edit only `starter_policy.hpp`. Preserve `dynamic_oa::LiDARPolicy`, its signatures and the sensor boundary. Start from hover and implement your own deterministic causal controller. Do not copy a finished policy or inspect evaluator internals, input scenarios or future trace rows during a flight.

1. Run `./eval.sh` for a one-case baseline. Read the printed metrics and inspect `trace-0.csv` in the result directory after the flight.
2. Compare static and dynamic margins. Reduce RMS jerk, jerk integral per metre, and short-window tilt changes while retaining success. Test prediction through crossing traffic. State a hypothesis, change one decision and rerun the same case.
3. Compare `./eval.sh dev 0` and `./eval.sh dev_rot 0` against the previous best. Zero requests every public case. Report all collisions, unsuccessful runs and regressions.
4. Finish with a repeatable improvement on both suites. Freeze the best header, record its SHA-256, commands and scorecard, and describe remaining failures. Never change the simulator, traces or scoring rules.
