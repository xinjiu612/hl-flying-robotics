# Evolve a target tracking policy

Keep the evader visible and centered for 20 s near 3 m. Success needs at least 900 visible frames, at least 850 in the 2–4 m band, no gap over 50 frames, no range below 1 m, and safe completion. Use the estimate and observed grid only. Never read target tapes or future detections.

Read `SKILL.md` and `API.md`. Edit only `starter_policy.hpp`. Preserve `TrackingSeed`, its signatures and the sensor boundary. Start from hover and implement your own deterministic causal controller. Do not copy a finished policy or inspect evaluator internals, input scenarios or future trace rows during a flight.

1. Run `./eval.sh` for a one-case baseline. Read the printed metrics and inspect `trajectories/*.json` in the result directory after the flight.
2. Inspect the last valid update before occlusion. Compare range RMSE, visible fraction, time to reacquire, near misses and jerk. State a hypothesis, change one decision and rerun the same case.
3. Compare `./eval.sh dev 0` and `./eval.sh dev_rot 0` against the previous best. Zero requests every public case. Report all collisions, unsuccessful runs and regressions.
4. Finish with a repeatable improvement on both suites. Freeze the best header, record its SHA-256, commands and scorecard, and describe remaining failures. Never change the simulator, traces or scoring rules.
