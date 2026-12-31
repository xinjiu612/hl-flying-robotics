# Evolve a drone racing policy

Pass every gate in order for three laps using only the gate-relative observation at 100 Hz. Return four bounded motor commands. Maximize finishes, then gates passed and clearance, then minimize lap time. Do not read tracks, gate indices, seeds or simulator state.

Read `SKILL.md` and `API.md`. Edit only `starter_policy.hpp`. Preserve `racing::Policy`, its signatures and the sensor boundary. Start from hover and implement your own deterministic causal controller. Do not copy a finished policy or inspect evaluator internals, input scenarios or future trace rows during a flight.

1. Run `./eval.sh` for a one-case baseline. Read the printed metrics and inspect `trace.txt` in the result directory after the flight.
2. Each row contains 17 state values, the gate index, 20 policy inputs and 4 commands. Inspect relative position, attitude and saturation before the first missed gate. Push toward the visible gate before optimizing turns. State a hypothesis, change one decision and rerun the same case.
3. Compare `./eval.sh dev 0` and `./eval.sh dev_rot 0` against the previous best. Zero requests every public case. Report all collisions, unsuccessful runs and regressions.
4. Finish with a repeatable improvement on both suites. Freeze the best header, record its SHA-256, commands and scorecard, and describe remaining failures. Never change the simulator, traces or scoring rules.
