---
name: explore-policy
description: Improve a deterministic flight controller with paired public experiments and causal observations.
---

# Heuristic Learning workflow

1. Read the task and API. Enumerate each input, coordinate frame, sample period and command limit. Change only the starter header. Keep state inside one episode and reset it completely.
2. Run `./eval.sh` before editing. Save the metrics file, command, source hash and trace location. A timeout or zero gates can be a valid hover result. A compile error, invalid action or broken worker needs investigation.
3. Compare the moments preceding a failure and a nearby success. Distinguish perception delay, state estimation, feasibility, control saturation and scoring. Trace data is for offline diagnosis only.
4. Write down a prediction and test one change at a time. Use only observations available at that control tick. Never read files, environment variables, evaluator internals, map identities, seeds, future observations or wall time from a policy.
5. Rerun the same examples, then run both full public splits. Compare success counts, contacts, task-specific quality and tail latency. Keep a short table of changes and rejected ideas. Avoid per-course constants and route memorization.
6. Recheck each new best on rotated layouts. Simplify it, repeat the measurements and freeze the best header with its hash and known limitations. On macOS use `shasum -a 256 starter_policy.hpp`. On Linux use `sha256sum starter_policy.hpp`.

The workspace isolates candidate files for experimentation. It executes native C++ with your account's permissions. Review untrusted code before running it.
