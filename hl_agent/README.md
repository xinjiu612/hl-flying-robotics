# Evolve a policy from hover

Use Python 3.8+, Make and a C++17 compiler. Linux tracking also needs `libssl-dev`.

1. From the repository root, run `./hl_agent/start_evolution.sh drone_racing`.
2. Open `workspaces/drone_racing` in a coding agent and give it `PROMPT.md`. The launcher also prints commands for Codex and Claude Code.

The launcher copies a public simulator and a hover controller into a new directory, then runs one case. Pass a new directory as the second argument to choose another location. Existing workspaces are never overwritten.

| Task | Starter names |
|---|---|
| Static avoidance | `static_avoidance_lidar`, `static_avoidance_depth` |
| Dynamic avoidance | `dynamic_avoidance_lidar`, `dynamic_avoidance_depth` |
| Tracking and racing | `target_tracking`, `drone_racing` |
| Exploration | `exploration_lidar`, `exploration_depth` |

Inside the workspace, edit `starter_policy.hpp` and run `./eval.sh`. Each run prints a score and saves metrics, episodes and a trace under `results/`. Hover often scores zero. Compare `./eval.sh dev 0` and `./eval.sh dev_rot 0` before freezing a candidate. See [SKILL.md](SKILL.md) for the protocol.
