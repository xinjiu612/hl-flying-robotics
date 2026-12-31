# Public flight benchmarks

Run from the repository root on macOS or Linux with Python 3.8+, Make and a C++17 compiler.
Linux tracking requires `libssl-dev`. The evaluators share Eigen, the forest asset and the frozen headers in `python/cpp/`.

```bash
make -C benchmarks/tasks/static_avoidance -j2 eval_hl
make -C benchmarks/tasks/dynamic_avoidance -j2 eval_hl
make -C benchmarks/tasks/target_tracking -j2 eval_hl
make -C benchmarks/tasks/drone_racing -j2 eval_hl
make -C benchmarks/tasks/exploration -j2 eval_hl
```

Each command runs one `dev` case. Append `SUITE=dev_rot LIMIT=0` for the full rotated suite, or `LIMIT=0` for all development cases.
Use `VARIANT=compact`, `MODE=depth` (avoidance and exploration), or `POLICY_HEADER=/absolute/path/to/policy.hpp` for a custom candidate.
Metrics, per-episode outcomes and traces go to the task's `results/` directory.
Tracking rebuilds evader trajectories locally and verifies the public voxel hashes. Floating-point differences can affect trajectories.
For a clean starter and controller API, use the [agent kits](../hl_agent/README.md).

## Baselines

The [source manifest](third_party/sources.json) pins eight source snapshots. See [license restrictions](../THIRD_PARTY_LICENSES.md) before redistribution.
Use Linux with GCC, `libeigen3-dev`, `libssl-dev` and NLopt with C++ headers (`libnlopt-cxx-dev`).
For a custom NLopt install set `NLOPT_ROOT` and add its library directory to `LD_LIBRARY_PATH`.
YOPO needs Python 3.9+, CUDA-enabled PyTorch, NumPy, SciPy and `ruamel.yaml`.

```bash
benchmarks/scripts/fetch_baselines.sh --check
benchmarks/scripts/fetch_baselines.sh yopo
benchmarks/scripts/fetch_baselines.sh monorace
benchmarks/scripts/run_baseline.sh ego_planner
benchmarks/scripts/run_baseline.sh yopo
benchmarks/scripts/run_baseline.sh elastic_tracker
benchmarks/scripts/run_baseline.sh fast_racing
benchmarks/scripts/run_baseline.sh monorace
benchmarks/scripts/run_baseline.sh fuel
benchmarks/scripts/run_baseline.sh epic
```

Append `dev_rot 0` to a run for the full rotated suite. EGO-Planner and YOPO fly static avoidance, Elastic-Tracker follows the evader, Fast-Racing and MonoRace (M16) race, and FUEL and EPIC explore.
`--check` works offline. `--all` downloads the [YOPO checkpoint](https://github.com/TJU-Aerial-Robotics/YOPO/tree/bd8a7f91953cfef9f1aa9a48d7ff0ab7bceee132/YOPO/saved/YOPO_1), [MonoRace exports](https://github.com/tudelft/optimal_quad_control_RL/tree/6e324cde61a89e4de14ede6ffc75566e4365fde2/best_models) and FUEL maps into ignored `benchmarks/assets/`. Assets are checked against SHA-256 digests.

## Official FUEL and EPIC simulators

Use Ubuntu 20.04, ROS Noetic desktop-full, an idle NVIDIA GPU with a working OpenGL display, Armadillo, GLFW, GLEW, NLopt, NumPy and PyYAML.
Download [EPIC maps](https://drive.google.com/drive/folders/1tuoVo8PL1m2cmmufkHpu4e7hK36WhJs3) to `benchmarks/assets/epic/{factory,garage,cave}.pcd`.

```bash
benchmarks/scripts/fetch_baselines.sh fuel
benchmarks/scripts/fetch_baselines.sh epic
cd benchmarks/baselines/home_turf
./build.sh
python3 prepare.py office office2 office3 pillar factory garage cave
HL_FLIGHT_SECONDS=10 ./run.sh office base
HL_FLIGHT_SECONDS=10 ./run.sh factory perf
```

Choose any prepared map and `base`, `perf` or `compact`. The four office and pillar maps use FUEL with depth. The other three use EPIC with LiDAR.
Remove `HL_FLIGHT_SECONDS=10` for the 180-second evaluation. Each run starts an isolated ROS master, triggers flight and saves scores in `runs/`. The scorer records coverage, clearance, collisions and jerk.

## Racing reward study

From the repository root on Linux, use GCC with OpenMP, NumPy and CUDA-enabled PyTorch with fused Adam and CUDA graphs.
The parity test runs without a GPU or trained model.

```bash
cd benchmarks/rl_comparison
make -j2 check
python3 train.py sparse 200000
python3 train.py dense 200000
make -j2 compare
```

These short runs exercise one update per reward. For the longer recipe use 50,000,000 sparse and 100,000,000 dense steps in separate fresh runs.
Both use a three-layer, 64-unit actor and 80% randomized resets. The comparison reports milestones against HL-Racing on the same 48 public starts used for training. The results measure optimization on the training courses.
