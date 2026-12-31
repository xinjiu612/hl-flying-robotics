# Surpassing Traditional Flying Robotics Tasks with Heuristic Learning

Sixteen frozen C++17 policies fly four simulated tasks using onboard observations.
Fly them in [Python](python/) or [ROS1](ros/), run [public benchmarks](benchmarks/), or [evolve a controller from hover](hl_agent/).

| Task and policy | Blind success | Collision rate | p95 latency | Source bytes |
|---|---:|---:|---:|---:|
| Dynamic avoidance · LiDAR Compact | 62/64 (96.9%) | 1.6% | 465 µs | 3,744 |
| Dynamic avoidance · Depth Compact | 52/64 (81.2%) | — | — | 4,079 |
| Agile tracking · Perf | 173/270 | 0.4% | 122 µs | 5,263 |
| Random racing · Perf | 44/48 | 8.3% | 0.72 µs | 11,537 |
| Exploration · LiDAR Perf | 40/50 | 2.0% | 230 µs | 15,261 |

Blind runs score arrival, tracking quality, three laps, or 95% safe coverage.
Latency measures policy calls. Source size counts one header.
LiDAR recorded zero mover contacts on the 64 dynamic cylinder cases.

Multi-scale LiDAR flew six zero-shot EPIC trials without contact. Perf and Compact
reached 95% in 15.75 and 15.87 s in Factory. At 180 s they covered 33.74% and
38.24% in Cave, and 39.83% and 36.54% in Garage. Each had one collision in the
separate 50-layout blind evaluation.

## Repository layout

```text
.
├── python/          Native simulator and interactive 3D plots
├── ros/             Standalone catkin workspace and RViz scenes
├── benchmarks/      Public suites, baselines and PPO study
├── hl_agent/        Eight starter kits for coding agents
└── policies.sha256  Both copies of each frozen policy
```

## Quickstart 1: Python (macOS / Linux, No ROS Required)

Use Python 3.8+ and a C++17 compiler (Clang or GCC). Start at the repository root.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r python/requirements.txt
python python/build.py
```

Run one demo at a time. Drag the 3D view to rotate it.

```bash
python python/run_avoidance.py --policy dynamic_lidar --map pillars --seed 42 --speed 4 --movers 8 --mover-speed 2.5
python python/run_avoidance.py --policy dynamic_depth_compact --map open --seed 42 --speed 4 --movers 8 --mover-speed 2.5
python python/run_tracking.py --policy perf --map pillars --seed 7 --target-speed 3
python python/run_racing.py --policy perf --track official --seed 43010
python python/run_exploration.py --policy lidar_perf --map cave --seed 104000 --max-time 180
```

Append `--no-gui --save flight.png` for a headless plot or `--help` for all options.

- For static avoidance, try `--policy static_depth_compact --map forest`.
- For a generated race, try `--policy compact --track figure8_3d --seed 620013 --stress`.
- For indoor exploration, try `--map rooms --seed 100000`.

## Quickstart 2: ROS1 Noetic (Ubuntu 20.04 + RViz)

With the ROS apt repository configured, install the dependencies.

```bash
sudo apt-get update
sudo apt-get install build-essential cmake python3 ros-noetic-desktop-full libeigen3-dev libarmadillo-dev libboost-dev
```

From the repository root, build and source the workspace.

```bash
cd ros && source /opt/ros/noetic/setup.bash
catkin_make -j4 && source devel/setup.bash
```

Launch one task at a time. Use **2D Nav Goal** in RViz to steer avoidance.

```bash
roslaunch hl_planner run_in_sim_dynamic.launch policy:=dynamic_lidar_compact map_type:=forest seed:=42
roslaunch hl_planner run_in_sim_dynamic.launch policy:=dynamic_depth_compact map_type:=forest seed:=42 num_dynamic:=10 dyn_speed:=1.5
roslaunch hl_tracking run_in_sim.launch policy:=tracking_perf target_mode:=agile_evader map_type:=pillars
roslaunch hl_racing run_racing.launch policy:=racing_perf track_type:=official laps:=3
roslaunch hl_exploration run_exploration.launch policy:=lidar_perf map_family:=cave map_seed:=104000
```

See [Python notes](python/README.md) and [ROS notes](ros/README.md) for variants and smoke tests.

## Benchmark or evolve a policy

From the repository root, run a public race or start a new coding-agent workspace.

```bash
make -C benchmarks/tasks/drone_racing -j2 eval_hl
./hl_agent/start_evolution.sh drone_racing
```

See the [benchmark guide](benchmarks/README.md) for all five suites and the
[evolution guide](hl_agent/README.md) for the eight prompts. Public cases differ from the blind results above.

## Policy integrity

From the repository root, verify all 16 policies in both tracks.

```bash
sha256sum -c policies.sha256
```

On macOS, use `shasum -a 256 -c policies.sha256`.

## License

The original HL policies, Python runner and wrappers use the [MIT License](LICENSE).
See [third-party licenses](THIRD_PARTY_LICENSES.md) for the simulator, assets and dependencies.
