# Native Python simulator

Use Python 3.8+, Clang or GCC, and `python -m pip install -r requirements.txt`.
Run `python run_avoidance.py` here. The first run builds the C++17 library automatically.
Run `python build.py` after C++ changes. Set `HL_JOBS=2` on low-memory machines.

- Append `--help` to any runner for policies, maps and seeds.
- Avoidance names default to Perf. Append `_compact` for Compact. Dynamic avoidance uses a 60 × 60 × 15 m arena with a 30 m start-to-goal distance.
- Official race starts use seeds 43000 through 43011. Generated tracks accept 0 through 999999.
- Multi-scale LiDAR and depth exploration play at 8x until 95% coverage, the map horizon or `--max-time`.
- Drag to rotate. Use `--no-gui --save flight.png` for a headless summary.
