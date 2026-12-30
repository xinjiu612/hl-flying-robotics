# Native Python simulator

Use Python 3.8+, Clang or GCC, and `python -m pip install -r requirements.txt`.
Run `python run_avoidance.py` here. The first run builds the C++17 library automatically.
Run `python build.py` after C++ changes. Set `HL_JOBS=2` on low-memory machines.

- Append `--help` to any runner for policies, maps and seeds.
- Avoidance names default to Perf. Append `_compact` for Compact. Static maps use a 15 m ceiling and dynamic maps use 8 m.
- Official race starts use seeds 43000 through 43011. Generated tracks accept 0 through 999999.
- Exploration plays at 8x until 95% coverage, the map horizon or `--max-time`.
- Drag to rotate. Use `--no-gui --save flight.png` for a headless summary.
