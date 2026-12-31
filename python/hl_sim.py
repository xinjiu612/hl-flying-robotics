"""Python interface to one native, fixed-step flight session per process."""
import argparse
import ctypes as ct
import json
from pathlib import Path
import time

import numpy as np

from build import CPP, LIBRARY, build

AVOIDANCE = ("dynamic_lidar", "dynamic_depth", "static_lidar", "static_depth")
EXPLORATION = ("lidar_compact", "lidar_perf", "depth_perf", "depth_compact")
TRACKS = ("official", "random", "oval_sweep", "slalom_loop", "hairpin_circuit",
          "figure8_3d", "split_s_stack", "random_polygon_3d")
TASKS = ("Obstacle avoidance", "Target tracking", "Drone racing", "3D exploration")


def parser(task, policies, default, seed):
    cli = argparse.ArgumentParser(description=TASKS[task])
    cli.set_defaults(task=task)
    cli.add_argument("--policy", choices=policies, default=default)
    cli.add_argument("--seed", type=int, default=seed)
    cli.add_argument("--no-gui", action="store_true", help="Run without opening a window")
    cli.add_argument("--save", type=Path, metavar="FILE.png", help="Save the final 3D view")
    return cli


def scenario(cli, args):
    if args.save and args.save.suffix.lower() != ".png":
        cli.error("--save expects a PNG path")
    if not 0 <= args.seed <= 999999:
        cli.error("--seed must be between 0 and 999999")
    cfg = dict(task=args.task, seed=args.seed)
    if args.task == 2:
        if args.track == "official":
            if not 43000 <= args.seed <= 43011:
                cli.error("official starts use seeds 43000 through 43011")
            tracks = json.loads((CPP / "official.json").read_text())
            cfg.update(tracks["stress" if args.stress else "official_tracks"][args.seed - 43000])
        else:
            cfg.update(family="any" if args.track == "random" else args.track, stress=args.stress)
        cfg.update(policy=int(args.policy == "compact"))
    elif args.task == 3:
        if not 0 < args.max_time < float("inf"):
            cli.error("--max-time must be positive and finite")
        cfg.update(map_type=args.map, policy=EXPLORATION.index(args.policy))
    else:
        tracking = args.task == 1
        # Dynamic policies plan a broad arc across the benchmark's 30 m leg.
        dynamic = not tracking and args.policy.startswith("dynamic")
        size = 40 if tracking else (60 if dynamic else 34)
        height = 8 if tracking else (args.height or 15)
        start = 15 if dynamic else 0.35 * size
        cfg.update(map_type=args.map, tree=str(CPP / "tree.ply"), density=0.8,
                   resolution=0.1, map_size=[size, size, height], start=[-start, 0, 1.8],
                   goal=[-10 if tracking else start, 0, 1.8])
        if tracking:
            cfg.update(policy=int(args.policy == "perf"), speed=args.target_speed)
        else:
            if not 0 <= args.movers <= 24 or not 1 <= args.mover_speed <= 4:
                cli.error("use 0 to 24 movers at 1 to 4 m/s")
            name = next(p for p in AVOIDANCE if args.policy.startswith(p))
            cfg.update(policy=AVOIDANCE.index(name), perf=not args.policy.endswith("_compact"),
                       speed=args.speed, dynamic_obstacles=dict(count=args.movers, seed=args.seed,
                                                               speed_m_s=args.mover_speed))
        if not 0 < cfg["speed"] <= 8:
            cli.error("speed must be positive and at most 8 m/s")
    return cfg


class Simulation:
    """Frame values are copied out of the native buffers before the next step."""

    def __init__(self, cfg):
        if not LIBRARY.is_file():
            build()
        self.lib = lib = ct.CDLL(str(LIBRARY))
        lib.start_session.argtypes = [ct.c_char_p]
        lib.advance_session.argtypes = lib.race_family.argtypes = []
        lib.start_session.restype = lib.advance_session.restype = lib.race_family.restype = ct.c_char_p
        lib.values.argtypes = [ct.c_int, ct.POINTER(ct.c_int)]
        lib.values.restype = ct.POINTER(ct.c_float)
        self.check(lib.start_session(json.dumps(cfg, allow_nan=False).encode()))
        self.family = lib.race_family().decode()
        self.geometry = self.read(1)
        self.frames = []
        self.voxels = []
        self.capture()

    @staticmethod
    def check(error):
        if error:
            raise RuntimeError(error.decode())

    def read(self, index):
        n = ct.c_int()
        ptr = self.lib.values(index, ct.byref(n))
        if not n.value:
            return np.empty(0, dtype=np.float32)
        data = np.ctypeslib.as_array(ptr, shape=(n.value,)).copy()
        if not np.isfinite(data).all():
            raise RuntimeError("Non-finite native simulation output")
        return data

    def capture(self):
        # [xyz, xyzw, speed, seconds, clearance, policy microseconds, status,
        #  goal/target xyz, task metric, map extent xyz, auxiliary data ...]
        self.frame = self.read(0)
        self.frames.append(self.frame)
        changes = self.read(2)
        if changes.size:
            self.voxels.append(changes.reshape(-1, 3))

    def step(self):
        self.check(self.lib.advance_session())
        self.capture()


def metric(task, f):
    if task == 0:
        return f"{f[15]:.2f} m to goal"
    if task == 1:
        return f"{f[15]:.1f}% visibility"
    if task == 2:
        return f"{int(f[12] // f[14])}/{int(f[13])} laps   {int(f[12])}/{int(f[13]*f[14])} gates"
    return f"{f[15]:.1f}% coverage"


def status(task, f, stopped):
    if f[11] == 2:
        return "Race failure" if task == 2 else "Collision"
    if f[11] == 1:
        return ("Goal reached", "Complete", "Finished", "Mapped")[task]
    if task == 1 and f[11] == 3:
        return "Complete"
    return "Time limit" if stopped else "Flying"


def run(cli):
    args = cli.parse_args()
    sim = Simulation(scenario(cli, args))
    task = args.task
    scene = sim.family or ("A2RL" if task == 2 else args.map)
    view = None
    if args.save or not args.no_gui:
        if args.no_gui:
            import matplotlib
            matplotlib.use("Agg")
        from studio import Studio
        view = Studio(sim, args, scene)
    limit = getattr(args, "max_time", 120)
    start = time.monotonic()
    refresh = start
    while True:
        f = sim.frame
        stopped = bool(f[11]) or f[8] >= limit
        now = time.monotonic()
        if view and (stopped or (not args.no_gui and now >= refresh)):
            view.update(sim, metric(task, f), status(task, f, stopped))
            if not args.no_gui and not view.open():
                return
            refresh = now + 0.07
        if stopped:
            break
        if not args.no_gui:
            # Pace the display only. Long exploration episodes play at 8x.
            delay = start + float(f[8]) / (8 if task == 3 else 1) - time.monotonic()
            if delay > 0:
                time.sleep(delay)
        sim.step()
    print(f"{TASKS[task]} | {args.policy} | {scene} | seed {args.seed} | "
          f"{status(task, f, True)} | {f[8]:.2f} s | {metric(task, f)}"
          + (f" | jerk RMS {f[-1]:.2f} m/s³" if task == 0 else
             f" | jerk RMS {f[20]:.2f} m/s³" if task == 3 else ""))
    if view:
        view.finish()
    if f[11] == 2 or (task == 2 and f[11] != 1):
        raise SystemExit(1)
