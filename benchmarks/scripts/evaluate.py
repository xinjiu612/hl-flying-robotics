"""Run public scenarios and retain the native metrics and time series."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import statistics
import subprocess


def write(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def trajectories(rows, out):
    # Regenerate public 500 Hz target tapes locally. Floating-point libraries
    # can differ, so bind each generated tape to its own SHA and grid hashes.
    (out / "tapes").mkdir()
    for row in rows:
        tape = out / "tapes" / (row["id"] + ".bin")
        proc = subprocess.run(["build/generate", tape], input=json.dumps(row),
                              stdout=subprocess.PIPE, text=True, check=True)
        generated = json.loads(proc.stdout)
        if generated["voxel_hash"] != row["voxel_hash"]:
            raise ValueError("Unexpected public map for " + row["id"])
        generated["target_file"] = str(tape.relative_to(out))
        row.update(generated)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("task")
    cli.add_argument("mode", choices=["lidar", "depth"])
    cli.add_argument("suite", choices=["dev", "dev_rot"])
    cli.add_argument("limit", type=int)
    cli.add_argument("output", type=Path)
    cli.add_argument("jobs", type=int, choices=range(1, 5))
    cli.add_argument("--baseline")
    cli.add_argument("--runner", default="build/sim_runner")
    cli.add_argument("--worker")
    cli.add_argument("--external-cmd")
    args = cli.parse_args()
    if args.mode == "depth" and args.task in ("drone_racing", "target_tracking"):
        cli.error("Depth mode applies only to avoidance and exploration")
    if args.limit < 0:
        cli.error("limit must be nonnegative")
    task = args.task
    data = json.loads(Path(args.suite + ".json").read_text())
    if args.limit:
        data["scenarios"] = data["scenarios"][:args.limit]
    out = args.output.resolve() / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    out.mkdir(parents=True)
    suite = out / "cases.json"
    if task == "target_tracking":
        trajectories(data["scenarios"], out)
    write(suite, data)
    summary = out / "summary.json"
    cmd = [args.runner, "--suite", suite]
    if task == "drone_racing":
        cmd += ["--policy", args.baseline or "hl", "--out", summary, "--trace", out / "trace.txt"]
    else:
        cmd += ["--out-dir", out, "--jobs", str(args.jobs)]
        if task == "dynamic_avoidance":
            cmd += ["--policy", args.baseline or "dyn_" + args.mode]
        else:
            cmd += ["--mode", args.mode, "--policy", args.baseline or "hl_" + args.mode]
            if task != "exploration":
                cmd += ["--save-trajectories", "1"]
            if args.worker:
                cmd += ["--worker", args.worker]
            if args.external_cmd:
                cmd += ["--external-cmd", args.external_cmd]
    subprocess.run(cmd, check=True)
    if task == "exploration":
        rows = [json.loads(s) for s in (out / "episodes.jsonl").read_text().splitlines()]
        trace = out / rows[0]["id"] / "coverage.jsonl"
    elif task == "drone_racing":
        rows = json.loads(summary.read_text())
        trace = out / "trace.txt"
    else:
        rows = json.loads(summary.read_text())["episodes"]
        trace = out / ("trace-0.csv" if task == "dynamic_avoidance" else rows[0]["trajectory_file"])
    if len(rows) != len(data["scenarios"]) or not trace.stat().st_size:
        raise RuntimeError("Missing episode or trace")
    passed = sum(bool(r.get("success", r.get("safe95", r.get("outcome") == "success"))) for r in rows)
    result = dict(task=task, suite=args.suite, episodes=len(rows), successes=passed,
                  success_rate=passed / len(rows))
    for key in ("gates", "total_s", "visibility", "range_rmse", "C_terminal", "jerk_rms",
                "min_dist_goal_m", "best_goal_m", "flight_time_s", "path_m", "score", "step_p95_ms", "p95_ms"):
        values = [r[key] for r in rows if isinstance(r.get(key), (float, int))]
        if values:
            result["mean_" + key] = statistics.mean(values)
    result["outcomes"] = [r.get("reason") or r.get("termination") or r.get("outcome")
                          or r.get("terminal") or r.get("fail_reason") for r in rows]
    write(out / "metrics.json", result)
    print(json.dumps(result))
    print("Metrics", out / "metrics.json")
    print("Episodes", summary)
    print("First trace", trace)


if __name__ == "__main__":
    main()
