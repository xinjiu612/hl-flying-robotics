"""Compare trained actors and the frozen racing policy on the same public starts."""
import json
from pathlib import Path
import subprocess

rows = json.loads(subprocess.check_output([
    "../tasks/drone_racing/build/sim_runner", "--suite", "public.json", "--policy", "hl"
]))
assert len(rows) == 48
print("Method,training_steps,finishes,mean_gates")
print(f"HL-Racing,0,{sum(r['success'] for r in rows)},{sum(r['gates'] for r in rows)/len(rows):.3f}")
for tag in ("sparse", "dense"):
    curve = Path("checkpoints") / (tag + "_64x3") / "curve.json"
    for r in json.loads(curve.read_text())["milestones"]:
        assert len(r["races"]) == len(rows)
        print(f"PPO {tag},{r['cumulative_steps']},{r['total_finishes']},{r['mean_gates_passed']:.3f}")
