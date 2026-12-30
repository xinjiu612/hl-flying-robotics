"""Chase the Stage-1 agile evader with a map-aware tracker."""
from hl_sim import parser, run

if __name__ == "__main__":
    cli = parser(1, ("perf", "compact"), "perf", 7)
    cli.add_argument("--map", choices=("pillars", "forest", "walls"), default="pillars")
    cli.add_argument("--target-speed", type=float, default=3.0, help="Evader speed limit in m/s")
    run(cli)
