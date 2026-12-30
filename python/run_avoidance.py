"""Fly through a static arena or add full-height moving cylinders."""
from hl_sim import AVOIDANCE, parser, run

if __name__ == "__main__":
    policies = [p + suffix for p in AVOIDANCE for suffix in ("", "_perf", "_compact")]
    cli = parser(0, policies, "dynamic_lidar", 42)
    cli.add_argument("--map", choices=("pillars", "forest", "walls", "open", "maze"), default="pillars")
    cli.add_argument("--speed", type=float, default=4.0, help="Maximum speed in m/s")
    cli.add_argument("--movers", type=int, default=8, help="Dynamic policies only")
    cli.add_argument("--mover-speed", type=float, default=2.5, help="Cylinder speed in m/s")
    cli.add_argument("--height", type=int, choices=(8, 15), help="Ceiling in metres, default 8 dynamic or 15 static")
    run(cli)
