"""Map reachable free space with a LiDAR or depth policy."""
from hl_sim import EXPLORATION, parser, run

if __name__ == "__main__":
    cli = parser(3, EXPLORATION, "lidar_perf", 104000)
    cli.add_argument("--map", choices=("cave", "rooms", "office", "pillar_hall", "maze3d"), default="cave")
    cli.add_argument("--max-time", type=float, default=480, help="Stop after this many simulated seconds")
    run(cli)
