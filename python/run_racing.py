"""Race three laps on the A2RL circuit or a seeded procedural course."""
from hl_sim import TRACKS, parser, run

if __name__ == "__main__":
    cli = parser(2, ("perf", "compact"), "perf", 43010)
    cli.add_argument("--track", choices=TRACKS, default="official", help="Official seeds 43000 to 43011")
    cli.add_argument("--stress", action="store_true", help="Perturb vehicle dynamics and wind")
    run(cli)
