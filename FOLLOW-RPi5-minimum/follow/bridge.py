"""Run one Gepard controller on Raspberry Pi. The default only logs local input."""

import argparse
import json
import math
from dataclasses import asdict
from pathlib import Path

from gepard_follow import app as follow
from gepard_landing import bridge as landing


CONFIG_DIR = Path(__file__).resolve().parent / "config"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("follow", "landing"))
    parser.add_argument("--config", type=Path)
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--check", action="store_true", help="validate config without opening sockets")
    action.add_argument("--dry-run", action="store_true", help="log local input without an FC connection (default)")
    action.add_argument("--live", action="store_true", help="enable the MAVLink connection and configured controller")
    parser.add_argument("--duration", type=float, help="stop after this many seconds")
    args = parser.parse_args(argv)
    controller = follow if args.mode == "follow" else landing
    try:
        cfg = controller.load_config(args.config or CONFIG_DIR / (args.mode + ".toml"))
        if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
            raise ValueError("--duration must be finite and positive")
        if args.check:
            print(json.dumps(asdict(cfg), indent=2))
            return 0
        if args.live and args.mode == "follow" and not cfg.work_area.enabled:
            raise ValueError("set the origin and boundaries of the actual work area and enable [work_area] for live FOLLOW")
        return controller.run(cfg, dry_run=not args.live, duration=args.duration)
    except (OSError, ValueError, RuntimeError, ImportError) as error:
        print(f"{args.mode} stopped: {error}", flush=True)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
