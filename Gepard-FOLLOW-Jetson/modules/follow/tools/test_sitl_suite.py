#!/usr/bin/env python3
"""Run isolated SITL cases and save their process outcomes (Linux/WSL)."""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from datetime import datetime, timezone
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
CASES = [(name, 3.0, 2.0) for name in (
    "stationary", "constant", "accelerate", "brake", "turn90", "uturn",
    "loss100", "loss500", "disappear", "delayed", "manual", "process_crash",
    "source_restart", "link_loss",
)] + [("hard_brake", 3.0, 2.0), ("hard_brake", 10.0, 10.0)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs", type=int, choices=(1, 2), default=2)
    parser.add_argument("--cases", nargs="+", choices=sorted({case[0] for case in CASES}))
    parser.add_argument("--binary", default=str(ROOT / ".sitl/arducopter"))
    args = parser.parse_args()
    selected = [case for case in CASES if not args.cases or case[0] in args.cases]
    directory = ROOT / "test-results" / (datetime.now(timezone.utc).strftime("suite_%Y%m%dT%H%M%SZ"))
    directory.mkdir(parents=True, exist_ok=False)

    def run(case):
        name, speed, distance = case
        with (directory / (f"{name}_{speed}mps_{distance}m.txt")).open("w") as output:
            result = subprocess.run([sys.executable, str(ROOT / "tools/test_sitl.py"),
                "--scenario", name, "--speed", str(speed), "--distance", str(distance), "--binary", args.binary],
                cwd=ROOT, stdout=output, stderr=subprocess.STDOUT)
        return {"scenario": name, "speed_mps": speed, "distance_m": distance, "exit_code": result.returncode}

    outcomes = []
    with ThreadPoolExecutor(max_workers=args.jobs) as workers:
        tasks = [workers.submit(run, case) for case in selected]
        for task in as_completed(tasks):
            outcome = task.result()
            outcomes.append(outcome)
            print(json.dumps(outcome), flush=True)
            (directory / "summary.json").write_text(json.dumps(outcomes, indent=2))
    print(f"Suite results: {directory}", flush=True)
    return int(any(case["exit_code"] != 0 for case in outcomes))


if __name__ == "__main__":
    raise SystemExit(main())
