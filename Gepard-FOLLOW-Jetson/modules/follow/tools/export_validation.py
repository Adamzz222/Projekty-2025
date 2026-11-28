#!/usr/bin/env python3
"""Export the latest complete run per suite case, with raw CSV and provenance."""
import hashlib
import json
from pathlib import Path
import shutil

from test_sitl_suite import CASES

ROOT = Path(__file__).resolve().parents[1]


def main():
    current_hashes = {str(path.relative_to(ROOT)).replace("\\", "/"): hashlib.sha256(path.read_bytes()).hexdigest()
                      for path in sorted((ROOT / "gepard_follow").glob("*.py"))}
    available = []
    for path in (ROOT / "test-results").glob("*/result.json"):
        report = json.loads(path.read_text())
        if (path.parent / "trajectory.csv").exists():
            available.append((path, report))
    exported = []
    selected = []
    for scenario, speed, distance in CASES:
        matches = [(path, report) for path, report in available
                   if (report["scenario"], report["speed_mps"], report.get("distance_m")) == (scenario, speed, distance)
                   and report.get("source_sha256") == current_hashes]
        if not matches:
            raise RuntimeError(f"No final-source run: {scenario}, {speed}, {distance}")
        path, report = max(matches, key=lambda item: item[0].parent.name)
        if not report["passed"]:
            raise RuntimeError(f"Latest final-source run failed: {path.parent.name}")
        selected.append((path, report, "profile_validation"))
    negative = ROOT / "test-results/20261012_231208_hard_brake_d4b436/result.json"
    selected.append((negative, json.loads(negative.read_text()), "historical_negative_control"))
    for path, source, role in selected:
        run_id = path.parent.name
        destination = ROOT / "evidence/runs" / run_id
        destination.mkdir(parents=True, exist_ok=True)
        record = dict(source)
        record.pop("result_dir", None)
        record.update(run_id=run_id, role=role)
        record["csv_sha256"] = hashlib.sha256((path.parent / "trajectory.csv").read_bytes()).hexdigest()
        (destination / "result.json").write_text(json.dumps(record, indent=2), encoding="utf-8")
        shutil.copyfile(path.parent / "trajectory.csv", destination / "trajectory.csv")
        exported.append(record)
    document = {"phase": 1, "profile_cases_passed": len(CASES),
                "historical_negative_cases": 1, "final_source_sha256": current_hashes,
                "runs": exported}
    (ROOT / "evidence/sitl_results.json").write_text(json.dumps(document, indent=2), encoding="utf-8")
    print(json.dumps({"profile_cases_passed": len(CASES), "runs_exported": len(exported)}, indent=2))


if __name__ == "__main__":
    main()
