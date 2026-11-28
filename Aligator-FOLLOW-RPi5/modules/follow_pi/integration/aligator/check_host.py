"""Read the Aligator file layout without importing its configuration or services."""
import argparse
import json
from pathlib import Path
import sys
import tomllib


def inspect_project(root):
    # Integrator setting: root is the directory containing Application/.
    # Resolve only for diagnostics; this inspector never starts Aligator services.
    root = Path(root).resolve()
    required = (
        "Application/configuration/config.toml",
        "Application/Services/MatekService.py",
        "Application/Services/CameraService.py",
        "Application/Services/MissionService.py",
    )
    missing = [name for name in required if not (root / name).is_file()]
    if missing:
        raise ValueError("Missing Aligator files: " + ", ".join(missing))
    # Loading Aligator's config_loader executes its startup calculations and can
    # save config.toml. Parse the file directly to keep this inspection read-only.
    with (root / required[0]).open("rb") as stream:
        config = tomllib.load(stream)
    mavlink = config.get("mavlink", {})
    camera = config.get("camera", {})
    return {
        "project_root": str(root),
        "checked": "file layout and TOML only",
        "mavlink_device": mavlink.get("device"),
        "mavlink_baud": mavlink.get("baud"),
        "camera_resolution": camera.get("resolution"),
        # These are proposed endpoints from this add-on's router snippets.
        # Adapt them together with those snippets if the deployment changes ports.
        "host_mavlink_endpoint": "udpin:127.0.0.1:14554",
        "follow_endpoint": "udpin:127.0.0.1:14551",
        "landing_endpoint": "udpin:127.0.0.1:14552",
        "pose_endpoint": "udpin:127.0.0.1:14553",
        # No connection is opened. Sensor and FC checks belong to the bench run.
        "hardware_checked": False,
        "controller_requirement": "ArduCopter with compatible FOLLOW and precision-landing parameters",
        "camera_requirement": "One process per CSI camera; calibrate IMX296 lens and mounting separately",
        "instructions": "integration/aligator/README.md",
    }


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--project", type=Path, default=Path(__file__).resolve().parents[4],
                     help="directory containing Aligator Application/")
    args = cli.parse_args(argv)
    try:
        print(json.dumps(inspect_project(args.project), indent=2, ensure_ascii=False))
    except (OSError, ValueError) as exc:
        print(f"Aligator file inspection failed: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
