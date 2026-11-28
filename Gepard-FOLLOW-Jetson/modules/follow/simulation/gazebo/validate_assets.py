#!/usr/bin/env python3
"""Basic XML/resource check; Gazebo startup performs actual SDF/plugin validation."""
from __future__ import annotations

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET


def main():
    scene_dir = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plugin-repo", type=Path,
                        default=scene_dir.parents[1] / ".sitl/ardupilot_gazebo")
    args = parser.parse_args()
    resources = (scene_dir / "models", args.plugin_repo / "models")
    pending = [scene_dir / "gepard_follow.sdf"]
    checked = set()
    while pending:
        path = pending.pop().resolve()
        if path in checked:
            continue
        if not path.is_file():
            raise SystemExit(f"Missing model file: {path}")
        try:
            root = ET.parse(path).getroot()
        except ET.ParseError as exc:
            raise SystemExit(f"Invalid XML in {path}: {exc}") from exc
        if root.tag != "sdf":
            raise SystemExit(f"Expected <sdf> root in {path}")
        checked.add(path)
        for uri in root.iter("uri"):
            text = (uri.text or "").strip()
            if not text.startswith("model://"):
                raise SystemExit(f"Unsupported external asset URI in {path}: {text}")
            relative = text[len("model://"):]
            asset = next((base / relative for base in resources
                          if (base / relative).exists()), None)
            if asset is None:
                raise SystemExit(f"Missing model resource in {path}: {text}")
            if asset.is_dir():
                pending.append(asset / "model.sdf")
    print(f"XML parsed and local model/mesh paths found: {len(checked)} SDF files.")
    print("This is a basic resource check. Gazebo startup validates SDF, plugins and rendering.")


if __name__ == "__main__":
    main()
