#!/usr/bin/env python3
"""Build a tiny ABI around the original Gepard camera geometry, without edits.

Requires a C++17 compiler, pkg-config and libopencv-dev in Linux/WSL. Sources
are read directly from the enclosing Gepard checkout, so an addon ZIP has no
copied/forked geometry implementation.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys

MODULE_ROOT = Path(__file__).resolve().parents[1]


def build_geometry(gepard_root: Path | None = None, output_dir: Path | None = None) -> Path:
    root = Path(gepard_root or MODULE_ROOT.parents[1]).resolve()
    destination = Path(output_dir or MODULE_ROOT / ".sitl/vision").resolve()
    if sys.platform != "linux":
        raise RuntimeError("Vision geometry is built in Linux/WSL; run the Gazebo launcher in Ubuntu")
    files = [MODULE_ROOT / "gepard_vision/native/geometry_bridge.cpp",
             root / "src/core/geom.cpp", root / "src/core/geo.cpp",
             root / "src/core/geo.hpp", root / "include/gepard/geom.hpp",
             root / "include/gepard/types.hpp"]
    for source in files:
        if not source.is_file():
            raise FileNotFoundError(f"Existing Gepard source required: {source}. Place modules/follow in a Gepard checkout.")
    compiler = shutil.which("g++")
    pkg_config = shutil.which("pkg-config")
    if not compiler or not pkg_config:
        raise RuntimeError("Install g++ pkg-config libopencv-dev in Ubuntu to build Gepard geometry")
    flags = shlex.split(subprocess.check_output([pkg_config, "--cflags", "opencv4"], text=True))
    compiler_version = subprocess.check_output([compiler, "--version"], text=True).splitlines()[0]
    hashes = {str(path.relative_to(root)) if path.is_relative_to(root) else str(path):
              hashlib.sha256(path.read_bytes()).hexdigest() for path in files}
    fingerprint = hashlib.sha256(json.dumps({"sources": hashes, "flags": flags,
        "compiler": compiler_version, "build_flags": "-std=c++17 -O2 -shared -fPIC -lopencv_core"},
        sort_keys=True).encode()).hexdigest()
    destination.mkdir(parents=True, exist_ok=True)
    library = destination / f"libgepard_geometry_{fingerprint[:16]}.so"
    manifest = library.with_suffix(".json")
    if library.is_file() and manifest.is_file():
        saved = json.loads(manifest.read_text(encoding="utf-8"))
        if saved.get("fingerprint") == fingerprint and saved.get("library_sha256") == hashlib.sha256(library.read_bytes()).hexdigest():
            return library
    temporary = destination / f".{library.name}.{os.getpid()}.tmp"
    command = [compiler, "-std=c++17", "-O2", "-shared", "-fPIC",
               "-I", str(root / "include"), "-I", str(root / "src"), *flags,
               *(str(p) for p in files[:3]), "-lopencv_core", "-o", str(temporary)]
    result = subprocess.run(command, capture_output=True, text=True)
    if result.returncode:
        temporary.unlink(missing_ok=True)
        raise RuntimeError(f"Gepard geometry compilation failed:\n{result.stderr}")
    temporary.replace(library)
    manifest.write_text(json.dumps({"fingerprint": fingerprint, "sources": hashes,
        "library_sha256": hashlib.sha256(library.read_bytes()).hexdigest(),
        "compiler": compiler_version, "command": command}, indent=2), encoding="utf-8")
    return library


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gepard-root", type=Path)
    parser.add_argument("--output-dir", type=Path)
    args = parser.parse_args()
    print(build_geometry(args.gepard_root, args.output_dir))
