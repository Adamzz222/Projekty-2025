#!/usr/bin/env python3
"""Create a reproducible addon ZIP; never include runtimes, aircraft logs or models."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import zipfile

ROOT = Path(__file__).resolve().parents[1]
SKIP = {".venv", ".sitl", "test-results", "logs", "__pycache__", ".git", "dist"}


def package(output):
    output = Path(output).resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    files = []
    # Prune runtimes before stat/traversal: a WSL venv can contain symlinks that
    # Windows cannot dereference, and neither platform should scan them here.
    for directory, subdirs, names in os.walk(ROOT, followlinks=False):
        subdirs[:] = [name for name in subdirs if name not in SKIP]
        for name in names:
            path = Path(directory) / name
            if path.suffix not in (".pyc", ".zip") and path.resolve() != output:
                files.append(path)
    files.sort()
    # Fail before writing an archive that a colleague cannot extract on Windows.
    reserved = {"CON", "PRN", "AUX", "NUL", *(f"COM{i}" for i in range(1, 10)),
                *(f"LPT{i}" for i in range(1, 10))}
    for path in files:
        for part in path.relative_to(ROOT).parts:
            if (any(ord(char) < 32 or char in '<>:"\\|?*' for char in part)
                    or part.endswith((" ", ".")) or part.split(".")[0].upper() in reserved):
                raise ValueError(f"Filename is not portable to Windows: {path.relative_to(ROOT)}")
    manifest = {}
    with zipfile.ZipFile(output, "w", zipfile.ZIP_DEFLATED) as archive:
        for path in files:
            name = "modules/follow/" + path.relative_to(ROOT).as_posix()
            data = path.read_bytes()
            item = zipfile.ZipInfo(name, (2026, 10, 11, 0, 0, 0))
            item.compress_type = zipfile.ZIP_DEFLATED
            item.external_attr = 0o644 << 16
            archive.writestr(item, data)
            manifest[name] = hashlib.sha256(data).hexdigest()
        item = zipfile.ZipInfo("modules/follow/MANIFEST.sha256.json", (2026, 10, 11, 0, 0, 0))
        item.compress_type = zipfile.ZIP_DEFLATED
        item.external_attr = 0o644 << 16
        archive.writestr(item, json.dumps(manifest, indent=2))
    with zipfile.ZipFile(output) as archive:
        if archive.testzip() is not None:
            raise RuntimeError("ZIP verification failed")
        saved = json.loads(archive.read("modules/follow/MANIFEST.sha256.json"))
        if set(saved) != set(archive.namelist()) - {"modules/follow/MANIFEST.sha256.json"}:
            raise RuntimeError("Manifest membership mismatch")
        for name, expected in saved.items():
            if hashlib.sha256(archive.read(name)).hexdigest() != expected:
                raise RuntimeError(f"Manifest hash mismatch: {name}")
    print(json.dumps({"archive": str(output), "files": len(files), "bytes": output.stat().st_size,
                      "sha256": hashlib.sha256(output.read_bytes()).hexdigest()}, indent=2))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", required=True)
    package(p.parse_args().output)
