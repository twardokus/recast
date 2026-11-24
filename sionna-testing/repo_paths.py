# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Shared path discovery for the sionna-testing scripts.

Everything is resolved relative to the repository root, or discovered on the
system at runtime, so the scripts work from any checkout location. Each lookup
can be overridden with an environment variable:

    CVDT_APP       path to the built digital-twin `app` executable
    SIONNA_PYTHON  Python interpreter that has Sionna installed
    SUMO_HOME      SUMO installation root (standard SUMO convention)
"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]


def display_path(path: Path) -> str:
    """Return `path` relative to the repository root when it lies inside it."""
    resolved = Path(path).resolve()
    try:
        return str(resolved.relative_to(REPO_ROOT))
    except ValueError:
        return str(resolved)


def relative_to_file(path: Path, anchor_file: Path) -> str:
    """Return `path` relative to the directory containing `anchor_file`.

    SUMO resolves relative paths in a configuration file against that file's
    directory, so this keeps generated configs relocatable.
    """
    return os.path.relpath(Path(path).resolve(), Path(anchor_file).resolve().parent)


def app_executable() -> Path:
    """Locate the built `app` executable."""
    override = os.environ.get("CVDT_APP")
    if override:
        return Path(override)

    build_dirs = sorted(REPO_ROOT.glob("cmake-build-*")) + [REPO_ROOT / "build"]
    for build_dir in build_dirs:
        for candidate in (build_dir / "app", build_dir / "app" / "app"):
            if candidate.is_file() and os.access(candidate, os.X_OK):
                return candidate

    raise SystemExit(
        "Could not find the built `app` executable. Build it with "
        "`cmake -S . -B build && cmake --build build --target app`, "
        "or set CVDT_APP to its path."
    )


def sionna_python() -> str:
    """Return a Python interpreter that has Sionna installed."""
    override = os.environ.get("SIONNA_PYTHON")
    if override:
        return override

    for venv in (REPO_ROOT / ".sionnaenv", REPO_ROOT / ".venv"):
        for candidate in (venv / "bin" / "python", venv / "Scripts" / "python.exe"):
            if candidate.exists():
                return str(candidate)

    return sys.executable


def sionna_scenes_dir() -> Path:
    """Return the directory of example scenes bundled with Sionna RT."""
    probe = "import pathlib, sionna.rt; print(pathlib.Path(sionna.rt.__file__).parent / 'scenes')"
    result = subprocess.run(
        [sionna_python(), "-c", probe],
        check=True,
        capture_output=True,
        text=True,
    )
    return Path(result.stdout.strip())


def sumo_binary(name: str = "sumo") -> str:
    """Locate a SUMO tool (sumo, netconvert, ...) on PATH or under SUMO_HOME."""
    found = shutil.which(name)
    if found:
        return found

    sumo_home = os.environ.get("SUMO_HOME")
    if sumo_home:
        candidate = Path(sumo_home) / "bin" / name
        if candidate.exists():
            return str(candidate)

    raise SystemExit(f"Could not find `{name}`. Add SUMO's bin directory to PATH or set SUMO_HOME.")


def sumo_tool(script: str) -> Path:
    """Locate a script from SUMO's `tools` directory (e.g. osmGet.py)."""
    roots = []
    sumo_home = os.environ.get("SUMO_HOME")
    if sumo_home:
        roots.append(Path(sumo_home))

    sumo = shutil.which("sumo")
    if sumo:
        prefix = Path(sumo).resolve().parent.parent
        roots.extend([prefix, prefix / "share" / "sumo"])

    roots.extend([Path("/usr/share/sumo"), Path("/usr/local/share/sumo")])

    for root in roots:
        candidate = root / "tools" / script
        if candidate.exists():
            return candidate

    raise SystemExit(f"Could not find SUMO tool `{script}`. Set SUMO_HOME to your SUMO installation.")
