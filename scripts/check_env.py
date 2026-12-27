"""Environment probe for EdgeAgent-Sim (Windows, WSL2 Ubuntu, Linux, Jetson)."""

from __future__ import annotations

import importlib
import importlib.metadata
import json
import platform
import shutil
import subprocess
import sys
from typing import Any

_DIST_NAMES = {
    "PIL": "Pillow",
    "yaml": "PyYAML",
    "cv2": "opencv-python",
}


def _decode_output(raw: bytes) -> str:
    if b"\x00" in raw:
        return raw.decode("utf-16-le", errors="replace").replace("\ufeff", "")
    return raw.decode("utf-8", errors="replace")


def _run_version(cmd: list[str]) -> str | None:
    exe = shutil.which(cmd[0])
    if exe is None:
        return None
    try:
        proc = subprocess.run(cmd, capture_output=True, timeout=5, check=False)
        text = _decode_output(proc.stdout or proc.stderr).strip()
        output = [line.strip() for line in text.splitlines() if line.strip()]
        return output[0] if output else f"found at {exe}"
    except (OSError, subprocess.SubprocessError):
        return f"found at {exe}"


def _check_python_pkg(pkg: str) -> dict[str, Any]:
    try:
        importlib.import_module(pkg)
        dist = _DIST_NAMES.get(pkg, pkg)
        try:
            ver = importlib.metadata.version(dist)
        except importlib.metadata.PackageNotFoundError:
            ver = "unknown"
        return {"available": True, "version": ver}
    except ImportError:
        return {"available": False, "version": None}


def collect_environment() -> dict[str, Any]:
    """Gather OS, Python, robotics, ML, and RTL simulation tool status."""
    cli_tools = {
        "iverilog": _run_version(["iverilog", "-V"]),
        "vvp": _run_version(["vvp", "-V"]),
        "verilator": _run_version(["verilator", "--version"]),
        "gtkwave": _run_version(["gtkwave", "--version"]),
        "ros2": _run_version(["ros2", "--help"]),
        "gz": _run_version(["gz", "sim", "--version"]),
        "nvidia-smi": _run_version(["nvidia-smi", "--query-gpu=name,memory.total", "--format=csv,noheader"]),
        "wsl": _run_version(["wsl", "--status"]),
        "ffmpeg": _run_version(["ffmpeg", "-version"]),
        "git": _run_version(["git", "--version"]),
    }

    py_pkgs = {
        name: _check_python_pkg(name)
        for name in [
            "numpy",
            "PIL",
            "yaml",
            "pydantic",
            "jsonschema",
            "cv2",
            "torch",
            "ultralytics",
            "transformers",
            "mcp",
            "rclpy",
            "matplotlib",
        ]
    }

    return {
        "platform": platform.platform(),
        "python": sys.version.split()[0],
        "cli_tools": cli_tools,
        "python_packages": py_pkgs,
        "ready_for_pure_sim": all(py_pkgs[k]["available"] for k in ("numpy", "PIL", "yaml", "pydantic", "jsonschema")),
        "ready_for_rtl_sim": cli_tools["iverilog"] is not None and cli_tools["vvp"] is not None,
        "ready_for_ros2_gazebo": cli_tools["ros2"] is not None and py_pkgs["rclpy"]["available"],
    }


def main() -> None:
    report = collect_environment()
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
