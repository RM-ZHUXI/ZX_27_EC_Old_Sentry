#!/usr/bin/env python3
"""Check AAA_SENTRY_LOW CMake prerequisites without changing the machine."""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
from pathlib import Path
import shutil
import subprocess
import sys


@dataclass(frozen=True)
class Tool:
    command: str
    description: str
    required: bool = True
    version_args: tuple[str, ...] = ("--version",)


# CMake migration: every required entry participates in configure, build,
# artifact generation, or the documented ELF/parity validation path.
TOOLS = (
    Tool("cmake", "CMake configure and build driver"),
    Tool("ninja", "Ninja build tool"),
    Tool("arm-none-eabi-gcc", "GNU Arm C compiler"),
    Tool("arm-none-eabi-g++", "GNU Arm C++ compiler"),
    Tool("arm-none-eabi-objcopy", "GNU Arm firmware converter"),
    Tool("arm-none-eabi-size", "GNU Arm size reporter"),
    Tool("arm-none-eabi-nm", "GNU Arm symbol inspector"),
    Tool("arm-none-eabi-readelf", "GNU Arm ELF inspector"),
    Tool("arm-none-eabi-objdump", "GNU Arm object inspector", required=False),
)


def read_version(executable: str, version_args: tuple[str, ...]) -> str:
    try:
        result = subprocess.run(
            [executable, *version_args],
            capture_output=True,
            text=True,
            errors="replace",
            timeout=5,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired):
        return ""
    output = result.stdout or result.stderr
    return next((line.strip() for line in output.splitlines() if line.strip()), "")


def check_tool(tool: Tool) -> dict[str, object]:
    executable = shutil.which(tool.command)
    return {
        **asdict(tool),
        "found": executable is not None,
        "path": str(Path(executable).resolve()) if executable else "",
        "version": read_version(executable, tool.version_args) if executable else "",
    }


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true", help="emit JSON")
    return parser.parse_args()


def main() -> int:
    args = parse_arguments()
    results = [check_tool(tool) for tool in TOOLS]
    missing_required = [result for result in results if result["required"] and not result["found"]]
    missing_optional = [result for result in results if not result["required"] and not result["found"]]
    report = {
        "python": {"path": str(Path(sys.executable).resolve()), "version": sys.version.split()[0]},
        "tools": results,
        "summary": {
            "missing_required": len(missing_required),
            "missing_optional": len(missing_optional),
            "status": "ready" if not missing_required else "missing_required_tools",
        },
    }

    if args.json:
        print(json.dumps(report, indent=2, ensure_ascii=False))
    else:
        print(f"python: found: {report['python']['version']}")
        print(f"path: {report['python']['path']}")
        for result in results:
            level = "required" if result["required"] else "optional"
            state = "found" if result["found"] else "missing"
            version = f": {result['version']}" if result["version"] else ""
            print(f"{result['command']}: {state}: {level}{version}")
            if result["path"]:
                print(f"path: {result['path']}")
        print(f"missing required: {len(missing_required)}")
        print(f"missing optional: {len(missing_optional)}")
        print(f"status: {report['summary']['status']}")
        if missing_required:
            print("next action: install only after explicit authorization, or use generation-only mode")

    return 0 if not missing_required else 1


if __name__ == "__main__":
    raise SystemExit(main())
