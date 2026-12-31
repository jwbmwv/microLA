#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 James Baldwin
# SPDX-License-Identifier: Apache-2.0

"""Enforce byte budgets for the Cortex-M smoke object and linked probe."""
import argparse
from pathlib import Path
import re
import sys

# Object text + data, largest static frame, and linked probe text + data.
LIMITS = {
    "m0plus": (20480, 1408, None),
    "m3": (20480, 1408, 33792),
    "m4f": (21504, 1408, 30720),
    "m7f": (21504, 1408, 30720),
}
WATERMARKS = {"mahony": 1536, "mekf": 3584, "cholesky_8_rhs": 448}


def payload(report):
    # GNU size in Berkeley format. Exclude BSS, including the painted stack.
    sizes = re.findall(r"^[ ]*(\d+)\s+(\d+)\s+\d+\s+\d+\s+[a-fA-F0-9]+\s+.+$", report, re.M)
    if not sizes or any(int(text) == 0 for text, _ in sizes):
        raise ValueError("Missing or invalid GNU size output")
    return sum(int(text) + int(data) for text, data in sizes)


def measurements(cpu, report, runtime):
    obj, frame, flash = LIMITS[cpu]
    frames = []
    for line in report.partition("Compiler stack-usage reports")[2].splitlines():
        if "\t" in line:
            _, size, kind = line.rsplit("\t", 2)
            if kind not in ("static", "dynamic,bounded"):
                raise ValueError(f"Unbounded frame or malformed stack report: {line}")
            frames.append(int(size))
    if not frames or max(frames) <= 0:
        raise ValueError("Missing stack information")
    yield "object payload", payload(report), obj
    yield "largest compiler frame", max(frames), frame
    if flash is None:
        return
    yield "linked flash payload", payload(runtime), flash
    for name, limit in WATERMARKS.items():
        matches = re.findall(rf"^{name} stack_watermark_bytes=(\d+) simulated_ticks=([1-9]\d*)$", runtime, re.M)
        if len(matches) != 1 or int(matches[0][0]) == 0:
            raise ValueError(f"Missing or invalid probe measurement for {name}")
        yield name + " watermark", int(matches[0][0]), limit


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("cpu", choices=LIMITS)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    try:
        report = (args.directory / "microla-target-resource-report.txt").read_text()
        runtime = (args.directory / "measurements.txt").read_text() if LIMITS[args.cpu][2] else ""
        exceeded = False
        for name, value, limit in measurements(args.cpu, report, runtime):
            print(f"{args.cpu} {name} {value}/{limit} bytes" + (" OVER BUDGET" if value > limit else ""))
            exceeded |= value > limit
        return 2 if exceeded else 0
    except (ValueError, OSError) as error:
        print(f"Resource validation failed: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
