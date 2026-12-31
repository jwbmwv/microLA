#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 James Baldwin
# SPDX-License-Identifier: Apache-2.0

"""Run interleaved Google Benchmark suites on the same Linux runner."""
import argparse
import math
import os
from pathlib import Path
import subprocess


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("binaries", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--min-time", type=float, default=0.1)
    args = parser.parse_args()
    if not math.isfinite(args.min_time) or args.min_time <= 0:
        parser.error("--min-time must be finite and positive")
    binaries = {p.name for p in args.binaries.iterdir() if p.is_file() and os.access(p, os.X_OK)}
    suites = sorted(name for name in binaries if name.startswith("bench_"))
    references = {name.removeprefix("base_") for name in binaries if name.startswith("base_bench_")}
    if not suites or set(suites) != references:
        parser.error("Build both revisions with -DMICROLA_BASELINE_INCLUDE before running")
    if any((args.output / side).exists() for side in ("baseline", "current")):
        parser.error("Choose a fresh results directory")
    cpu = min(os.sched_getaffinity(0))
    for index in range(5):
        order = [("baseline", "base_"), ("current", "")]
        if index % 2:
            order.reverse()
        for side, _ in order:
            (args.output / side / str(index)).mkdir(parents=True)
        for suite in suites:
            # Keep worker threads free to run concurrently.
            affinity = [] if suite == "bench_memory_threaded" else ["taskset", "-c", str(cpu)]
            for side, prefix in order:
                dest = args.output / side / str(index) / (suite + ".json")
                print(f"Round {index + 1} {side} {suite}", flush=True)
                subprocess.run([*affinity, args.binaries / (prefix + suite),
                                f"--benchmark_min_time={args.min_time}s",
                                f"--benchmark_out={dest}", "--benchmark_out_format=json"],
                               check=True, stdout=subprocess.DEVNULL)


if __name__ == "__main__":
    main()
