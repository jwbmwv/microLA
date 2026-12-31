#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 James Baldwin
# SPDX-License-Identifier: Apache-2.0

"""Compare Google Benchmark results in nanoseconds. Exit 1 for invalid data, 2 for regressions."""
import argparse
import json
import math
import re
from pathlib import Path
from statistics import median
import sys

UNITS = {"ns": 1, "us": 1000, "ms": 1000000, "s": 1000000000}


def load_results(path):
    samples = {}
    for source in sorted(Path(path).rglob("*.json")):
        suite = re.sub(r"\.\d+$", "", source.stem)
        rows = json.loads(source.read_text(encoding="utf-8"))["benchmarks"]
        if not isinstance(rows, list) or not rows:
            raise ValueError(f"{source} has no benchmarks")
        usable = False
        for row in rows:
            name = row["name"]
            if not isinstance(name, str) or not name.strip() or row.get("error_occurred") or row.get("skipped"):
                raise ValueError(f"{source} contains an invalid or failed benchmark {name!r}")
            if row.get("run_type") == "aggregate" and row.get("aggregate_name") not in ("median", "mean"):
                continue
            # The benchmark thread waits while manually spawned workers do the work.
            threaded = name.split("/")[0] == "bm_threaded_mat_multiply"
            metric = "real_time" if threaded or "cpu_time" not in row else "cpu_time"
            value = row[metric]
            if type(value) not in (int, float) or value <= 0 or not math.isfinite(value):
                raise ValueError(f"{source} invalid {metric} for {name}")
            ns = float(value) * UNITS[row["time_unit"]]
            if not math.isfinite(ns):
                raise ValueError(f"{source} time overflow for {name}")
            samples.setdefault((suite, name, metric), []).append(ns)
            usable = True
        if not usable:
            raise ValueError(f"No usable measurements in {source}")
    if not samples:
        raise ValueError(f"No usable benchmark data in {path}")
    return {key: median(values) for key, values in samples.items()}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--baseline", required=True, type=Path)
    parser.add_argument("--current", required=True, type=Path)
    parser.add_argument("--threshold", type=float, default=1.05)
    parser.add_argument("--bootstrap", action="store_true", help="Validate current results when no prior artifact exists")
    parser.add_argument("--paired", action="store_true", help="Require five matched rounds in directories 0 through 4")
    args = parser.parse_args()
    try:
        if not math.isfinite(args.threshold) or args.threshold < 1:
            raise ValueError("Threshold must be finite and at least one")
        if args.paired and args.bootstrap:
            raise ValueError("Paired comparisons require a baseline")
        rounds = range(5) if args.paired else [""]
        current = [load_results(args.current / str(i)) for i in rounds]
        if args.bootstrap and not args.baseline.exists():
            print("Validated current results. No baseline available for comparison.")
            return 0
        baseline = [load_results(args.baseline / str(i)) for i in rounds]
        for runs in (current, baseline):
            if any(run.keys() != runs[0].keys() for run in runs):
                raise ValueError("Inconsistent measurements across rounds")
        missing = baseline[0].keys() - current[0].keys()
        if missing:
            raise ValueError(f"Missing current measurements {sorted(missing)}")
    except (OSError, ValueError, TypeError, KeyError, OverflowError, AttributeError) as error:
        print(f"Benchmark validation failed: {error}", file=sys.stderr)
        return 1

    failures = 0
    for key in sorted(current[0].keys() - baseline[0].keys()):
        print(f"New measurement {key[0]}/{key[1]} (no baseline)")
    for key in baseline[0]:
        ratios = [after[key] / before[key] for before, after in zip(baseline, current)]
        ratio = median(ratios)
        if ratio > args.threshold:
            hits = sum(value > args.threshold for value in ratios)
            # Five independent positive differences have one-sided sign-test p=1/32.
            confirmed = hits == len(ratios)
            failures += int(confirmed)
            status = "Regression" if confirmed else "Variable"
            print(f"{status} {key[0]}/{key[1]} {key[2]} {ratio:.3f}x "
                  f"({hits}/{len(ratios)} above threshold)")
    print(f"Compared {len(baseline[0])} measurements. Found {failures} regressions.")
    return 2 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
