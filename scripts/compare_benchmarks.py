#!/usr/bin/env python3
"""Compare Google Benchmark results in nanoseconds. Exit 1 for invalid data, 2 for regressions."""
import argparse
import json
import math
from pathlib import Path
from statistics import median
import sys

UNITS = {"ns": 1, "us": 1000, "ms": 1000000, "s": 1000000000}


def load_results(path):
    samples = {}
    for source in sorted(Path(path).rglob("*.json")):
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
            metric = "cpu_time" if "cpu_time" in row else "real_time"
            value = row[metric]
            if type(value) not in (int, float) or value <= 0 or not math.isfinite(value):
                raise ValueError(f"{source} invalid {metric} for {name}")
            ns = float(value) * UNITS[row["time_unit"]]
            if not math.isfinite(ns):
                raise ValueError(f"{source} time overflow for {name}")
            samples.setdefault((name, metric), []).append(ns)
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
    args = parser.parse_args()
    try:
        if not math.isfinite(args.threshold) or args.threshold < 1:
            raise ValueError("Threshold must be finite and at least one")
        current = load_results(args.current)
        if args.bootstrap and not args.baseline.exists():
            print("Validated current results. No baseline available for comparison.")
            return 0
        baseline = load_results(args.baseline)
        missing = baseline.keys() - current.keys()
        if missing:
            raise ValueError(f"Missing current measurements {sorted(missing)}")
    except (OSError, ValueError, TypeError, KeyError, OverflowError, AttributeError) as error:
        print(f"Benchmark validation failed: {error}", file=sys.stderr)
        return 1

    failures = 0
    for key, previous in baseline.items():
        ratio = current[key] / previous
        if ratio > args.threshold:
            failures += 1
            print(f"{key[0]} {key[1]} increased from {previous:g} to {current[key]:g} ns ({ratio:.3f}x)")
    print(f"Compared {len(baseline)} measurements. Found {failures} regressions.")
    return 2 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
