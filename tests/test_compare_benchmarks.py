# SPDX-FileCopyrightText: 2026 James Baldwin
# SPDX-License-Identifier: Apache-2.0

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


class BenchmarkValidation(unittest.TestCase):
    def test_comparison(self):
        script = Path(__file__).resolve().parents[1] / "scripts/compare_benchmarks.py"
        with tempfile.TemporaryDirectory() as root:
            base = Path(root) / "base"
            current = Path(root) / "current"
            current.mkdir()

            def check(status, *extra):
                result = subprocess.run([sys.executable, script, "--baseline", base,
                                         "--current", current, *extra], capture_output=True)
                self.assertEqual(result.returncode, status, result.stderr)

            def write(folder, value, unit="ns", name="solve"):
                row = {"name": name, "cpu_time": value, "time_unit": unit}
                (folder / "bench.json").write_text(json.dumps({"benchmarks": [row]}))

            check(1)
            check(1, "--bootstrap")
            write(current, 1000)
            check(1)
            check(0, "--bootstrap")
            base.mkdir()
            check(1, "--bootstrap")
            # The workflow artifact contains results/ alongside environment metadata.
            (base / "results").mkdir()
            write(base / "results", 1, "us")
            check(0)
            check(1, "--threshold", "nan")
            rows = [{"name": "solve", "cpu_time": t, "time_unit": "ns"}
                    for t in (990, 1000, 8000)]
            result = current / "bench.json"
            result.write_text(json.dumps({"benchmarks": rows}))
            check(0)
            rows[0]["error_occurred"] = True
            result.write_text(json.dumps({"benchmarks": rows}))
            check(1)
            result.write_text("invalid json")
            check(1)
            write(current, 1100)
            check(2)
            write(current, 900, name="other")
            check(1)
            for value in (0, -1, float("nan"), float("inf"), "invalid"):
                write(current, value)
                check(1)
            write(current, 1, "unknown")
            check(1)

    @unittest.skipUnless(sys.platform == "linux", "The paired runner requires Linux CPU affinity")
    def test_runner(self):
        script = Path(__file__).resolve().parents[1] / "scripts/run_paired_benchmarks.py"
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root)
            output = directory / "results"
            command = [sys.executable, script, directory, output]
            for name in ("bench_math", "base_bench_math"):
                exe = directory / name
                exe.write_text('#!/bin/sh\necho "$0" >> "$(dirname "$0")/order"\n')
                exe.chmod(0o755)
                run = subprocess.run(command, capture_output=True)
                self.assertEqual(run.returncode, 0 if name.startswith("base_") else 2, run.stderr)
            order = [Path(line).name for line in (directory / "order").read_text().splitlines()]
            pair = ["base_bench_math", "bench_math"]
            self.assertEqual(order, (pair + pair[::-1]) * 2 + pair)
            self.assertNotEqual(subprocess.run(command, capture_output=True).returncode, 0)

    def test_threaded_elapsed_time(self):
        script = Path(__file__).resolve().parents[1] / "scripts/compare_benchmarks.py"
        with tempfile.TemporaryDirectory() as root:
            base, current = (Path(root) / name for name in ("base", "current"))
            for folder, elapsed in ((base, 100), (current, 110)):
                folder.mkdir()
                row = {"name": "bm_threaded_mat_multiply/iterations:5",
                       "cpu_time": 10, "real_time": elapsed, "time_unit": "ns"}
                (folder / "workers.json").write_text(json.dumps({"benchmarks": [row]}))
            run = subprocess.run([sys.executable, script, "--baseline", base, "--current", current],
                                 capture_output=True)
            self.assertEqual(run.returncode, 2, run.stderr)
            self.assertIn(b"real_time", run.stdout)

    def test_paired(self):
        script = Path(__file__).resolve().parents[1] / "scripts/compare_benchmarks.py"
        with tempfile.TemporaryDirectory() as root:
            base, current = (Path(root) / name for name in ("base", "current"))

            def write(folder, index, suite, value):
                dest = folder / str(index) / (suite + ".json")
                dest.parent.mkdir(exist_ok=True, parents=True)
                row = {"name": "multiply", "cpu_time": value, "time_unit": "ns"}
                dest.write_text(json.dumps({"benchmarks": [row]}))

            def check(status, *extra):
                result = subprocess.run([sys.executable, script, "--paired", "--baseline",
                                         base, "--current", current, *extra],
                                        capture_output=True, text=True)
                self.assertEqual(result.returncode, status, result.stderr)
                return result.stdout

            for i in range(5):
                for folder in (base, current):
                    write(folder, i, "simd", 100)
                    write(folder, i, "quaternion", 200)
                write(current, i, "solver", 50)
            check(1, "--bootstrap")
            self.assertIn("New measurement solver/multiply", check(0))
            for i in range(4):
                write(current, i, "simd", 110)
            write(current, 4, "simd", 105)
            self.assertIn("Variable simd/multiply", check(0))
            write(current, 4, "simd", 106)
            self.assertIn("Regression simd/multiply", check(2))
            (current / "4/quaternion.json").unlink()
            check(1)
            for file in (base / "4").glob("*.json"):
                file.unlink()
            check(1)


if __name__ == "__main__":
    unittest.main()
