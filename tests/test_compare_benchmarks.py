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


if __name__ == "__main__":
    unittest.main()
