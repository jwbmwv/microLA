# SPDX-FileCopyrightText: 2026 James Baldwin
# SPDX-License-Identifier: Apache-2.0

import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


class TargetBudgets(unittest.TestCase):
    def test_budget_gate(self):
        script = Path(__file__).resolve().parents[1] / "scripts/check_target_budgets.py"
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root)
            report = directory / "microla-target-resource-report.txt"
            runtime = directory / "measurements.txt"

            def check(status, cpu="m3"):
                result = subprocess.run([sys.executable, script, cpu, root], capture_output=True)
                self.assertEqual(result.returncode, status, (result.stdout, result.stderr))

            def size(text):
                return f"   {text}\t296\t33088\t{text+33384}\tfe00\tfile with spaces\n"

            def stack(frame, kind="static"):
                return f"Compiler stack-usage reports\nfile:1:2:fn\t{frame}\t{kind}\n"

            report.write_text(size(20184) + stack(1408))
            check(0, "m0plus")
            check(1)
            probes = "".join(f"{key} stack_watermark_bytes={value} simulated_ticks=42\n"
                             for key, value in (("mahony", 1536), ("mekf", 3584), ("cholesky_8_rhs", 448)))
            runtime.write_text(size(33496) + probes)
            check(0)
            check(2, "m4f")
            runtime.write_text(size(33497) + probes)
            check(2)
            runtime.write_text(size(33496) + probes.replace("3584", "3585"))
            check(2)
            runtime.write_text(size(33496) + probes.replace("mahony", "missing"))
            check(1)
            report.write_text(size(20185) + stack(1))
            check(2, "m0plus")
            report.write_text(size(1) + stack(1409))
            check(2, "m0plus")
            report.write_text(size(1) + stack(128, "dynamic"))
            check(1, "m0plus")
            report.write_text(size(1))
            check(1, "m0plus")


if __name__ == "__main__":
    unittest.main()
