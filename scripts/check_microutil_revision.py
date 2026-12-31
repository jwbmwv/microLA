#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 James Baldwin
# SPDX-License-Identifier: Apache-2.0

"""Verify the microUtil revisions in build integrations and examples."""

from pathlib import Path
import re
import sys

root = Path(__file__).resolve().parents[1]
expected = (root / ".github/microutil-revision").read_text(encoding="utf-8").strip()
if not re.fullmatch(r"[a-f0-9]{40}", expected):
    sys.exit("Expected a full Git commit in .github/microutil-revision")

west_revision = r"(?m)^\s*- name: microUtil\s*\n(?:(?!\s*- name:)[^\n]*\n)*?\s+revision:\s*(\S+)"
checks = {
    "west.yml": [west_revision],
    "zephyr/west.yml": [west_revision],
    "README.md": [west_revision],
    "zephyr/README.md": [west_revision],
    "docs/TROUBLESHOOTING.md": [west_revision],
    "QUICKSTART.md": [west_revision, r"(?mi)^\s*GIT_REPOSITORY[^\n]*?/microUtil\.git\s*\n\s*GIT_TAG\s+(\S+)"],
    "packaging/conan/microutil/conanfile.py": [r"/microUtil/archive/([^/]+)\.tar\.gz"],
    "packaging/vcpkg/microutil/portfile.cmake": [r"(?m)^\s*REF\s+(\S+)"],
}
failed = False
for path, patterns in checks.items():
    source = (root / path).read_text(encoding="utf-8")
    for pattern in patterns:
        matches = re.findall(pattern, source, re.IGNORECASE)
        if matches != [expected]:
            print(f"{path} expected {expected}, found {matches}", file=sys.stderr)
            failed = True
sys.exit(1 if failed else 0)
