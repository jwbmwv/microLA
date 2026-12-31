#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 James Baldwin
# SPDX-License-Identifier: Apache-2.0

"""Compare microLA against integer arithmetic, rounding only final quotients."""

import math
import random
import subprocess
import sys


def norm(v):
    return max(map(abs, v))


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def reference(rows):
    (a, b, c, _), (_, d, e, _), (_, _, f, _) = rows
    adj = (
        (d * f - e * e, c * e - b * f, b * e - c * d),
        (c * e - b * f, a * f - c * c, b * c - a * e),
        (b * e - c * d, b * c - a * e, a * d - b * b),
    )
    det = dot(adj[0], rows[0][:3])
    if not det:
        return None
    size = max(sum(map(abs, row[:3])) for row in rows)
    cond = abs(det) / (size * max(sum(map(abs, row)) for row in adj))
    rhs = [row[3] for row in rows]
    return [dot(row, rhs) / det for row in adj], cond, size


def cases():
    rng = random.Random(314159)
    count = 0
    while count < 10000:
        a, b, c, d, e, f, g, h, i = rng.choices(range(-20, 21), k=9)
        if count % 4 == 0:
            a = d = f = 0
        rows = [[a, b, c, g], [b, d, e, h], [c, e, f, i]]
        ref = reference(rows)
        if not ref or ref[1] < 0.01 or not norm(ref[0]):
            continue
        rows.extend(rng.choices(range(-20, 21), k=4) for _ in range(2))
        cols = list(zip(*rows))
        fit = reference([[dot(x, y) for y in cols] for x in cols[:3]])[0]
        if not norm(fit):
            continue
        yield rows, ref, fit
        count += 1


def metrics(case, values):
    rows, (exact, cond, size), fit = case
    rhs = norm([row[3] for row in rows[:3]])

    def error(x, target):
        return norm([u - v for u, v in zip(x, target)]) / norm(target)

    def backward(x):
        residual = [
            math.fsum([row[3]] + [-v * w for v, w in zip(row[:3], x)])
            for row in rows[:3]
        ]
        return norm(residual) / (size * norm(x) + rhs)

    x, y, z, ls = (values[i : i + 3] for i in range(0, 12, 3))
    return (
        error(x, exact),
        error(y, exact),
        error(z, exact),
        error(ls, fit),
        abs(values[12] / cond - 1),
        max(map(backward, (x, y, z))),
        abs(backward(z) - values[13]),
        backward(z) - backward(x),
    )


def main(driver):
    data = list(cases())
    inputs = [
        " ".join(str(math.ldexp(v, (-60, 0, 60)[i % 3])) for row in rows for v in row)
        for i, (rows, _, _) in enumerate(data)
    ]
    run = subprocess.run(
        [driver], input="\n".join(inputs) + "\n", text=True, stdout=subprocess.PIPE
    )
    lines = run.stdout.splitlines()
    if run.returncode or len(lines) != 2 * len(data):
        sys.exit(f"Driver failed after {len(lines)} results")
    names = ("LU", "LDLT", "refined", "QR", "rcond", "backward", "report", "increase")
    for offset, precision in enumerate(("float", "double")):
        eps = 2 ** (-23 if not offset else -52)
        limits = (
            (2, 2, 2, 2, 2, 2, 1, 1) if not offset else (64, 96, 32, 384, 64, 6, 1, 1)
        )
        peaks = [0.0] * len(names)
        for i, case in enumerate(data):
            values = list(map(float, lines[2 * i + offset].split()))
            if len(values) != 14 or not all(map(math.isfinite, values)):
                sys.exit(f"Invalid {precision} result at case {i}")
            for j, value in enumerate(metrics(case, values)):
                if not value <= limits[j] * eps:
                    sys.exit(
                        f"{precision} case {i} {names[j]} {value / eps:g} eps "
                        f"exceeds {limits[j]} eps. Input {inputs[i]}"
                    )
                peaks[j] = max(peaks[j], value / eps)
        print(
            precision,
            len(data),
            "cases, maxima in epsilon units",
            dict(zip(names, map(lambda p: round(p, 4), peaks))),
        )


if __name__ == "__main__":
    main(sys.argv[1])
