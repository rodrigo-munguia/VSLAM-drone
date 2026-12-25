#!/usr/bin/env python3
"""Compare two numerical_equiv dumps (B0 vs B1)."""
from __future__ import annotations

import csv
import math
import sys
from pathlib import Path


def load(path: Path) -> dict[str, list[float]]:
    out: dict[str, list[float]] = {}
    with path.open() as f:
        for i, line in enumerate(f):
            if i == 0:
                continue
            parts = line.strip().split(",")
            if len(parts) < 4:
                continue
            name = parts[0]
            data = [float(x) for x in parts[3:]]
            out[name] = data
    return out


def main() -> int:
    if len(sys.argv) < 4:
        print(
            f"usage: {sys.argv[0]} b0.csv b1.csv out.csv",
            file=sys.stderr,
        )
        return 2
    b0 = load(Path(sys.argv[1]))
    b1 = load(Path(sys.argv[2]))
    out = Path(sys.argv[3])
    names = sorted(set(b0) & set(b1))
    rows = []
    # Tolerances: relative for large mats; absolute for tiny
    abs_tol = 1e-9
    rel_tol = 1e-10
    fail = 0
    for name in names:
        a, b = b0[name], b1[name]
        if len(a) != len(b):
            rows.append((name, "LEN_MISMATCH", len(a), len(b), "", "", "FAIL"))
            fail += 1
            continue
        max_abs = 0.0
        max_rel = 0.0
        for x, y in zip(a, b):
            d = abs(x - y)
            max_abs = max(max_abs, d)
            denom = max(abs(x), abs(y), 1e-30)
            max_rel = max(max_rel, d / denom)
        ok = max_abs <= abs_tol or max_rel <= rel_tol
        # Looser for inv/P of large systems
        if "P" in name or "Si" in name or "S" in name or "K" in name:
            ok = max_abs <= 1e-6 or max_rel <= 1e-8
        status = "PASS" if ok else "FAIL"
        if not ok:
            fail += 1
        rows.append((name, max_abs, max_rel, "", "", "", status))

    with out.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(
            ["name", "max_abs_diff", "max_rel_diff", "extra1", "extra2", "extra3", "status"]
        )
        for r in rows:
            w.writerow(r)
    print(f"compared {len(names)} arrays; fails={fail}; wrote {out}")
    return 0 if fail == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
