#!/usr/bin/env python3
"""Verify B1 rectangle corner sequence perimeter = 500 m."""
from __future__ import annotations

import argparse
import math
from pathlib import Path


def parse_pointa(path: Path) -> list[tuple[float, float]]:
    enu = []
    for line in path.read_text().splitlines():
        line = line.split("#", 1)[0].strip()
        if not line.startswith("pointa,"):
            continue
        mx, my, _mz, _y = map(float, line.split(",")[1:5])
        enu.append((mx, -my))  # east, north
    return enu


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--plan", type=Path, required=True)
    args = ap.parse_args()
    wps = parse_pointa(args.plan)
    # Perimeter: closed tour through all pointa vertices (includes return leg).
    rect = wps
    perim = 0.0
    for i in range(len(rect)):
        a = rect[i - 1]
        b = rect[i]
        perim += math.hypot(b[0] - a[0], b[1] - a[1])
    print(f"waypoints={len(wps)} rectangle_vertices={len(rect)} perimeter_m={perim:.3f}")
    return 0 if abs(perim - 500.0) < 1.0 else 1


if __name__ == "__main__":
    raise SystemExit(main())