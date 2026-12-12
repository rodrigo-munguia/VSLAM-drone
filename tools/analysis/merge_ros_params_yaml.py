#!/usr/bin/env python3
"""Deep-merge ROS2 parameter YAML files (top-level node keys). Used for experiment overlays."""
from __future__ import annotations

import argparse
from pathlib import Path

import yaml


def deep_merge(a: dict, b: dict) -> dict:
    out = dict(a)
    for k, v in b.items():
        if k in out and isinstance(out[k], dict) and isinstance(v, dict):
            out[k] = deep_merge(out[k], v)
        else:
            out[k] = v
    return out


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("base", type=Path)
    ap.add_argument("overlay", type=Path)
    ap.add_argument("-o", "--out", type=Path, required=True)
    args = ap.parse_args()
    base = yaml.safe_load(args.base.read_text()) or {}
    overlay = yaml.safe_load(args.overlay.read_text()) or {}
    merged = deep_merge(base, overlay)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(yaml.safe_dump(merged, sort_keys=False, default_flow_style=False))
    print(args.out)


if __name__ == "__main__":
    main()