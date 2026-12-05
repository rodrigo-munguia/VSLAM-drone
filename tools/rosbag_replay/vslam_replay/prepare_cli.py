#!/usr/bin/env python3
"""CLI for explicit dataset preparation."""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

from vslam_replay.dataset_prepare import prepare_dataset


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Prepare rosbag for acquisition-timeline playback")
    parser.add_argument("--bag", required=True, help="Source bag directory")
    parser.add_argument("--config", required=True, help="Replay operator YAML")
    parser.add_argument("--output-bag", required=True, help="Output bag directory (must not exist)")
    parser.add_argument(
        "--force",
        action="store_true",
        help="Remove existing output directory if present",
    )
    args = parser.parse_args(argv)
    try:
        result = prepare_dataset(
            args.bag,
            Path(args.config),
            args.output_bag,
            force=args.force,
        )
        if result.error:
            print(f"ERROR: {result.error}", file=sys.stderr)
        if result.report_path:
            print(f"Report: {result.report_path}")
        return 0 if result.success else 1
    except Exception as e:
        print(f"ERROR: {e}", file=sys.stderr)
        return 3


if __name__ == "__main__":
    sys.exit(main())