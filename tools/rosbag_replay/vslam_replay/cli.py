#!/usr/bin/env python3
"""CLI for inspect, validate-only, and full replay."""
from __future__ import annotations

import argparse
import signal
import sys
from pathlib import Path

from vslam_replay.bag_io import load_bag_metadata
from vslam_replay.config_loader import load_replay_config
from vslam_replay.dataset_v1 import (
    DatasetV1Error,
    load_native_package,
    load_native_replay_bundle,
    resolve_bag_uri,
    validate_contract_only,
    validate_native_dataset,
)
from vslam_replay.inspect_cmd import format_inspect_text, inspect_dict
from vslam_replay.operator_settings import (
    apply_estimation_window_playback,
    playback_settings_from_raw,
)
from vslam_replay.paths import repo_root
from vslam_replay.report import format_human_report, write_json_report
from vslam_replay.run_replay import run_replay_main
from vslam_replay.validator import validate_dataset


def _restore_interrupt_signals() -> None:
    """Bash background jobs inherit SIG_IGN for SIGINT/SIGQUIT; restore defaults."""
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGQUIT, signal.SIG_DFL)

    def _on_term(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _on_term)


def _default_localslam_params() -> Path:
    return repo_root() / "config" / "quad_params_no_velocity_tfa300l.yaml"


def main(argv: list[str] | None = None) -> int:
    _restore_interrupt_signals()
    parser = argparse.ArgumentParser(
        description="VSLAM standalone rosbag replay (inspect / validate / play)",
        epilog=(
            "Prefer --output-dir under artifacts/experiments/<run> "
            "(see artifacts/README.md). Explicit paths outside the repo remain supported."
        ),
    )
    parser.add_argument("--bag", help="Path to bag directory or .mcap (legacy)")
    parser.add_argument(
        "--dataset",
        help="Path to ros2-uav-slam-dataset/1.0.0 package root",
    )
    parser.add_argument("--config", help="Replay operator YAML config")
    parser.add_argument("--inspect", action="store_true", help="List bag topics and role hints")
    parser.add_argument(
        "--validate-only",
        action="store_true",
        help="Full streaming preflight validation",
    )
    parser.add_argument(
        "--output-dir",
        help=(
            "Directory for validation artifacts and replay outputs "
            "(recommended: artifacts/experiments/<run>)"
        ),
    )
    parser.add_argument(
        "--rate",
        type=float,
        default=None,
        help="Playback rate for full replay (default 1.0)",
    )
    parser.add_argument(
        "--ros-domain-id",
        type=int,
        default=None,
        help="ROS_DOMAIN_ID for replay session (default from config or 84)",
    )
    parser.add_argument(
        "--viewer",
        default=None,
        help="Visualization: none (default, headless) or plot2",
    )
    args = parser.parse_args(argv)

    if not args.bag and not args.dataset:
        print("Provide --bag (legacy) or --dataset (native v1 package)", file=sys.stderr)
        return 2

    modes = sum([bool(args.inspect), bool(args.validate_only)])
    is_run = not args.inspect and not args.validate_only

    if modes > 1:
        print("Use only one of --inspect, --validate-only, or full replay", file=sys.stderr)
        return 2

    bag_uri = args.bag
    if args.dataset:
        try:
            package = load_native_package(args.dataset)
            bag_uri = resolve_bag_uri(package)
        except DatasetV1Error as e:
            print(f"ERROR: {e}", file=sys.stderr)
            return 2

    if is_run:
        if not args.config:
            print("Full replay requires --config", file=sys.stderr)
            return 2
        if not args.output_dir:
            print("Full replay requires --output-dir", file=sys.stderr)
            return 2
        try:
            if args.rate is not None and args.rate <= 0:
                raise ValueError("playback rate must be > 0")
            if args.dataset:
                bundle = load_native_replay_bundle(
                    args.dataset, Path(args.config), bag_override=bag_uri
                )
                cfg = bundle.config
                _resolve_native_lifecycle_paths(bundle, Path(args.config))
                apply_estimation_window_playback(cfg.raw, Path(args.config))
            else:
                cfg = load_replay_config(Path(args.config), bag_override=bag_uri)
                apply_estimation_window_playback(cfg.raw, Path(args.config))
            playback_settings_from_raw(cfg.raw, args.rate, args.ros_domain_id)
            from vslam_replay.plot2_launch import resolve_viewer

            resolve_viewer(args.viewer, cfg.raw)
        except (ValueError, DatasetV1Error) as e:
            print(f"ERROR: {e}", file=sys.stderr)
            return 2
        try:
            return run_replay_main(
                str(bag_uri),
                Path(args.config),
                Path(args.output_dir),
                args.rate,
                args.ros_domain_id,
                viewer=args.viewer,
                dataset_root=args.dataset,
            )
        except KeyboardInterrupt:
            print("Replay interrupted (Ctrl+C).", file=sys.stderr)
            return 130

    try:
        if args.inspect:
            meta = load_bag_metadata(bag_uri)
            data = inspect_dict(meta)
            print(format_inspect_text(data))
            return 0

        out_dir = Path(args.output_dir) if args.output_dir else None

        if args.dataset:
            package = load_native_package(args.dataset)
            if args.config:
                bundle = load_native_replay_bundle(
                    args.dataset, Path(args.config), bag_override=bag_uri
                )
                _resolve_native_lifecycle_paths(bundle, Path(args.config))
                result = validate_native_dataset(
                    package, bundle.config, output_dir=out_dir
                )
            else:
                result = validate_contract_only(
                    package,
                    localslam_params=_default_localslam_params(),
                    output_dir=out_dir,
                )
        else:
            if not args.config:
                print("--validate-only without --dataset requires --config", file=sys.stderr)
                return 2
            cfg_path = Path(args.config)
            cfg = load_replay_config(cfg_path, bag_override=bag_uri)
            result = validate_dataset(str(bag_uri), cfg, output_dir=out_dir)

        print(format_human_report(result))
        if out_dir:
            write_json_report(result, out_dir / "validation_report.json")
        if result.internal_error and not result.timing:
            return 3
        return 0 if result.success else 1
    except Exception as e:
        print(f"ERROR: {e}", file=sys.stderr)
        return 3


def _resolve_native_lifecycle_paths(bundle, config_path: Path) -> None:
    """Point lifecycle dataset_events_path at the package events.yaml."""
    est = bundle.config.raw.setdefault("estimator", {})
    lc = est.setdefault("lifecycle", {})
    if lc.get("events_source") == "dataset":
        rel = lc.get("dataset_events_path", "events.yaml")
        if bundle.package.manifest.get("events"):
            lc["dataset_events_path"] = str(
                (bundle.package.root / str(bundle.package.manifest["events"])).resolve()
            )
        elif not Path(str(rel)).is_absolute():
            lc["dataset_events_path"] = str((bundle.package.root / rel).resolve())


if __name__ == "__main__":
    sys.exit(main())