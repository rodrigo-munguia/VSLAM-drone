"""Human-readable and JSON validation reports."""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict

from vslam_replay.diagnostics import Severity
from vslam_replay.validator import ValidationResult


def format_human_report(result: ValidationResult) -> str:
    lines = [
        "=" * 60,
        "VSLAM rosbag preflight validation",
        "=" * 60,
        f"Bag: {result.bag_uri}",
        f"Profile: {result.profile}",
        f"Verdict: {'PASS' if result.success else 'FAIL'}",
        "",
    ]
    if result.internal_error:
        lines.extend([f"Internal error: {result.internal_error}", ""])

    lines.append("--- Acquisition timing ---")
    for topic, stats in sorted(result.timing.items()):
        d = stats.to_dict()
        rate = d.get("mean_rate_hz")
        rate_s = f"{rate:.2f} Hz" if rate else "n/a"
        lines.append(
            f"  {topic}: n={d['message_count']} mean_rate={rate_s} "
            f"backward={d['backward_timestamps']} invalid={d['invalid_stamps']}"
        )

    lines.extend(["", "--- Calibration ---"])
    for k, v in result.calibration_summary.items():
        lines.append(f"  {k}: {v}")

    lines.extend(["", "--- Clock ---"])
    for k, v in result.clock_summary.items():
        lines.append(f"  {k}: {v}")

    lines.extend(["", "--- Initialization ---"])
    for k, v in result.initialization.items():
        lines.append(f"  {k}: {v}")

    for sev in (
        Severity.FATAL,
        Severity.PROFILE_INCOMPATIBLE,
        Severity.WARNING,
        Severity.INFO,
    ):
        items = result.collector.by_severity(sev)
        if not items:
            continue
        lines.extend(["", f"--- {sev.value} ({len(items)}) ---"])
        for f in items:
            loc = ""
            if f.topic:
                loc += f" [{f.topic}"
                if f.message_index is not None:
                    loc += f" #{f.message_index}"
                loc += "]"
            lines.append(f"  {f.code}: {f.message}{loc}")
            if f.hint:
                lines.append(f"    hint: {f.hint}")

    if result.effective_localslam_yaml:
        lines.extend(
            ["", f"Effective LocalSLAM YAML: {result.effective_localslam_yaml}"]
        )
    lines.append("=" * 60)
    return "\n".join(lines)


def write_json_report(result: ValidationResult, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(result.to_dict(), f, indent=2)