"""Validation findings with severity and aggregation."""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Dict, List, Optional


class Severity(str, Enum):
    FATAL = "FATAL"
    WARNING = "WARNING"
    INFO = "INFO"
    PROFILE_INCOMPATIBLE = "PROFILE_INCOMPATIBLE"


@dataclass
class Finding:
    severity: Severity
    code: str
    message: str
    topic: Optional[str] = None
    message_index: Optional[int] = None
    stamp_ns: Optional[int] = None
    hint: Optional[str] = None

    def to_dict(self) -> Dict[str, Any]:
        out: Dict[str, Any] = {
            "severity": self.severity.value,
            "code": self.code,
            "message": self.message,
        }
        if self.topic is not None:
            out["topic"] = self.topic
        if self.message_index is not None:
            out["message_index"] = self.message_index
        if self.stamp_ns is not None:
            out["stamp_ns"] = self.stamp_ns
        if self.hint is not None:
            out["hint"] = self.hint
        return out


@dataclass
class FindingCollector:
    findings: List[Finding] = field(default_factory=list)
    # Aggregate repeated codes: code -> {count, last_message}
    _agg: Dict[str, Dict[str, Any]] = field(default_factory=dict)
    agg_limit: int = 5

    def add(self, finding: Finding) -> None:
        key = finding.code
        if finding.message_index is not None and finding.message_index > 0:
            bucket = self._agg.setdefault(
                key,
                {"count": 0, "first": finding, "suppressed": 0},
            )
            bucket["count"] += 1
            if bucket["count"] <= self.agg_limit:
                self.findings.append(finding)
            else:
                bucket["suppressed"] += 1
            return
        self.findings.append(finding)

    def flush_aggregates(self) -> None:
        for code, bucket in self._agg.items():
            sup = bucket.get("suppressed", 0)
            if sup > 0:
                self.findings.append(
                    Finding(
                        Severity.INFO,
                        f"{code}_AGGREGATED",
                        f"Suppressed {sup} additional '{code}' findings "
                        f"(showed first {self.agg_limit}).",
                    )
                )

    @property
    def has_fatal(self) -> bool:
        return any(f.severity == Severity.FATAL for f in self.findings)

    @property
    def has_profile_incompatible(self) -> bool:
        return any(f.severity == Severity.PROFILE_INCOMPATIBLE for f in self.findings)

    def by_severity(self, sev: Severity) -> List[Finding]:
        return [f for f in self.findings if f.severity == sev]