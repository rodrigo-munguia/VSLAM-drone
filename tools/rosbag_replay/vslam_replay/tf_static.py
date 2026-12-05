"""Inspect /tf_static for camera-body extrinsics (B1a)."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

import math


@dataclass
class TransformEdge:
    parent: str
    child: str
    translation: Tuple[float, float, float]
    rotation_xyzw: Tuple[float, float, float, float]


@dataclass
class TfStaticAnalysis:
    transforms: List[TransformEdge] = field(default_factory=list)
    camera_frame_ids: List[str] = field(default_factory=list)
    body_frame_candidates: List[str] = field(default_factory=list)
    resolved_path: Optional[str] = None
    ambiguous: bool = False
    notes: List[str] = field(default_factory=list)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "transform_count": len(self.transforms),
            "edges": [
                {
                    "parent": e.parent,
                    "child": e.child,
                    "translation": e.translation,
                    "rotation_xyzw": e.rotation_xyzw,
                }
                for e in self.transforms
            ],
            "camera_frame_ids": self.camera_frame_ids,
            "body_frame_candidates": self.body_frame_candidates,
            "resolved_path": self.resolved_path,
            "ambiguous": self.ambiguous,
            "notes": self.notes,
        }


def parse_tf_message(msg) -> List[TransformEdge]:
    out: List[TransformEdge] = []
    for t in msg.transforms:
        tr = t.transform.translation
        rot = t.transform.rotation
        out.append(
            TransformEdge(
                parent=t.header.frame_id,
                child=t.child_frame_id,
                translation=(tr.x, tr.y, tr.z),
                rotation_xyzw=(rot.x, rot.y, rot.z, rot.w),
            )
        )
    return out


def analyze_tf_static_for_camera(
    all_edges: List[TransformEdge],
    camera_optical_frame: str,
    body_frame_hints: Optional[List[str]] = None,
) -> TfStaticAnalysis:
    """Resolve camera optical frame -> body/base without assuming direction."""
    hints = body_frame_hints or [
        "base_link",
        "body",
        "fcu",
        "imu_link",
        "base",
    ]
    analysis = TfStaticAnalysis()
    analysis.transforms = list(all_edges)

    parents = {e.parent for e in all_edges}
    children = {e.child for e in all_edges}
    analysis.body_frame_candidates = sorted(parents & set(hints)) or sorted(parents)

    cam = camera_optical_frame.strip("/")
    if not cam:
        analysis.notes.append("Camera optical frame_id empty; cannot resolve tf_static")
        analysis.ambiguous = True
        return analysis

    # Build adjacency both directions for path search
    fwd: Dict[str, List[TransformEdge]] = {}
    for e in all_edges:
        fwd.setdefault(e.parent, []).append(e)

    def bfs(start: str, goals: set) -> Optional[List[TransformEdge]]:
        from collections import deque

        queue = deque([(start, [])])
        seen = {start}
        while queue:
            node, path = queue.popleft()
            if node in goals:
                return path
            for e in fwd.get(node, []):
                if e.child not in seen:
                    seen.add(e.child)
                    queue.append((e.child, path + [e]))
        return None

    goals = set(hints) | set(analysis.body_frame_candidates)
    path = bfs(cam, goals)
    if path is None:
        # try reverse: child->parent chains (some bags publish body->camera)
        rev: Dict[str, List[TransformEdge]] = {}
        for e in all_edges:
            rev.setdefault(e.child, []).append(e)

        def bfs_rev(start: str, goals: set) -> Optional[List[TransformEdge]]:
            from collections import deque

            queue = deque([(start, [])])
            seen = {start}
            while queue:
                node, path = queue.popleft()
                if node in goals:
                    return path
                for e in rev.get(node, []):
                    if e.parent not in seen:
                        seen.add(e.parent)
                        queue.append((e.parent, path + [e]))
            return None

        path = bfs_rev(cam, goals)
        if path:
            analysis.notes.append(
                "Resolved camera frame via reverse parent chain (verify direction)"
            )

    if path is None:
        analysis.ambiguous = True
        analysis.notes.append(
            f"No tf_static path from '{cam}' to body hints {sorted(goals)}"
        )
        return analysis

    if len(path) > 1:
        analysis.ambiguous = True
        analysis.notes.append(f"Multi-hop path ({len(path)} edges); compound extrinsic not auto-composed")

    analysis.resolved_path = " -> ".join(
        [path[0].parent] + [e.child for e in path]
    )
    analysis.camera_frame_ids = [cam]
    return analysis


def compare_extrinsic_manifest(
    yaml_extrinsic: Dict[str, float], analysis: TfStaticAnalysis
) -> List[str]:
    """Informational only until compound TF composition is implemented."""
    issues: List[str] = []
    if analysis.ambiguous or not analysis.resolved_path:
        issues.append(
            "Cannot verify YAML Mono_cam_2_robot_* against tf_static without unambiguous single-edge path"
        )
    return issues