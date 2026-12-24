#!/usr/bin/env python3
"""Generate maintained DICT_4X4_50 ArUco textures for the VMT benchmark world.

Uses OpenCV 4.6 ``cv2.aruco.drawMarker``. The black outer boundary of the
drawn marker corresponds to physical side length L; a white margin is added
around that square so the full texture maps onto a plane of size
L * (1 + 2 * margin_fraction).

Textures are written under ``textures/`` next to this script. Re-run after
changing IDs, resolution or margin in ``markers_gt.json``.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import cv2
import cv2.aruco as aruco
import numpy as np

HERE = Path(__file__).resolve().parent
CATALOG = HERE / "markers_gt.json"
OUT = HERE / "textures"
# Power-of-two canvas avoids Webots rescaling. Black square size is derived from
# margin_fraction so L/(L+2mL) of the texture is the outer black boundary.
CANVAS_PX = 1024


def load_catalog() -> dict:
    return json.loads(CATALOG.read_text())


def load_margin(data: dict | None = None) -> float:
    data = data if data is not None else load_catalog()
    return float(data["margin_fraction"])


def catalog_ids(data: dict | None = None) -> list[int]:
    data = data if data is not None else load_catalog()
    return [int(m["id"]) for m in data["markers"]]


def black_side_px(margin_fraction: float) -> int:
    # plane = L*(1+2m) ↔ canvas; black = canvas/(1+2m)
    side = int(round(CANVAS_PX / (1.0 + 2.0 * margin_fraction)))
    if side % 2:
        side -= 1
    if side < 64:
        raise RuntimeError("derived black side too small")
    return side


def generate_one(marker_id: int, margin_fraction: float) -> Path:
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
    side = black_side_px(margin_fraction)
    black = aruco.drawMarker(dictionary, marker_id, side, borderBits=1)
    if black.shape != (side, side):
        raise RuntimeError(f"unexpected drawMarker shape for id {marker_id}")
    margin_px = (CANVAS_PX - side) // 2
    canvas = np.full((CANVAS_PX, CANVAS_PX), 255, np.uint8)
    canvas[margin_px:margin_px + side, margin_px:margin_px + side] = black
    # Store OpenCV-canonical orientation. Webots ENU Plane + payload optical chain
    # render this as a detectable DICT_4X4_50 pattern (verified A8a2 camdev); do not
    # pre-flip for UV — a vertical flip makes rendered images non-decodable.
    out = OUT / f"aruco_4x4_50_id{marker_id:02d}.png"
    if not cv2.imwrite(str(out), canvas):
        raise RuntimeError(f"failed to write {out}")
    return out


def verify(path: Path, expected_id: int, margin_fraction: float) -> None:
    image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise RuntimeError(f"cannot read {path}")
    if image.shape != (CANVAS_PX, CANVAS_PX):
        raise RuntimeError(f"{path.name}: expected {CANVAS_PX}x{CANVAS_PX}, got {image.shape}")
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
    corners, ids, _ = aruco.detectMarkers(image, dictionary)
    if ids is None or len(ids) != 1 or int(ids[0][0]) != expected_id:
        raise RuntimeError(f"{path.name}: expected id {expected_id}, got {ids}")
    side = black_side_px(margin_fraction)
    margin_px = (CANVAS_PX - side) // 2
    c = corners[0][0]
    # Corner 0 ≈ top-left of black square in image coords.
    if not (abs(c[0][0] - margin_px) < 3 and abs(c[0][1] - margin_px) < 3):
        raise RuntimeError(f"{path.name}: unexpected corner0 {c[0]} vs margin {margin_px}")


def main(argv: list[str] | None = None) -> int:
    del argv
    if not CATALOG.is_file():
        print(f"missing catalog {CATALOG}", file=sys.stderr)
        return 1
    data = load_catalog()
    margin = load_margin(data)
    ids = catalog_ids(data)
    OUT.mkdir(parents=True, exist_ok=True)
    for marker_id in ids:
        path = generate_one(marker_id, margin)
        verify(path, marker_id, margin)
        print(f"wrote {path.relative_to(HERE)} id={marker_id} ok")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
