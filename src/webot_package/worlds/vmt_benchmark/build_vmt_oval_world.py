#!/usr/bin/env python3
"""Generate ``vmt_oval.wbt`` from the authoritative ``markers_gt.json`` catalog.

The world file must not be hand-edited for marker poses. Re-run this script
after catalog changes. Marker instances, backing boards and world-up supports
are derived exclusively from the catalog.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
CATALOG = HERE / "markers_gt.json"
WORLD = HERE / "vmt_oval.wbt"
PROTO_LINK = HERE / "ArucoMarker.proto"
PROTO_SOURCE = HERE.parents[1] / "protos" / "ArucoMarker.proto"

SPAWN_Z = 0.20
SPAWN_ENU = (0.0, 0.0, SPAWN_Z)
# Third-person follow offset from spawn (behind −X, lateral +Y, above).
FOLLOW_OFFSET = (-12.0, 5.0, 8.0)
PAD_SURFACE_Z = 0.0
GROUND_HALF = 80.0
# Darker neutral matte grey ground (A8b3). Geometry / elevation unchanged.
GROUND_BASE_COLOR = (0.27, 0.29, 0.30)
# Backing board thickness and gap behind the printed Plane (marker-local −Z).
# The Plane lies at local z=0. Without a positive gap the Box front face is
# coplanar with the Plane (Box centre at −d/2 spans [−d, 0]) and Z-fights.
BOARD_THICKNESS_M = 0.02
BOARD_GAP_M = 0.008  # 8 mm; keeps board behind the textured surface for any tilt


def ensure_proto_copy() -> None:
    """Install a byte-identical PROTO beside the world for EXTERNPROTO resolution.

    The maintained source of truth remains ``src/webot_package/protos/ArucoMarker.proto``.
    Staging and ament install both resolve ``EXTERNPROTO "ArucoMarker.proto"`` next
    to ``vmt_oval.wbt``.
    """
    if not PROTO_SOURCE.is_file():
        raise SystemExit(f"missing PROTO source {PROTO_SOURCE}")
    if PROTO_LINK.is_symlink() or PROTO_LINK.exists():
        PROTO_LINK.unlink()
    PROTO_LINK.write_bytes(PROTO_SOURCE.read_bytes())


def fmt_vec(values) -> str:
    return " ".join(f"{float(v):.8g}" for v in values)


def rotation_x_to_direction(direction) -> tuple[float, float, float, float]:
    """Webots SFRotation aligning default Viewpoint +X with ``direction``."""
    x, y, z = (float(direction[0]), float(direction[1]), float(direction[2]))
    n = math.sqrt(x * x + y * y + z * z)
    if n < 1e-12:
        return (0.0, 1.0, 0.0, 0.0)
    x, y, z = x / n, y / n, z / n
    dot = max(-1.0, min(1.0, x))
    if dot > 1.0 - 1e-9:
        return (0.0, 1.0, 0.0, 0.0)
    if dot < -1.0 + 1e-9:
        return (0.0, 1.0, 0.0, math.pi)
    ax, ay, az = 0.0, -z, y
    an = math.sqrt(ax * ax + ay * ay + az * az)
    ax, ay, az = ax / an, ay / an, az / an
    return (ax, ay, az, math.acos(dot))


def viewpoint_block(*, overview: bool) -> str:
    if overview:
        return """Viewpoint {
  orientation -0.4 -0.2 0.9 1.2
  position 45 -55 35
  near 0.2
  follow ""
  followType "None"
}"""
    cam = (
        SPAWN_ENU[0] + FOLLOW_OFFSET[0],
        SPAWN_ENU[1] + FOLLOW_OFFSET[1],
        SPAWN_ENU[2] + FOLLOW_OFFSET[2],
    )
    look = (
        SPAWN_ENU[0] - cam[0],
        SPAWN_ENU[1] - cam[1],
        SPAWN_ENU[2] - cam[2],
    )
    orient = rotation_x_to_direction(look)
    # Tracking Shot: translation follow only (no pitch/roll coupling to UAV attitude).
    # Prefer-behind-heading is not available without Mounted Shot — see VMT-DESIGN A8b.
    return f"""Viewpoint {{
  orientation {fmt_vec(orient)}
  position {fmt_vec(cam)}
  near 0.2
  fieldOfView 0.9
  follow "webot_robot"
  followType "Tracking Shot"
  followSmoothness 0.4
}}"""


def marker_block(marker: dict, plane: float) -> str:
    e, n, u = marker["position_enu_m"]
    aa = marker["webots_axis_angle"]
    mid = int(marker["id"])
    tex = marker["texture"]
    name = f"aruco_{mid}"
    lines = [
        f"ArucoMarker {{",
        f"  translation {fmt_vec([e, n, u])}",
        f"  rotation {fmt_vec(aa)}",
        f"  planeSize {plane:.8g} {plane:.8g}",
        f"  textureUrl [ \"{tex}\" ]",
        f"  name \"{name}\"",
        f"}}",
    ]
    # Backing board behind the printed face along marker-local −Z (not world −Z):
    #   p_board_centre = p_marker − (d/2 + ε) n
    # so the board front face sits at local z = −ε, never coplanar with the Plane.
    thick = BOARD_THICKNESS_M
    gap = BOARD_GAP_M
    board_center_z = -(thick / 2.0 + gap)
    lines += [
        f"Solid {{",
        f"  translation {fmt_vec([e, n, u])}",
        f"  rotation {fmt_vec(aa)}",
        f"  name \"{name}_board\"",
        f"  children [",
        f"    Pose {{",
        f"      translation 0 0 {board_center_z:.8g}",
        f"      children [",
        f"        Shape {{",
        f"          appearance PBRAppearance {{",
        f"            baseColor 0.92 0.92 0.92",
        f"            roughness 0.8",
        f"            metalness 0",
        f"          }}",
        f"          geometry Box {{",
        f"            size {plane:.8g} {plane:.8g} {thick:.8g}",
        f"          }}",
        f"        }}",
        f"      ]",
        f"    }}",
        f"  ]",
        f"}}",
    ]
    support = marker.get("support") or {}
    if support.get("enabled"):
        height = float(support["height_m"])
        radius = float(support.get("radius_m", 0.05))
        # World-up post from z=0 to z=height; XY at marker centre.
        lines += [
            f"Solid {{",
            f"  translation {fmt_vec([e, n, height / 2])}",
            f"  name \"{name}_support\"",
            f"  children [",
            f"    Shape {{",
            f"      appearance PBRAppearance {{",
            f"        baseColor 0.45 0.45 0.48",
            f"        roughness 0.7",
            f"        metalness 0.1",
            f"      }}",
            f"      geometry Cylinder {{",
            f"        height {height:.8g}",
            f"        radius {radius:.8g}",
            f"      }}",
            f"    }}",
            f"  ]",
            f"}}",
        ]
    return "\n".join(lines)


def build(catalog: dict, *, overview: bool = False) -> str:
    margin = float(catalog["margin_fraction"])
    L = float(catalog["side_length_m"])
    plane = L * (1.0 + 2.0 * margin)
    marker_nodes = "\n\n".join(marker_block(m, plane) for m in catalog["markers"])
    return f"""#VRML_SIM R2023a utf8
# VMT-IMPL-A8a1 dedicated Visual Marker Tracking benchmark world.
# Generated by build_vmt_oval_world.py from markers_gt.json — do not edit marker poses by hand.

EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2023a/projects/objects/backgrounds/protos/TexturedBackground.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2023a/projects/objects/backgrounds/protos/TexturedBackgroundLight.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2023a/projects/robots/dji/mavic/protos/Mavic2Pro.proto"
EXTERNPROTO "ArucoMarker.proto"

WorldInfo {{
  info [
    "VMT benchmark oval environment (flat ENU ground Z=0)."
    "Authoritative marker poses: markers_gt.json"
    "Regenerate: python3 worlds/vmt_benchmark/build_vmt_oval_world.py"
  ]
  title "vmt_oval"
  gravity 9.81
  basicTimeStep 8
  coordinateSystem "ENU"
  defaultDamping Damping {{
    linear 0.5
    angular 0.5
  }}
}}
{viewpoint_block(overview=overview)}
TexturedBackground {{ luminosity 1.2 }}
TexturedBackgroundLight {{ luminosity 1.0 }}
DirectionalLight {{
  ambientIntensity 0.55
  direction 0.4 -0.6 -1
  intensity 1.8
  castShadows TRUE
}}
# Flat ground: top surface at Z = {PAD_SURFACE_Z} (pad / AGL datum).
Solid {{
  translation 0 0 -0.05
  name "ground"
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor {fmt_vec(GROUND_BASE_COLOR)}
        roughness 1
        metalness 0
      }}
      geometry Box {{
        size {2 * GROUND_HALF:.8g} {2 * GROUND_HALF:.8g} 0.1
      }}
    }}
  ]
  boundingObject Box {{
    size {2 * GROUND_HALF:.8g} {2 * GROUND_HALF:.8g} 0.1
  }}
  locked TRUE
}}
# Takeoff / landing pad visual at ENU origin (non-colliding marker disk).
Solid {{
  translation 0 0 0.001
  name "takeoff_pad"
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.75 0.75 0.78
        roughness 0.9
        metalness 0
      }}
      geometry Cylinder {{
        height 0.002
        radius 1.2
      }}
    }}
  ]
}}

{marker_nodes}

Mavic2Pro {{
  translation 0 0 {SPAWN_Z:.8g}
  name "webot_robot"
  controller "<extern>"
  cameraSlot [
    DistanceSensor {{
      rotation 0 1 0 1.5707
      name "ds0"
      lookupTable [ 0 0 0  0.02 0 0.2  10 10 0.2 ]
      aperture 0.1
    }}
    DistanceSensor {{
      rotation 0 1 0 1.5708
      name "ds_tfa300l"
      type "laser"
      numberOfRays 1
      lookupTable [
        0.0 0.0 0
        0.1 0.1 0.01
        10.0 10.0 0.01
        50.0 50.0 0.01
        120.0 120.0 0.01
        150.0 150.0 0.01
      ]
      aperture 0.005
    }}
    Camera {{
      rotation 0 1 0 1.5708
      fieldOfView 1.57
      width 400
      height 240
      near 0.2
      far 500
      noise 0.005
    }}
  ]
}}
"""


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--overview",
        action="store_true",
        help="Emit fixed overview Viewpoint (followType None) for full-oval inspection",
    )
    args = parser.parse_args(argv)
    catalog = json.loads(CATALOG.read_text())
    if int(catalog.get("schema_version", -1)) != 1:
        print("unsupported markers_gt schema_version", file=sys.stderr)
        return 1
    ensure_proto_copy()
    WORLD.write_text(build(catalog, overview=args.overview))
    mode = "overview" if args.overview else "tracking follower"
    print(f"wrote {WORLD} ({len(catalog['markers'])} markers, viewpoint={mode})")
    print(f"copied PROTO {PROTO_SOURCE.name} -> {PROTO_LINK}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
