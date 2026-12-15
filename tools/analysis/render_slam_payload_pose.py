#!/usr/bin/env python3
"""Render one frozen Webots pose from a committed A4c trace, from below the wing."""

import argparse
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from types import SimpleNamespace

from validate_slam_payload_webots import _resolved, native
from webot_package import fixed_wing_webots as adapter


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("tick", type=int)
    parser.add_argument("image", type=Path)
    parser.add_argument("--webots", default="webots")
    args = parser.parse_args()
    output = args.image.resolve()
    if output.exists():
        parser.error("image path must be new")
    records = native(args.log)
    metadata = next(records)
    row = next((row for row in records if row.get("tick") == args.tick), None)
    if row is None or "payload" not in row:
        parser.error("requested tick has no verified payload pose")

    # Reuse the scene builder with the recorded body and recorded actual relative rotation.
    matrix = row["webots_orientation"]
    body = SimpleNamespace(state=SimpleNamespace(position=row["webots_position"]),
                           orientation=[matrix[i:i+3] for i in range(0, 9, 3)])
    mount = SimpleNamespace(config=_resolved(metadata["payload"]), snapshot=SimpleNamespace(
        relative_quaternion_xyzw=row["payload"]["actual_relative_quaternion_xyzw"]))
    adapter.VIEW_OFFSET = (-4.0, -4.0, -3.0)
    with TemporaryDirectory(prefix="webots-frozen-payload-") as temporary:
        project = Path(temporary)
        world = adapter._stage_world(project, Path(metadata["environment"]),
                                     adapter.Config(**metadata["aircraft"]), body, mount)
        # This private inspection scene never executes the aircraft mission controller.
        controller = project/"controllers"/adapter.CONTROLLER
        controller.unlink()
        controller.mkdir()
        (controller/f"{adapter.CONTROLLER}.py").write_text(
            "from controller import Supervisor\n"
            "sim = Supervisor()\n"
            "if sim.step(8) != -1:\n"
            f"    sim.exportImage({str(output)!r}, 92)\n"
            "    sim.simulationQuit(0)\n")
        subprocess.run([args.webots, "--batch", "--stdout", "--stderr", "--mode=fast", str(world)], check=True)
    if not output.is_file():
        raise RuntimeError("Webots produced no inspection image")


if __name__ == "__main__":
    main()
