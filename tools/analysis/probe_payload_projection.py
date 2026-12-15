#!/usr/bin/env python3
"""Render asymmetric calibrated target positions using the production camera scene."""

import argparse
import json
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

from PIL import Image

from webot_package.payload_ros import Messages
from webot_package.slam_payload import AircraftPose, Pose, initialize, rotate
from webot_package.slam_payload_config import load_payload
from webot_package.slam_payload_webots import payload_scene
from webot_package.slam_sensor_config import resolve_sensors
from webot_package.slam_sensors_webots import device_scene

CONTROLLER = '''
import json
import os
from pathlib import Path
from controller import Supervisor
from webot_package.mission_result_adapters import quaternion

robot = Supervisor()
camera = robot.getDevice("slam_camera")
camera.enable(32)
optical = robot.getFromDef("SLAM_CAMERA_OPTICAL")
out = Path(os.environ["PAYLOAD_PROJECTION_OUTPUT"])
rows = []
for i, rotation in enumerate(([0,0,1,0], [0,0,1,.06], [1,0,0,.045])):
    robot.getSelf().getField("rotation").setSFRotation(rotation)
    assert robot.step(32) >= 0
    path = out/f"projection-{i}.png"
    assert camera.saveImage(str(path),100) == 0
    rows.append(dict(file=path.name, time_s=robot.getTime(), position=optical.getPosition(),
                     quaternion=quaternion(optical.getOrientation())))
(out/"poses.json").write_text(json.dumps(rows))
robot.simulationQuit(0)
'''
COLORS = ((1,0,0), (0,1,0), (0,0,1), (1,1,0), (1,0,1))
RAYS = ((.04,-.03,7), (-.88,-.47,5), (.84,-.48,6), (-.83,.46,8), (.87,.45,9))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    config = load_payload("slam-rigid")
    sensors, _ = resolve_sensors("slam-sensors-default")
    camera = initialize(config, AircraftPose(0, Pose((0,0,10)))).snapshot.camera
    targets = [camera.compose(Pose((u*depth,v*depth,depth))).position_m for u,v,depth in RAYS]
    geometry = " ".join(
        f'Pose {{ translation {" ".join(map(str, target))} children [ Shape {{ '
        f'appearance PBRAppearance {{ baseColor 0 0 0 emissiveColor {" ".join(map(str,color))} }} '
        'geometry Sphere { radius 0.045 subdivision 3 } } ] }'
        for target,color in zip(targets,COLORS)
    )
    scene = payload_scene(config, device_scene(sensors["configuration"]), exposed_rotation=False)
    with TemporaryDirectory(prefix="payload-projection-") as directory:
        project = Path(directory)
        controller = project/"controllers/probe/probe.py"
        controller.parent.mkdir(parents=True)
        controller.write_text(CONTROLLER)
        world = project/"worlds/probe.wbt"
        world.parent.mkdir()
        world.write_text(f'''#VRML_SIM R2025a utf8
WorldInfo {{ basicTimeStep 8 coordinateSystem "ENU" }}
Background {{ skyColor [ 0 0 0 ] }}
{geometry}
Robot {{ translation 0 0 10 supervisor TRUE controller "probe" children [ {scene} ] }}
''')
        subprocess.run(["webots", "--batch", "--stdout", "--stderr", "--mode=fast", str(world)],
                       env=dict(os.environ, PAYLOAD_PROJECTION_OUTPUT=str(out)), check=True, timeout=30)
    messages = Messages({"payload":{"configuration":{"assembly": {}}},
                         "sensors": dict(sensors, image_directory=str(out),
                                         effective_sampling_period_ms={"imu":8})})
    result = []
    for row in json.loads((out/"poses.json").read_text()):
        info, image = [message for _,message in messages.convert("camera", {
            "valid":True,"measurement_time_s":row["time_s"],"file":row["file"]})]
        rgb = Image.frombytes("RGB", (image.width,image.height), bytes(image.data))
        for color,target in zip(COLORS,targets):
            points = [(i%image.width,i//image.width) for i,pixel in enumerate(rgb.getdata())
                      if all((v > 100 if on else v < 65) for v,on in zip(pixel,color))]
            assert points, (row, color)
            centroid = [sum(axis)/len(axis) for axis in zip(*points)]
            x,y,z,w = row["quaternion"]
            u,v,depth = rotate((-x,-y,-z,w),tuple(a-b for a,b in zip(target,row["position"])))
            predicted = [info.k[0]*u/depth+info.k[2],info.k[4]*v/depth+info.k[5]]
            error = [a-b for a,b in zip(predicted,centroid)]
            assert sum(x*x for x in error)**.5 < 2, error
            result.append({"frame":row["file"],"target_enu_m":target,"optical_depth_m":depth,
                           "predicted_px":predicted,"rendered_centroid_px":centroid,"error_xy_px":error})
    (out/"projection.json").write_text(json.dumps(result,indent=2)+"\n")


if __name__ == "__main__":
    main()
