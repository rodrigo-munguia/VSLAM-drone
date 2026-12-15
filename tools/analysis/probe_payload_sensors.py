#!/usr/bin/env python3
"""Probe actual Webots devices in a private known-geometry kinematic world."""

import argparse
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

from webot_package.slam_payload_config import load_payload
from webot_package.slam_payload_webots import payload_scene
from webot_package.slam_sensor_config import resolve_sensors
from webot_package.slam_sensors_webots import device_scene

CONTROLLER = '''
import json
from math import sin, cos, pi
import os
from pathlib import Path
from controller import Supervisor
from webot_package.mission_result_adapters import quaternion
from webot_package.slam_payload import Pose
from webot_package.slam_sensors_webots import ideal_inertial

sim=Supervisor()
body=sim.getSelf()
adjustable=sim.getFromDef("SLAM_ADJUSTABLE")
a=sim.getFromDef("SLAM_AHRS")
c=sim.getFromDef("SLAM_CAMERA_OPTICAL")
l=sim.getFromDef("SLAM_LASER")
devices={key: sim.getDevice("slam_"+key) for key in ("camera","ahrs","gyro","accel","laser")}
for key,d in devices.items():
    d.enable({"camera":32,"laser":40}.get(key,8))
out=Path(os.environ["PAYLOAD_PROBE"])
poses=[]
def read(node):
    return dict(position_m=node.getPosition(),quaternion_xyzw=quaternion(node.getOrientation()))
# Separate stationary, known acceleration, body rotations and attachment rotations.
with (out/"fixture.jsonl").open("w") as stream:
    for tick in range(1,451):
        t=tick*.008
        body_angle=0.
        axis=[0,0,1]
        q_angle=0.
        x=y=0.
        z=10.
        if tick<=50:
            pass
        elif tick<=100:
            u=t-.4
            x=.5*2*u*u
        elif tick>100 and tick<=150:
            axis=[1,0,0]
            body_angle=(t-.8)*.6
        elif tick>150 and tick<=200:
            axis=[0,1,0]
            body_angle=(t-1.2)*.6
        elif tick>200 and tick<=250:
            body_angle=(t-1.6)*.6
        elif tick>250 and tick<=300:
            axis=[1/3,2/3,2/3]
            body_angle=(t-2.)*.6
            q_angle=(t-2.)*.4
        elif tick>300 and tick<=325:
            z=150.9
        elif tick<=350:
            z=.61
        elif tick<=375:
            x=3*(t-2.8)  # constant velocity
        elif tick<=400:
            z=10-.5*9.81*(t-3.0)**2  # prescribed free fall
        elif tick<=425:
            axis=[1,0,0]
            body_angle=.4  # stationary tilt
        else:
            axis=[0,0,1]
            body_angle=pi+.6*(t-3.5)  # crosses heading wrap
        body.getField("translation").setSFVec3f([x,y,z])
        body.getField("rotation").setSFRotation(axis+[body_angle])
        adjustable.getField("rotation").setSFRotation([0,1,0,q_angle])
        if sim.step(8)==-1: break
        pose=read(a)
        poses.append(Pose(**pose))
        row=dict(tick=tick,time_s=sim.getTime(),ahrs=devices["ahrs"].getQuaternion(),
                 native_gyro=devices["gyro"].getValues(),native_accel=devices["accel"].getValues(),
                 pose=pose,camera_pose=read(c),laser_pose=read(l))
        if tick%5==0:
            row["laser"]=devices["laser"].getValue()
        if tick in (4, 116, 164, 264):
            camera=devices["camera"]
            camera.saveImage(str(out/f"fixture-{tick:03d}.png"),100)
            image=camera.getImage()
            pixels=[[] for _ in range(3)]
            for y in range(camera.getHeight()):
                for x in range(camera.getWidth()):
                    index=4*(y*camera.getWidth()+x)
                    blue,green,red=image[index:index+3]
                    rgb=(red,green,blue)
                    channel=max(range(3),key=lambda k: rgb[k])
                    if rgb[channel]>75 and all(rgb[channel]-rgb[k]>20 for k in range(3) if k!=channel):
                        pixels[channel].append((x,y))
            row["camera_centroids_rgb"]=[[sum(axis)/len(points) for axis in zip(*points)] for points in pixels]
        if len(poses)>2:
            row["centered"]=ideal_inertial(*poses[-3:],.008,9.81)
        stream.write(json.dumps(row)+"\\n")
sim.simulationQuit(0)
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    config = load_payload("slam-rigid")
    sensors, _ = resolve_sensors("slam-sensors-default")
    scene = payload_scene(config, device_scene(sensors["configuration"], probe_native_imu=True)).replace(
        "IS slamMountRotation", "0 1 0 0")
    with TemporaryDirectory(prefix="webots-sensors-probe-") as directory:
        project = Path(directory)
        world = project/"worlds/probe.wbt"
        world.parent.mkdir()
        controller = project/"controllers/probe/probe.py"
        controller.parent.mkdir(parents=True)
        controller.write_text(CONTROLLER)
        world.write_text(f'''#VRML_SIM R2025a utf8
WorldInfo {{ basicTimeStep 8 coordinateSystem "ENU" gravity 9.81 }}
Viewpoint {{ position -12 -20 18 orientation 0 0 1 0.8 }}
Background {{ skyColor [ 0.15 0.2 0.25 ] }}
DirectionalLight {{ direction 0 0 -1 intensity 1 }}
Solid {{
  translation 0 0 -0.05
  children [ Shape {{ appearance PBRAppearance {{ baseColor 0.25 0.25 0.25 roughness 1 metalness 0 }} geometry Box {{ size 30 30 .1 }} }} ]
  boundingObject Box {{ size 30 30 .1 }}
}}
Pose {{ translation -2 -2 .02 children [ Shape {{ appearance PBRAppearance {{ emissiveColor 1 0 0 }} geometry Box {{ size 1 1 .05 }} }} ] }}
Pose {{ translation -2 2 .02 children [ Shape {{ appearance PBRAppearance {{ emissiveColor 0 1 0 }} geometry Box {{ size 1 1 .05 }} }} ] }}
Pose {{ translation 2 -2 .02 children [ Shape {{ appearance PBRAppearance {{ emissiveColor 0 0 1 }} geometry Box {{ size 1 1 .05 }} }} ] }}
Robot {{ translation 0 0 10 supervisor TRUE controller "probe" children [
{scene}
] }}
''')
        subprocess.run(["webots", "--batch", "--stdout", "--stderr", "--mode=fast", str(world)],
                       env={**os.environ, "PAYLOAD_PROBE": str(args.output.resolve())}, check=True)


if __name__ == "__main__":
    main()
