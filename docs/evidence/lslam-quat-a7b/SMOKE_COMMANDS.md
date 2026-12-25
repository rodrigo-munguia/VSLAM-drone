# LSLAM-QUAT-A7b — Manual Webots smoke commands (for A8a)

Do **not** execute these in A7b. Overlay selects quaternion mode only; noise/init windows unchanged.

## Prerequisites

```bash
cd /home/rmung/DEV/projects/VSLAM-drone
source /opt/ros/jazzy/setup.bash
source install/setup.bash
mkdir -p artifacts/tmp
```

## 1. Mavic (quad) — LocalSLAM + Plot2 + continuous rectangle

Preferred validated stack launcher: `launch/stacks/webots_quad_laser.sh`  
Plan: continuous Zaca B1 rectangle (70 m AGL authored; closest continuous rect fixture).  
Speed: `traj-v-max-xy 5.0` / `tracker-v-max-xy 5.5`.  
LocalSLAM on via stack; GlobalSLAM off; SLAM feedback off.

```bash
python3 tools/analysis/merge_ros_params_yaml.py \
  config/quad_params_no_velocity_tfa300l.yaml \
  config/lslam_quat_a7b_overlay.yaml \
  -o artifacts/tmp/quad_params_quat_a7b.yaml

./launch/stacks/webots_quad_laser.sh \
  --world zaca/zaca_aerial.wbt \
  --params-file "$(pwd)/artifacts/tmp/quad_params_quat_a7b.yaml" \
  --viewer plot2 \
  --globalslam false \
  --slam-feedback false \
  --traj-v-max-xy 5.0 \
  --tracker-v-max-xy 5.5 \
  --auto-start-plan true \
  --control-plan "$(pwd)/config/missions/legacy/control_plan_zaca_b1_rectangle_70m_continuous.txt"
```

Optional 50 m AGL one-shot smoke plan (not continuous loop):  
`config/missions/legacy/control_plan_zaca_xenv_a2_smoke.txt`.

## 2. Fixed-wing — platform rectangle (no LocalSLAM ROS stack)

There is **no** `launch/stacks/*` entry that brings up LocalSLAM + Plot2 on the fixed-wing aircraft.  
The validated FW path is the source-tree mission runner (kinematic aircraft, rigid payload capable via `--payload`).  
A8a LocalSLAM+Plot2+quaternion visual smoke on FW is blocked until a stack bringup exists.

Validated continuous-style rectangle at 15 m/s (aircraft-only; does **not** load `Attitude_representation`):

```bash
export PYTHONPATH="src/webot_package${PYTHONPATH:+:$PYTHONPATH}"
mkdir -p artifacts/tmp
python3 -m webot_package.mission_runner \
  --mission docs/contracts/examples/earth-rectangle.mission.json \
  --profile docs/contracts/examples/fw-forward.profile.json \
  --mode realtime \
  --log artifacts/tmp/fw_rect_a7b_smoke.jsonl
```

Dedicated alternative: `python3 -m webot_package.fixed_wing_webots` with the same `--mission` / `--profile` / `--log` (requires `--log`).
