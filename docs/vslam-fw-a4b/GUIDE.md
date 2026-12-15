# Configure and replay a standalone SLAM payload

The four packaged mounts share `slam-default`.

| Mount | Behavior |
|---|---|
| `slam-rigid` | Fixed orientation and lever geometry |
| `slam-ideal-stabilized` | Exact level payload, following aircraft body heading |
| `slam-stabilized` | Finite response following aircraft body heading |
| `slam-stabilized-fixed-heading` | Finite response with level east-heading target and the same relative limits |

Use the replay command with normalized A6c V1 aircraft state JSONL. Each continuous span initializes independently. Omit the selection to compare the first three modes. Repeat `--payload` to choose an explicit comparison. Outputs describe derived poses. The flight launchers retain their existing interface.

```bash
export PYTHONPATH="src/webot_package:${PYTHONPATH:-}" PYTHONDONTWRITEBYTECODE=1
output=$(mktemp -d)
python3 tools/analysis/replay_slam_payload.py \
  --states /tmp/fw-a3d-live/e1.states \
  --payload slam-rigid --payload slam-stabilized \
  --output "$output/motion.json" --plot "$output/motion.svg"

python3 tools/analysis/replay_slam_payload.py \
  --states /tmp/fw-a3d-live/e1.states \
  --payload docs/vslam-fw-a4b/custom-payload.json \
  --output "$output/custom.json"
```

The custom example shares the named assembly and changes the time constant and relative slew. Copy it and edit its id, mount parameters or assembly reference. An explicit relative assembly path is resolved next to a custom mount JSON. The [configuration contract](../contracts/slam-payload-v1.md#configuration-and-integration) specifies exact field names, units and headings. The [default assembly](../../src/webot_package/webot_package/payload_resources/assemblies/slam-default.json) shows the pose format. A general camera/laser configuration declares `geometry_only`. The loader still reports whether its emitter and beam satisfy the current range initializer's geometric assumptions.

The standalone Python interface has no simulator dependency.

```python
from webot_package.slam_payload import AircraftPose, Pose, initialize, observe, step
from webot_package.slam_payload_config import load_payload

config = load_payload("slam-stabilized")
state = initialize(config, AircraftPose(0.0, Pose()))
state = step(state, AircraftPose(0.008, Pose(position_m=(0.12, 0.0, 0.0))))
snapshot = observe(state)
print(snapshot.ahrs, snapshot.camera, snapshot.laser, snapshot.beam_direction_enu)
```

Each input quaternion is active XYZW and maps body FLU into the registered ENU world. The returned `ahrs` represents the dedicated payload AHRS. Never supply the aircraft attitude to the estimator in its place when the frames differ. Do not reuse a state across simulation epochs. On a rejected candidate, keep the previous immutable state.
