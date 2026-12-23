# Mission definitions

## Legacy control plans (`legacy/`)

ControlQuad DSL trajectories (`TakeOff`, `pointa` / `pointV`, `StartSLAM`, …)
used by the integrated Webots + LocalSLAM stacks.

| Plan | Role |
|---|---|
| `legacy/control_plan.txt` | Default installed plan (bringup share) |
| `legacy/control_plan_g6b.txt` | Optional GlobalSLAM coordination sequence (also installed) |
| Other `legacy/control_plan_*.txt` | Analysis, regression, and historical experiment trajectories |

**Select a plan** with the stack launcher:

```bash
./launch/stacks/webots_quad_laser.sh \
  --control-plan "$PWD/config/missions/legacy/control_plan.txt"
```

Absolute paths and bringup share defaults remain supported. When
`Control_plan_path` is empty, ControlQuad loads the installed
`share/ekf_monoslam_bringup/control_plan.txt`.

Do **not** add new control-plan files at the repository root.

## Unified aerial missions

JSON mission / profile contracts are **not** stored here. Use:

- `docs/contracts/examples/` — contract examples
- `docs/fixtures/` — tracked fixtures for tests and guides
- `src/webot_package/resource/` — package-owned mission environments and configurations
- `python3 -m webot_package.mission_runner` — current unified execution entry

See `docs/guides/unified-mission-execution.md` and `docs/contracts/aerial-mission-v1.md`.
