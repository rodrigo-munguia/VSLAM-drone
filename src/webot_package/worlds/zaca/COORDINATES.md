# Zaca ↔ Webots coordinate registration

## Terrain ENU (Isaac / PX4 / heightfield)

- Origin: WGS84 centre \((\lambda_0,\phi_0) = (-120.193°, 34.634°)\).
- \(x\) = east [m], \(y\) = north [m].
- `z_rel` = elevation relative to terrain datum (`origin.alt_navd88_m` in `zaca_terrain.json`).

## Webots world ENU (this port)

- **Horizontal origin** = **entrance** (`entrance.local_xy_m` in terrain ENU).
- Transform terrain → Webots:

\[
x_\mathrm{web} = x_\mathrm{terrain} - x_\mathrm{ent},\quad
y_\mathrm{web} = y_\mathrm{terrain} - y_\mathrm{ent}
\]

- **Vertical**: Webots `ElevationGrid` heights are **`z_rel`** (same datum as Isaac mesh / heightfield).
- Spawn: \((0, 0, z_\mathrm{rel}(x_\mathrm{ent},y_\mathrm{ent}) + 1.5\,\mathrm{m})\) (`UAV_START_HOVER_M`).

## PX4 / benchmark flight plans

YAML waypoints: `[east, north, up, yaw]` **relative to takeoff home** (entrance).

Webots `control_plan` `pointa` uses legacy mission coordinates \((m_x, m_y, m_z, \mathrm{yaw})\):

- \(m_x = \Delta\)east (same sign as plan `east`).
- \(m_y = -\Delta\)north (`mission_args_to_gps_enu` in `control/test/test_mission_enu.cpp`).
- \(m_z = \Delta\)up (home-relative altitude command).

GPS / unified targets: `gps_x = spawn_x + m_x`, `gps_y = spawn_y - m_y`, `gps_z = spawn_z + m_z`.

## Landmarks (terrain ENU → Webots)

| Point | Terrain E [m] | Terrain N [m] | Webots E [m] | Webots N [m] |
|-------|---------------|---------------|--------------|--------------|
| Entrance | 397.00 | 57.10 | 0 | 0 |
| Bbox centre | 0 | 0 | −397.00 | −57.10 |
| SW corner | −824.34 | −779.24 | −1221.34 | −836.34 |

B1 first transit waypoint plan (−255 E, −125 N from home) → Webots **(−255, −125)** in home-relative frame (= terrain absolute 142 E, −67.9 N).