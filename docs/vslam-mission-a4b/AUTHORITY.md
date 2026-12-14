# Controller authority audit

Sources: [Mavic driver](../../src/webot_package/webot_package/webot_robot_driver.py), [unified cascade](../../src/webot_package/webot_package/unified_position_control.py).

| Stage | Velocity-only | Unified |
|---|---|---|
| Velocity demand | A4a body command is limited by profile, 4.5 m/s for canonical cases. The legacy driver has no separate XY velocity clamp. A4a has bounded integral speed trim. | ENU `v_d + K_POS e_p`. XY P 0.45/s, Z P 0.70/s. Norm/vertical limits 5.5 and 1.5 m/s. |
| Acceleration demand | `velocity_to_accel`: body P 2.5/s, XY norm 2.5 m/s². | `velocity_to_accel_sp`: ENU P 2.0/s XY, 2.2/s Z plus `a_d` once. XY norm 2.5 m/s², Z ±2 m/s². |
| Attitude conversion | Both use `accel_to_attitude`: yaw rotation, norm limit `g tan(12°) ≈ 2.085`, body pitch `atan(a_x/g)` and roll `atan(-a_y/g)`, combined tilt guard. Attitude slew 25°/s and safety level above 50°. | Same conversion and limits. |
| Altitude and collective | Integrated climb channel with hold hysteresis, vertical P 3 or 2.5 and damping 0.45 or 1.5. 68.5 rad/s hover arm plus vertical input and measured cosine compensation. | `desired_force` uses effective mass 0.50 kg and `a_z + g`; `force_to_collective_omega` uses measured cosine and force magnitude floor, c=0.00026, four rotors, collective ceiling 576 rad/s. |
| Yaw and mixer | Gyro yaw-rate P 2. Roll P/D 12/8, pitch 10/6, differential clamps ±25. Same signed motor mixing and Webots motor API. | Existing ROS unified branch requests zero rate. Native A4b supplies wrapped absolute-heading rate through the same P and mixer. |
| State and drag | Altitude setpoint integrates; no explicit horizontal drag model in either controller. | Rest-to-rest uses latched position and acknowledged trajectory samples. Native begins with fresh hold/trajectory references without entering the request manager. |

Hypothesis before flight: both paths reach the same horizontal commanded tilt limit. The different collective mapping can change realized thrust, pitch tracking and attainable speed. An upstream acceleration or collective limit does not imply individual motor clipping.
