"""Analytic motion and envelope checks for the standalone aircraft model."""

import unittest
from dataclasses import replace
from math import atan2, cos, degrees, dist, exp, hypot, isfinite, pi, radians, sin, sqrt, tan

from webot_package.fixed_wing_model import (
    GRAVITY, Command, Config, EnvelopeError, observe, step, trim_state,
)


ORIGIN = (12.0, -8.0, 140.0)


def rotation_product(left, right):
    return tuple(
        tuple(sum(a * b for a, b in zip(row, column)) for column in zip(*right))
        for row in left
    )


def run(config, state, command, duration):
    """Yield every snapshot, with a fractional final step when needed."""
    count = int(round(duration / config.step_s, 12))
    for _ in range(count):
        snapshot = step(config, state, command)
        state = snapshot.state
        yield snapshot
    remainder = duration - count * config.step_s
    if remainder > 1e-12:
        yield step(config, state, command, interval_s=remainder)


class FixedWingModelTest(unittest.TestCase):
    """Validate the model without simulator or ROS imports."""

    def setUp(self):
        """Use the nominal synthetic aircraft in every baseline test."""
        self.config = Config()

    def test_straight_cardinal_headings(self):
        """Translate exactly at each cruise setpoint and heading."""
        max_residual = 0.0
        for speed in (10.0, 15.0, 20.0, 25.0):
            for course, horizontal in (
                (0.0, (1, 0)), (pi / 2, (0, 1)), (pi, (-1, 0)), (3 * pi / 2, (0, -1))
            ):
                with self.subTest(speed=speed, course=course):
                    initial = trim_state(self.config, position=ORIGIN, airspeed=speed,
                                         air_course=course)
                    for snapshot in run(self.config, initial, Command(speed), 10.0):
                        self.assertEqual(snapshot.state.airspeed, speed)
                        self.assertEqual(snapshot.state.position[2], ORIGIN[2])
                    expected = (ORIGIN[0] + 10.0 * speed * horizontal[0],
                                ORIGIN[1] + 10.0 * speed * horizontal[1], ORIGIN[2])
                    residual = dist(expected, snapshot.state.position)
                    max_residual = max(max_residual, residual)
                    self.assertLessEqual(residual, 1e-6)
                    self.assertLess(dist(snapshot.ground_velocity,
                                         (speed * horizontal[0], speed * horizontal[1], 0.0)), 1e-12)
                    self.assertAlmostEqual(snapshot.state.time_s, 10.0, places=10)
                    self.assertAlmostEqual(snapshot.body_pitch, initial.alpha, places=12)
                    self.assertAlmostEqual(snapshot.body_roll, 0.0, places=12)
                    heading = atan2(horizontal[1], horizontal[0])
                    self.assertAlmostEqual(sin(snapshot.body_heading - heading), 0.0, places=12)
                    self.assertAlmostEqual(cos(snapshot.body_heading - heading), 1.0, places=12)
                    self.assertEqual(snapshot.ground_course, snapshot.body_heading)
                    self.assertEqual(snapshot.state.air_course, course)
                    if course == 0.0 and speed == 15.0:
                        self.assertAlmostEqual(snapshot.state.position[0] - ORIGIN[0], 150.0,
                                               places=9)
        print(f"straight: max 10 s displacement residual={max_residual:.9g} m")

    def test_complete_left_and_right_turns(self):
        """Measure radius, period and closure against the circle oracle."""
        speed = 15.0
        for bank_deg in (-25.0, 25.0):
            bank = radians(bank_deg)
            rate = -GRAVITY * tan(bank) / speed
            radius = speed / abs(rate)
            period = 2.0 * pi / abs(rate)
            command = Command(speed, bank)
            initial = trim_state(self.config, position=ORIGIN, bank=bank)
            previous = observe(self.config, initial, command)
            measured_period = None
            max_radial_error = 0.0
            heading_error = 0.0
            center = (ORIGIN[0], ORIGIN[1] + speed / rate)
            for snapshot in run(self.config, initial, command, period + self.config.step_s):
                state = snapshot.state
                signed_progress = state.air_course * (1.0 if rate > 0.0 else -1.0)
                self.assertGreater(signed_progress, abs(previous.state.air_course))
                radial_distance = dist(state.position[:2], center)
                max_radial_error = max(max_radial_error, abs(radial_distance - radius))
                heading_error = max(heading_error, abs(state.air_course - rate * state.time_s))
                if measured_period is None and signed_progress >= 2 * pi:
                    last_progress = abs(previous.state.air_course)
                    fraction = (2.0 * pi - last_progress) / (signed_progress - last_progress)
                    measured_period = previous.state.time_s + fraction * (
                        state.time_s - previous.state.time_s
                    )
                previous = snapshot
            quarter = list(run(self.config, initial, command, period / 4.0))[-1]
            numerical_radius = abs(quarter.state.position[0] - ORIGIN[0])
            final = list(run(self.config, initial, command, period))[-1]
            closure = dist(final.state.position, ORIGIN)
            self.assertLessEqual(closure, 0.02)
            self.assertLessEqual(max_radial_error, 0.02)
            self.assertLessEqual(abs(numerical_radius - radius), 0.02)
            self.assertLessEqual(heading_error, 1e-6)
            self.assertAlmostEqual(measured_period, period, places=9)
            self.assertAlmostEqual(final.air_course_rate, rate, places=12)
            print(f"turn {bank_deg:+g} deg: radius analytic/numeric={radius:.9f}/"
                  f"{numerical_radius:.9f} m, period analytic/numeric={period:.9f}/"
                  f"{measured_period:.9f} s, closure={closure:.9g} m, "
                  f"max radial/heading errors={max_radial_error:.9g} m/{heading_error:.9g} rad")

    def test_steady_climb_and_descent(self):
        """Check steady inclined circles, vertical motion and exact rotation."""
        for gamma_deg in (-8.0, 8.0):
            gamma = radians(gamma_deg)
            for bank_deg in (0.0, 25.0):
                bank = radians(bank_deg)
                initial = trim_state(self.config, position=ORIGIN, air_course=0.31,
                                     bank=bank, flight_path_angle=gamma)
                rate = -GRAVITY * tan(bank) / initial.airspeed
                duration = pi / (2.0 * abs(rate)) if bank else 5.0
                command = Command(initial.airspeed, bank, gamma)
                final = list(run(self.config, initial, command, duration))[-1]
                vertical_error = abs(final.state.position[2] - ORIGIN[2]
                                     - duration * initial.airspeed * sin(gamma))
                self.assertLessEqual(vertical_error, 1e-8)
                self.assertAlmostEqual(final.effective_load, cos(gamma) / cos(bank), places=12)
                radius_error = 0.0
                chord = dist(final.state.position[:2], initial.position[:2])
                if bank:
                    radius = initial.airspeed * cos(gamma) / abs(rate)
                    radius_error = abs(chord / sqrt(2.0) - radius)
                    self.assertLessEqual(radius_error, 0.001)
                    self.assertNotEqual(final.body_heading, final.ground_course)
                else:
                    self.assertAlmostEqual(chord, initial.airspeed * cos(gamma) * duration,
                                           places=9)
                    self.assertAlmostEqual(final.body_pitch, gamma + initial.alpha, places=12)
                self.assert_rotation(final)
                print(f"gamma {gamma_deg:+g}, bank {bank_deg:g} deg: "
                      f"vertical residual={vertical_error:.9g} m, "
                      f"radius residual={radius_error:.9g} m, load={final.effective_load:.9f}")

    def assert_rotation(self, snapshot):
        """Compare with a separate composition and check a proper rotation."""
        state = snapshot.state
        course, gamma, bank, alpha = (
            state.air_course, state.flight_path_angle, state.bank, state.alpha,
        )

        def rotation_y(angle):
            return ((cos(angle), 0, sin(angle)), (0, 1, 0), (-sin(angle), 0, cos(angle)))

        yaw = ((cos(course), -sin(course), 0), (sin(course), cos(course), 0), (0, 0, 1))
        roll = ((1, 0, 0), (0, cos(bank), -sin(bank)), (0, sin(bank), cos(bank)))
        expected = rotation_product(rotation_product(rotation_product(yaw, rotation_y(-gamma)),
                                                     roll), rotation_y(-alpha))
        actual = snapshot.orientation
        orthogonality = rotation_product(actual, tuple(zip(*actual)))
        for index, (a, b, row) in enumerate(zip(actual, expected, orthogonality)):
            self.assertLess(dist(a, b), 1e-12)
            self.assertLess(dist(row, tuple(float(index == j) for j in range(3))), 1e-12)
        x, y, z = actual
        cross = (x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2],
                 x[0] * y[1] - x[1] * y[0])
        self.assertAlmostEqual(sum(a * b for a, b in zip(cross, z)), 1.0, places=12)
        velocity_body = tuple(sum(a * b for a, b in zip(axis, snapshot.ground_velocity))
                              for axis in zip(*actual))
        self.assertLess(dist(velocity_body, (state.airspeed * cos(alpha), 0.0,
                                             -state.airspeed * sin(alpha))), 1e-11)

    def check_sequence(self, initial, commands):
        """Check limits and continuity at each step of several command segments."""
        state = initial
        max_acceleration = 0.0
        max_bank_rate = 0.0
        max_bank = 0.0
        max_pitch_rate = 0.0
        max_path_rate = 0.0
        min_margin = float("inf")
        min_load = float("inf")
        limitations = set()
        for command, duration in commands:
            previous = observe(self.config, state, command)
            for snapshot in run(self.config, state, command, duration):
                state = snapshot.state
                dt = state.time_s - previous.state.time_s
                speed_acceleration = abs(state.airspeed - previous.state.airspeed) / dt
                pitch_rate = abs(snapshot.body_pitch - previous.body_pitch) / dt
                bank_rate = abs(state.bank - previous.state.bank) / dt
                self.assertLessEqual(speed_acceleration, self.config.max_acceleration + 1e-9)
                self.assertLessEqual(abs(state.bank), self.config.max_bank + 1e-10)
                self.assertLessEqual(abs(state.bank_rate), self.config.max_bank_rate + 1e-10)
                self.assertLessEqual(bank_rate, self.config.max_bank_rate + 1e-9)
                self.assertLessEqual(abs(state.flight_path_angle),
                                     self.config.max_flight_path + 1e-10)
                self.assertLessEqual(abs(snapshot.body_pitch_rate), self.config.max_pitch_rate + 1e-10)
                self.assertLessEqual(pitch_rate, self.config.max_pitch_rate + 1e-9)
                self.assertLessEqual(dist(state.position, previous.state.position), 25.0 * dt + 1e-10)
                self.assertLessEqual(max(dist(a, b) for a, b in
                                         zip(snapshot.orientation, previous.orientation)), 3.0 * dt)
                self.assertAlmostEqual(hypot(*snapshot.ground_velocity), state.airspeed, places=12)
                self.assertTrue(all(isfinite(p) for p in state.position))
                self.assertGreater(snapshot.effective_load, 0.0)
                self.assertTrue(snapshot.stall_margin_ok)
                max_acceleration = max(max_acceleration, speed_acceleration)
                max_bank_rate = max(max_bank_rate, abs(state.bank_rate), bank_rate)
                max_bank = max(max_bank, abs(state.bank))
                max_pitch_rate = max(max_pitch_rate, abs(snapshot.body_pitch_rate), pitch_rate)
                max_path_rate = max(max_path_rate, abs(snapshot.flight_path_rate))
                min_margin = min(min_margin, snapshot.stall_ratio)
                min_load = min(min_load, snapshot.effective_load)
                limitations.update(snapshot.limitations)
                previous = snapshot
        self.assert_rotation(snapshot)
        print(f"sequence from {initial.airspeed:g} m/s: max speed acceleration="
              f"{max_acceleration:.9f} m/s², max bank/pitch/path rates="
              f"{degrees(max_bank_rate):.9f}/{degrees(max_pitch_rate):.9f}/"
              f"{degrees(max_path_rate):.9f} deg/s, peak bank={degrees(max_bank):.9f} deg, "
              f"min stall ratio={min_margin:.9f}, "
              f"min load={min_load:.9f}, limits={sorted(limitations)}, final V/bank/gamma="
              f"{state.airspeed:.9f}/{degrees(state.bank):.9f}/{degrees(state.flight_path_angle):.9f}")
        return snapshot, limitations

    def test_smooth_steps_roll_reversal_and_limit_approach(self):
        """Stress rate limits and exercise positive and negative transitions."""
        self.config = replace(self.config, bank_frequency=4.0, bank_damping=0.55)
        initial = trim_state(self.config, position=ORIGIN)
        final, limits = self.check_sequence(initial, (
            (Command(28.0, radians(42.0), radians(12.0)), 5.0),
            (Command(21.0, radians(-45.0), radians(-12.0)), 5.0),
            (Command(21.0, 0.0, 0.0), 5.0),
        ))
        self.assertLess(abs(final.state.bank), radians(0.02))
        self.assertLess(abs(final.state.flight_path_angle), radians(0.1))
        self.assertTrue({"airspeed_command", "bank_command", "flight_path_command",
                         "bank_response", "longitudinal_acceleration"} <= limits)

    def test_pitch_rate_limit_on_composed_attitude(self):
        """Limit actual nose-up pitch during aggressive trim and climb demands."""
        self.config = replace(self.config, flight_path_tau_s=0.15, alpha_tau_s=0.15,
                              max_flight_path_rate=radians(40))
        initial = trim_state(self.config, position=ORIGIN, bank=radians(15.0))
        initial = replace(initial, alpha=radians(-8.0))
        result, limits = self.check_sequence(initial, (
            (Command(15.0, radians(-30.0), radians(10.0)), 2.0),
        ))
        self.assertIn("body_pitch_rate", limits)
        self.assertGreater(result.state.flight_path_angle, radians(9.0))

    def test_instantaneous_pitch_rate_agrees_with_composed_rotation(self):
        """Check the attitude derivative independently over a short step."""
        initial = trim_state(self.config, position=ORIGIN, bank=radians(25.0),
                             flight_path_angle=radians(7.0), air_course=1.2)
        initial = replace(initial, alpha=radians(8.0), bank_rate=radians(-19.0))
        command = Command(14.0, radians(-20.0), radians(-6.0))
        start = observe(self.config, initial, command)
        dt = 1e-6
        end = step(self.config, initial, command, interval_s=dt)
        self.assertAlmostEqual((end.body_pitch - start.body_pitch) / dt,
                               start.body_pitch_rate, delta=1e-6)

    def test_envelope_restricts_bank_climb_and_deceleration(self):
        """Limit simultaneous demands without clipping the pose."""
        low = trim_state(self.config, position=ORIGIN, airspeed=10.0)
        high_bank = trim_state(self.config, position=ORIGIN, airspeed=18.0, bank=radians(35.0))
        command = Command(10.0, radians(35.0), radians(10.0))
        low_result, low_limits = self.check_sequence(low, ((command, 10.0),))
        high_result, high_limits = self.check_sequence(high_bank, ((command, 18.0),))
        self.assertTrue({"stall_bank", "stall_or_load_flight_path"} <= low_limits)
        self.assertTrue({"stall_bank", "stall_deceleration"} <= high_limits)
        self.assertLess(abs(low_result.state.bank), command.bank)
        self.assertLess(low_result.state.flight_path_angle, command.flight_path_angle)
        self.assertGreater(high_result.state.airspeed, command.airspeed)
        self.assertLess(high_result.state.bank, high_bank.bank)
        boundary = replace(self.config, stall_speed=10.0 / self.config.stall_margin)
        trim = trim_state(boundary, position=ORIGIN, airspeed=10.0)
        result = step(boundary, trim, command)
        self.assertEqual(result.state.bank, 0.0)
        self.assertEqual(result.state.flight_path_angle, 0.0)

    def test_angle_of_attack_trim_saturates_without_pose_jumps(self):
        """Check bounded trim during a speed change and bank reversal."""
        self.config = replace(self.config, max_alpha=radians(5.0))
        initial = trim_state(self.config, position=ORIGIN, airspeed=10.0)
        self.assertAlmostEqual(initial.alpha, self.config.max_alpha)
        result, limits = self.check_sequence(initial, (
            (Command(10.0, radians(20.0), radians(5.0)), 3.0),
            (Command(22.0, radians(-25.0), radians(-5.0)), 6.0),
        ))
        self.assertIn("alpha_trim", limits)
        self.assertLess(result.state.alpha, self.config.max_alpha)

    def test_rejects_infeasible_and_nonfinite_inputs(self):
        """Reject invalid data and an overshooting initial roll with diagnostics."""
        for overrides in ({"stall_speed": 10}, {"step_s": 0}, {"step_s": 2},
                          {"max_bank": float("nan")}, {"bank_damping": -1},
                          {"max_pitch_rate": radians(1)}):
            with self.subTest(overrides=overrides), self.assertRaises(ValueError):
                Config(**overrides)
        with self.assertRaisesRegex(ValueError, "finite"):
            Command(bank=float("inf"))
        with self.assertRaisesRegex(EnvelopeError, "initialization.*airspeed too low"):
            trim_state(self.config, position=ORIGIN, airspeed=10, bank=radians(35))
        with self.assertRaisesRegex(EnvelopeError, "finite ENU position"):
            trim_state(self.config, position=(0.0, float("nan"), 0.0))
        initial = trim_state(self.config, position=ORIGIN)
        for interval in (0.0, -0.1, 0.009, float("nan"), float("inf")):
            with self.subTest(interval=interval), self.assertRaisesRegex(ValueError, "step interval"):
                step(self.config, initial, Command(), interval_s=interval)
        rolling = replace(initial, bank=radians(34), bank_rate=radians(44.0))
        with self.assertRaisesRegex(EnvelopeError, "step start.*insufficient bank travel") as error:
            step(self.config, rolling, Command(bank=radians(35.0)))
        self.assertEqual(rolling.time_s, 0.0)
        self.assertEqual(rolling.position, ORIGIN)
        print(f"diagnostic rejection: {error.exception}")

    def test_unsaturated_first_and_second_order_response(self):
        """Verify speed and bank against their closed-form step responses."""
        initial = trim_state(self.config, position=ORIGIN)
        command = Command(16.0, radians(8.0), radians(3.0))
        result = list(run(self.config, initial, command, 2.0))[-1]
        frequency = self.config.bank_frequency
        damping = self.config.bank_damping
        damped_frequency = frequency * sqrt(1.0 - damping ** 2)
        speed = command.airspeed - exp(-2.0 / self.config.speed_tau_s)
        bank = command.bank * (1.0 - exp(-2.0 * damping * frequency) * (
            cos(2.0 * damped_frequency) + damping * frequency / damped_frequency
            * sin(2.0 * damped_frequency)
        ))
        gamma = command.flight_path_angle * (1.0 - exp(-2.0 / self.config.flight_path_tau_s))
        self.assertLess(abs(result.state.airspeed - speed), 2e-6)
        self.assertLess(abs(result.state.bank - bank), 1e-5)
        self.assertLess(abs(result.state.flight_path_angle - gamma), 1e-6)
        self.assertFalse(result.limitations)
        print(f"response at 2 s: speed/bank/gamma errors={abs(result.state.airspeed - speed):.9g}"
              f" m/s/{abs(result.state.bank - bank):.9g}/{abs(result.state.flight_path_angle - gamma):.9g} rad")

    def test_second_order_convergence(self):
        """Compare fixed timesteps to a refined solution of a smooth maneuver."""
        command = Command(16.0, radians(8.0), radians(3.0))

        def final(interval):
            config = replace(self.config, step_s=interval)
            initial = trim_state(config, position=ORIGIN)
            return list(run(config, initial, command, 3.2))[-1]

        reference = final(0.00025).state.position
        errors = [dist(reference, final(interval).state.position)
                  for interval in (0.008, 0.004, 0.002)]
        ratios = [a / b for a, b in zip(errors, errors[1:])]
        for ratio in ratios:
            self.assertGreater(ratio, 3.8)
            self.assertLess(ratio, 4.3)
        print(f"convergence: ENU position errors (8/4/2 ms vs 0.25 ms)={errors} m, ratios={ratios}")

    def test_exact_reproducibility(self):
        """Replay both command segments and compare every snapshot."""
        initial = trim_state(self.config, position=ORIGIN, air_course=4.0 * pi)

        def replay():
            first = list(run(self.config, initial, Command(16.0, radians(20.0)), 1.6))
            return first + list(run(self.config, first[-1].state,
                                    Command(13.0, radians(-20.0), radians(3.0)), 1.6))

        first = replay()
        self.assertEqual(first, replay())
        self.assertGreater(first[-1].state.air_course, 2.0 * pi)
        print(f"determinism: {len(first)} identical snapshots on replay")
