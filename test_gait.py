import json
import math
import os
import re
import threading
import types
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from gait import (
    BODY_HEIGHT,
    CAMERA_BACKWARD_DIRECTION,
    CAMERA_FORWARD_DIRECTION,
    GAIT_PHASE_GROUPS,
    GAIT_PROFILE_SETTINGS,
    FRAME_HOLD_AFTER_ACK_SEC,
    LEG_CONFIG,
    STEP_HEIGHT,
    STEPS,
    STAND_STEPS,
    FrameAckTracker,
    TripodGait,
    TripodGaitPlanner,
    _bounded_env_float,
    _strict_env_bool,
    build_angle_frame,
    canonical_vector_command,
    neutral_foot,
    normalize_degrees,
    perform_handshake,
    parse_vector_command,
    run_action,
    support_trajectory,
    smooth_progress,
    swing_trajectory,
    to_servo_commands,
    validate_imu_posture_configuration,
)
from IK import solve_all
from posture import PostureCorrection, PostureDiagnostics


class FakeSerial:
    def __init__(self, lines):
        self.lines = iter(lines)
        self.writes = []

    def reset_input_buffer(self):
        pass

    def write(self, value):
        self.writes.append(value)

    def flush(self):
        pass

    def readline(self):
        return next(self.lines, b"")


class GaitPlannerTest(unittest.TestCase):
    def test_frame_ack_timeout_configuration_is_finite_and_watchdog_bounded(self):
        with patch.dict(os.environ, {}, clear=True):
            self.assertEqual(0.75, _bounded_env_float(
                "ARES_FRAME_ACK_TIMEOUT_SEC", 0.75, 0.25, 0.90))
        for value in ("nan", "inf", "0.24", "0.91", "not-a-number"):
            with self.subTest(value=value), \
                    patch.dict(os.environ, {"ARES_FRAME_ACK_TIMEOUT_SEC": value}):
                with self.assertRaises(ValueError):
                    _bounded_env_float(
                        "ARES_FRAME_ACK_TIMEOUT_SEC", 0.75, 0.25, 0.90)

    @staticmethod
    def _support_polygon_margin(stance_legs, positions):
        points = sorted({
            (
                LEG_CONFIG[leg][2] + positions[leg][0],
                LEG_CONFIG[leg][3] + positions[leg][1],
            )
            for leg in stance_legs
        })

        def cross(origin, first, second):
            return ((first[0] - origin[0]) * (second[1] - origin[1])
                    - (first[1] - origin[1]) * (second[0] - origin[0]))

        lower = []
        for point in points:
            while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0:
                lower.pop()
            lower.append(point)
        upper = []
        for point in reversed(points):
            while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0:
                upper.pop()
            upper.append(point)
        hull = lower[:-1] + upper[:-1]
        area_twice = sum(
            first[0] * second[1] - second[0] * first[1]
            for first, second in zip(hull, hull[1:] + hull[:1])
        )
        winding = 1.0 if area_twice > 0.0 else -1.0
        return min(
            winding * ((second[0] - first[0]) * -first[1]
                       - (second[1] - first[1]) * -first[0])
            / math.dist(first, second)
            for first, second in zip(hull, hull[1:] + hull[:1])
        )

    @staticmethod
    def _body_origin_margin(stance_legs, positions):
        """Signed support-triangle margin under the explicit CoM=(0, 0) proxy."""
        points = [
            (
                LEG_CONFIG[leg][2] + positions[leg][0],
                LEG_CONFIG[leg][3] + positions[leg][1],
            )
            for leg in stance_legs
        ]
        area_twice = sum(
            points[index][0] * points[(index + 1) % 3][1]
            - points[(index + 1) % 3][0] * points[index][1]
            for index in range(3)
        )
        winding = 1.0 if area_twice > 0.0 else -1.0
        margins = []
        for index in range(3):
            ax, ay = points[index]
            bx, by = points[(index + 1) % 3]
            margins.append(
                winding * ((bx - ax) * -ay - (by - ay) * -ax)
                / math.hypot(bx - ax, by - ay)
            )
        return min(margins)

    def test_arduino_and_pi_share_smooth_low_speed_frame_contract(self):
        project_root = Path(__file__).resolve().parents[1]
        ares_source = (
            project_root / "Arduino" / "ARES" / "ARES.ino"
        ).read_text(encoding="utf-8")
        gait_header = (
            project_root / "Arduino" / "ARES" / "simulation_gait.h"
        ).read_text(encoding="utf-8")

        arduino_hold = re.search(
            r"SIM_GAIT_FRAME_DELAY_MS\s*=\s*(\d+)", ares_source
        )
        frame_count = re.search(
            r"SIM_GAIT_FRAME_COUNT\s*=\s*(\d+)", gait_header
        )
        self.assertIsNotNone(arduino_hold)
        self.assertIsNotNone(frame_count)
        self.assertEqual(80, int(arduino_hold.group(1)))
        self.assertEqual(
            int(arduino_hold.group(1)),
            round(FRAME_HOLD_AFTER_ACK_SEC * 1000),
        )
        self.assertEqual(STEPS * 3, int(frame_count.group(1)))
        self.assertAlmostEqual(
            4.32,
            int(frame_count.group(1)) * FRAME_HOLD_AFTER_ACK_SEC,
        )
        self.assertAlmostEqual(
            2.88,
            STEPS * 2 * FRAME_HOLD_AFTER_ACK_SEC,
        )

    def test_frame_hold_starts_after_arduino_ack(self):
        serial = FakeSerial([])
        clock = {"now": 10.0}
        ack_completed_at = []

        def ack_waiter(_sequence, _timeout):
            # Model JSON parsing plus 18 PCA9685 writes before main.ino ACKs.
            clock["now"] += 0.037
            ack_completed_at.append(clock["now"])
            return True, None

        def fake_sleep(duration):
            clock["now"] += duration

        gait = TripodGait(serial, ack_waiter=ack_waiter)
        neutral_angles = solve_all([neutral_foot(index) for index in range(6)])
        with patch("gait.time.monotonic", side_effect=lambda: clock["now"]), \
                patch("gait.time.sleep", side_effect=fake_sleep):
            self.assertTrue(gait._send_frame(neutral_angles))

        held_for = clock["now"] - ack_completed_at[0]
        self.assertGreaterEqual(held_for, FRAME_HOLD_AFTER_ACK_SEC)
        self.assertLess(
            held_for,
            FRAME_HOLD_AFTER_ACK_SEC + 0.0021,
        )

    def test_stop_during_ack_hold_does_not_send_next_frame_early(self):
        for _, hold in GAIT_PROFILE_SETTINGS.values():
            with self.subTest(hold=hold):
                clock = {"now": 10.0}
                writes = []
                port = FakeSerial([])
                port.write = lambda frame: writes.append((clock["now"], frame))
                ack_at = []

                def acknowledge(*_):
                    clock["now"] += 0.037
                    ack_at.append(clock["now"])
                    return True, None

                def sleep(duration):
                    clock["now"] += duration

                gait = TripodGait(port, ack_waiter=acknowledge)
                angles = solve_all([neutral_foot(index) for index in range(6)])
                with patch("gait.GAIT_SPEED", hold), \
                        patch("gait.time.monotonic", side_effect=lambda: clock["now"]), \
                        patch("gait.time.sleep", side_effect=sleep):
                    # A STOP arriving immediately after ACK must cancel the old
                    # action, but cannot bypass the already-started frame hold.
                    self.assertFalse(gait._send_frame(angles, stop_requested=lambda: True))
                    self.assertTrue(gait._send_frame(angles))
                self.assertGreaterEqual(writes[1][0] - ack_at[0], hold)
                self.assertLess(writes[1][0] - ack_at[0], hold + 0.0021)

    def test_s_curve_has_continuous_velocity_and_acceleration_at_boundaries(self):
        """The easing law must not command an acceleration step at lift/landing."""
        step = 1e-3

        def first_derivative(t):
            return (smooth_progress(t + step) - smooth_progress(t - step)) / (2 * step)

        def second_derivative(t):
            return (
                smooth_progress(t + step)
                - 2 * smooth_progress(t)
                + smooth_progress(t - step)
            ) / (step * step)

        for boundary in (0.0, 1.0):
            self.assertAlmostEqual(0.0, first_derivative(boundary), delta=0.01)
            self.assertAlmostEqual(0.0, second_derivative(boundary), delta=0.05)

    def test_swing_uses_one_continuous_arch_without_apex_pause(self):
        start = (0.0, 0.0, -BODY_HEIGHT)
        end = (40.0, 0.0, -BODY_HEIGHT)

        self.assertEqual(
            (20.0, 0.0, -BODY_HEIGHT + STEP_HEIGHT),
            swing_trajectory(start, end, 0.5),
        )
        before_apex = swing_trajectory(start, end, 0.49)
        after_apex = swing_trajectory(start, end, 0.51)
        self.assertLess(before_apex[0], 20.0)
        self.assertGreater(after_apex[0], 20.0)
        self.assertGreater(before_apex[2], -BODY_HEIGHT)
        self.assertGreater(after_apex[2], -BODY_HEIGHT)
        self.assertEqual(
            end,
            swing_trajectory(start, end, 1.0),
        )

    def test_support_uses_full_phase_minimum_jerk_progress(self):
        start = (20.0, 0.0, -BODY_HEIGHT)
        end = (-20.0, 0.0, -BODY_HEIGHT)
        self.assertEqual((0.0, 0.0, -BODY_HEIGHT), support_trajectory(start, end, 0.5))
        self.assertEqual(end, support_trajectory(start, end, 1.0))

    def test_stable_neutral_pose_matches_arduino_stand(self):
        commands = to_servo_commands(
            solve_all([neutral_foot(leg_idx) for leg_idx in range(6)])
        )

        self.assertEqual(
            [[-0.0, -39.5, 35.1]] * 3 + [[-0.0, 39.5, -35.1]] * 3,
            commands,
        )

    def test_all_motion_frames_are_safe_and_serializable(self):
        for action in ("forward", "backward", "left", "right"):
            planner = TripodGaitPlanner()
            for sequence in range(STEPS * 2):
                if action in ("forward", "backward"):
                    _, angles = planner.next_frame(
                        CAMERA_FORWARD_DIRECTION
                        if action == "forward"
                        else CAMERA_BACKWARD_DIRECTION
                    )
                else:
                    _, angles = planner.next_turn_frame(action == "right")

                frame = build_angle_frame(angles, sequence)
                self.assertIsNotNone(frame, (action, sequence))
                payload = json.loads(frame)
                self.assertEqual(sequence, payload["seq"])
                self.assertEqual(3, len(payload["L"]))
                self.assertEqual(3, len(payload["R"]))

    def test_tripod_ripple_and_wave_support_counts_and_safe_vectors(self):
        expected_support = {"TRIPOD": 3, "RIPPLE": 4, "WAVE": 5}
        vectors = ((-1.0, 0.0), (0.0, 1.0), (-0.707, 0.707))
        for mode, groups in GAIT_PHASE_GROUPS.items():
            planner = TripodGaitPlanner(gait_mode=mode)
            self.assertEqual(len(groups) * STEPS, planner.cycle_frame_count)
            self.assertTrue(all(
                len(stance) == expected_support[mode]
                for _swing, stance in planner.PHASES
            ))
            for x, y in vectors:
                planner = TripodGaitPlanner(gait_mode=mode)
                for frame in range(planner.cycle_frame_count * 2):
                    stance_legs = planner.PHASES[planner.phase_index][1]
                    positions, angles = planner.next_vector_frame(x, y)
                    self.assertIsNotNone(
                        to_servo_commands(angles), (mode, x, y, frame))
                    self.assertTrue(all(
                        math.isfinite(value)
                        for position in positions for value in position
                    ))
                    self.assertGreater(
                        self._support_polygon_margin(stance_legs, positions),
                        0.0,
                        (mode, x, y, frame),
                    )

    def test_vector_command_is_canonical_and_rejects_unsafe_magnitudes(self):
        self.assertEqual(
            "MOVE_VECTOR:-0.707,0.707",
            canonical_vector_command(-0.707, 0.707),
        )
        self.assertEqual((-0.707, 0.707), parse_vector_command(
            "move_vector:-0.707,0.707"))
        for command in (
                "MOVE_VECTOR:0,0", "MOVE_VECTOR:2,0",
                "MOVE_VECTOR:nan,0", "MOVE_VECTOR:0.1"):
            self.assertIsNone(parse_vector_command(command), command)

    def test_vector_boundary_serialization_remains_valid_and_idempotent(self):
        # Shared expectations with RobotCommandControllerTest: both publishers
        # must produce a vector accepted unchanged at the other endpoint.
        cases = (
            ((0.03535534, 0.03535534), "MOVE_VECTOR:0.036,0.035"),
            ((-0.03535534, -0.03535534), "MOVE_VECTOR:-0.036,-0.035"),
            ((0.999847695, 0.017452406), "MOVE_VECTOR:0.999,0.017"),
            ((-0.017452406, -0.999847695), "MOVE_VECTOR:-0.017,-0.999"),
        )
        for vector, expected in cases:
            with self.subTest(vector=vector):
                encoded = canonical_vector_command(*vector)
                self.assertEqual(expected, encoded)
                parsed = parse_vector_command(encoded)
                self.assertIsNotNone(parsed)
                self.assertGreaterEqual(math.hypot(*parsed), 0.05)
                self.assertLessEqual(math.hypot(*parsed), 1.0)
                self.assertEqual(encoded, canonical_vector_command(*parsed))

    def test_speed_profiles_preserve_safe_mode_and_offer_faster_normal_mode(self):
        self.assertEqual((18, 0.080), GAIT_PROFILE_SETTINGS["SAFE"])
        normal_steps, normal_hold = GAIT_PROFILE_SETTINGS["NORMAL"]
        self.assertLess(normal_steps * 2 * normal_hold, 18 * 2 * 0.080)
        self.assertGreaterEqual(normal_hold, 0.050)

    def test_planned_tripod_support_contains_assumed_body_origin(self):
        """Geometry regression only: the actual robot CoM is not yet measured."""
        observed_minimum = {}
        for action in ("forward", "backward", "left", "right"):
            planner = TripodGaitPlanner()
            margins = []
            for _ in range(STEPS * 2):
                stance_legs = planner.PHASES[planner.phase_index][1]
                if action in ("forward", "backward"):
                    positions, _angles = planner.next_frame(
                        CAMERA_FORWARD_DIRECTION
                        if action == "forward"
                        else CAMERA_BACKWARD_DIRECTION
                    )
                else:
                    positions, _angles = planner.next_turn_frame(
                        action == "right"
                    )
                margins.append(self._body_origin_margin(stance_legs, positions))

            observed_minimum[action] = min(margins)
            self.assertGreater(observed_minimum[action], 0.0, action)

        self.assertAlmostEqual(67.9577, observed_minimum["forward"], places=3)
        self.assertAlmostEqual(67.9577, observed_minimum["backward"], places=3)
        self.assertGreaterEqual(observed_minimum["left"], 85.6)
        self.assertGreaterEqual(observed_minimum["right"], 85.6)

    def test_planted_feet_preserve_pair_distances_from_startup_through_cruise(self):
        # All stance feet belong to one rigid ground plane. Their pairwise
        # distances must stay fixed for translation AND rotation, even while
        # entering ripple/wave from neutral with different stance-foot ages.
        for mode in GAIT_PHASE_GROUPS:
            for action in ("forward", "diagonal", "left", "right"):
                planner = TripodGaitPlanner(gait_mode=mode)
                for frame in range(planner.cycle_frame_count * 4):
                    supports = planner.PHASES[planner.phase_index][1]
                    previous = list(planner.last_output_pos)
                    if action == "forward":
                        positions, angles = planner.next_frame(-1.0)
                    elif action == "diagonal":
                        positions, angles = planner.next_vector_frame(-0.707, 0.707)
                    else:
                        positions, angles = planner.next_turn_frame(action == "right")
                    self.assertIsNotNone(to_servo_commands(angles), (mode, action, frame))
                    self.assertGreater(self._support_polygon_margin(supports, positions), 0)
                    for first in supports:
                        for second in supports:
                            def separation(feet):
                                return math.dist(
                                    (LEG_CONFIG[first][2] + feet[first][0],
                                     LEG_CONFIG[first][3] + feet[first][1]),
                                    (LEG_CONFIG[second][2] + feet[second][0],
                                     LEG_CONFIG[second][3] + feet[second][1]))
                            self.assertAlmostEqual(separation(previous), separation(positions),
                                                   places=8, msg=(mode, action, frame))

    def test_all_gaits_remain_safe_and_bounded_across_multiple_cycles(self):
        for action in ("forward", "backward", "left", "right"):
            planner = TripodGaitPlanner()
            previous_commands = to_servo_commands(
                solve_all([neutral_foot(leg_idx) for leg_idx in range(6)])
            )
            self.assertIsNotNone(previous_commands)

            for frame_index in range(STEPS * 2 * 10):
                if action in ("forward", "backward"):
                    positions, angles = planner.next_frame(
                        CAMERA_FORWARD_DIRECTION
                        if action == "forward"
                        else CAMERA_BACKWARD_DIRECTION
                    )
                else:
                    positions, angles = planner.next_turn_frame(action == "right")

                commands = to_servo_commands(angles)
                self.assertIsNotNone(commands, (action, frame_index))
                self.assertTrue(all(
                    math.isfinite(value)
                    for position in positions
                    for value in position
                ))
                max_delta = max(
                    abs(commands[leg][joint] - previous_commands[leg][joint])
                    for leg in range(6)
                    for joint in range(3)
                )
                self.assertLessEqual(max_delta, 12.0, (action, frame_index, max_delta))
                previous_commands = commands

    def test_phase_and_cycle_seams_do_not_jump(self):
        planner = TripodGaitPlanner()
        previous_positions = list(planner.last_output_pos)

        for frame_index in range(STEPS * 2 * 4):
            positions, _ = planner.next_frame(1.0)
            max_foot_delta = max(
                math.dist(positions[leg], previous_positions[leg])
                for leg in range(6)
            )
            self.assertLessEqual(
                max_foot_delta,
                11.0,
                (frame_index, max_foot_delta),
            )
            previous_positions = positions

    def test_direction_change_after_aborted_phase_is_bounded(self):
        for frames_before_change in (1, STEPS // 2, STEPS, STEPS + 3, STEPS * 2 - 1):
            planner = TripodGaitPlanner()
            previous_commands = None
            for _ in range(frames_before_change):
                _, angles = planner.next_frame(1.0)
                previous_commands = to_servo_commands(angles)

            planner.abort_phase()
            _, reversed_angles = planner.next_frame(-1.0)
            reversed_commands = to_servo_commands(reversed_angles)
            self.assertIsNotNone(previous_commands)
            self.assertIsNotNone(reversed_commands)
            max_delta = max(
                abs(reversed_commands[leg][joint] - previous_commands[leg][joint])
                for leg in range(6)
                for joint in range(3)
            )
            self.assertLessEqual(max_delta, 5.0, (frames_before_change, max_delta))

    def test_stand_lands_lifted_feet_before_recentering(self):
        planner = TripodGaitPlanner()
        for _ in range(STEPS // 2):
            planner.next_frame(1.0)
        starts = list(planner.last_output_pos)

        frames = [positions for positions, _angles in planner.stand_frames()]

        self.assertEqual(STAND_STEPS * 3 + 1, len(frames))
        touchdown = frames[STAND_STEPS - 1]
        for leg in range(6):
            self.assertAlmostEqual(starts[leg][0], touchdown[leg][0])
            self.assertAlmostEqual(starts[leg][1], touchdown[leg][1])
            self.assertAlmostEqual(neutral_foot(leg)[2], touchdown[leg][2])
        for leg in range(6):
            self.assertEqual(neutral_foot(leg), frames[-1][leg])

    def test_stand_repositions_only_lifted_group_and_keeps_support_stationary(self):
        for mode in GAIT_PHASE_GROUPS:
            planner = TripodGaitPlanner(gait_mode=mode)
            for _ in range(planner.cycle_frame_count * 2 + STEPS // 2):
                planner.next_vector_frame(-0.707, 0.707)
            starts = list(planner.last_output_pos)
            frames = list(planner.stand_frames())
            self.assertLessEqual(len(frames), STAND_STEPS * 3 + 1)
            previous = starts
            for index, (positions, angles) in enumerate(frames):
                self.assertIsNotNone(to_servo_commands(angles), (mode, index))
                supports = []
                for leg in range(6):
                    if abs(positions[leg][2] + BODY_HEIGHT) < 1e-9:
                        supports.append(leg)
                        if abs(previous[leg][2] + BODY_HEIGHT) < 1e-9:
                            self.assertAlmostEqual(previous[leg][0], positions[leg][0])
                            self.assertAlmostEqual(previous[leg][1], positions[leg][1])
                self.assertGreaterEqual(len(supports), 3)
                self.assertGreater(self._support_polygon_margin(supports, positions), 0)
                previous = positions
            self.assertEqual([neutral_foot(leg) for leg in range(6)], frames[-1][0])

    def test_stand_at_neutral_skips_unnecessary_waits_and_lifts(self):
        for mode in GAIT_PHASE_GROUPS:
            frames = list(TripodGaitPlanner(gait_mode=mode).stand_frames())
            self.assertEqual(1, len(frames))
            self.assertEqual([neutral_foot(leg) for leg in range(6)], frames[0][0])

    def test_direction_change_after_cancelled_first_cycle_lands_before_reversing(self):
        gait = TripodGait(FakeSerial([]))
        def send_frame(_angles, _stop_requested=None):
            return False
        with patch.object(gait, "_send_frame", side_effect=send_frame):
            self.assertFalse(gait.step(-1.0))
        self.assertEqual("WALK", gait.active_action)
        with patch.object(gait, "_stand_frames", return_value=False) as stand:
            self.assertFalse(gait.step(1.0))
            stand.assert_called_once()

    def test_cancelled_stand_does_not_advance_an_unsent_frame(self):
        gait = TripodGait(FakeSerial([]))
        for _ in range(STEPS // 2):
            gait.planner.next_frame(-1.0)
        previous = list(gait.planner.last_output_pos)
        self.assertFalse(gait.stand(stop_requested=lambda: True))
        self.assertEqual(previous, gait.planner.last_output_pos)
        self.assertEqual([], gait.ser.writes)

    def test_arduino_simulation_gait_table_matches_planner(self):
        header_path = (
            Path(__file__).resolve().parents[1]
            / "Arduino" / "ARES" / "simulation_gait.h"
        )
        header = header_path.read_text(encoding="utf-8")
        def read_table(name):
            table_body = header.split(
                f"const int16_t {name}", 1
            )[1].split("PROGMEM = {", 1)[1].split("};", 1)[0]
            return [
                [int(value) for value in re.findall(r"-?\d+", line)]
                for line in table_body.splitlines()
                if "{" in line
            ]

        for name, direction in (
            ("SIM_GAIT_COMMANDS", CAMERA_BACKWARD_DIRECTION),
            ("SIM_GAIT_CAMERA_FORWARD_COMMANDS", CAMERA_FORWARD_DIRECTION),
        ):
            planner = TripodGaitPlanner()
            expected = []
            for _ in range(STEPS * 3):
                _, angles = planner.next_frame(direction)
                commands = to_servo_commands(angles)
                self.assertIsNotNone(commands)
                expected.append([
                    round(value * 10)
                    for leg_commands in commands
                    for value in leg_commands
                ])

            self.assertEqual(expected, read_table(name))

    def test_camera_side_is_canonical_cli_forward(self):
        gait = Mock()

        run_action(gait, "walk")
        gait.step.assert_called_once_with(direction=CAMERA_FORWARD_DIRECTION)
        gait.reset_mock()
        run_action(gait, "backward")
        gait.step.assert_called_once_with(direction=CAMERA_BACKWARD_DIRECTION)

        gait.reset_mock()
        run_action(gait, "strafe-left")
        gait.move_vector.assert_called_once_with(0.0, -1.0)
        gait.reset_mock()
        run_action(gait, "strafe-right")
        gait.move_vector.assert_called_once_with(0.0, 1.0)
        gait.reset_mock()
        run_action(gait, "vector", -0.6, 0.8)
        gait.move_vector.assert_called_once_with(-0.6, 0.8)

    def test_operator_directions_match_camera_axes_from_planted_feet(self):
        # Infer body motion from planted feet, independently of command labels.
        # Camera forward is -X. With +Z up, Z cross forward gives left = -Y.
        camera_forward = (-1.0, 0.0)
        camera_left = (-camera_forward[1], camera_forward[0])
        for mode in GAIT_PHASE_GROUPS:
            for action in ("walk", "backward", "turn-left", "turn-right",
                           "strafe-left", "strafe-right"):
                with self.subTest(mode=mode, action=action):
                    planner = TripodGaitPlanner(gait_mode=mode)
                    supports = planner.PHASES[0][1]
                    before = [(neutral_foot(i)[0] + LEG_CONFIG[i][2],
                               neutral_foot(i)[1] + LEG_CONFIG[i][3]) for i in supports]
                    final_positions = []

                    def advance(frame):
                        for _ in range(STEPS):
                            positions, angles = frame()
                            self.assertIsNotNone(to_servo_commands(angles))
                        final_positions[:] = positions

                    gait = Mock()
                    gait.step.side_effect = lambda direction: advance(
                        lambda: planner.next_frame(direction))
                    gait.turn.side_effect = lambda clockwise: advance(
                        lambda: planner.next_turn_frame(clockwise))
                    gait.move_vector.side_effect = lambda x, y: advance(
                        lambda: planner.next_vector_frame(x, y))
                    run_action(gait, action)
                    after = [(final_positions[i][0] + LEG_CONFIG[i][2],
                              final_positions[i][1] + LEG_CONFIG[i][3]) for i in supports]
                    if action.startswith("turn-"):
                        # Planted feet rotate opposite to the body around its origin.
                        cross = sum(a[0] * b[1] - a[1] * b[0] for a, b in zip(before, after))
                        dot = sum(a[0] * b[0] + a[1] * b[1] for a, b in zip(before, after))
                        body_yaw = -math.atan2(cross, dot)
                        self.assertGreater(body_yaw * (1 if action == "turn-left" else -1), 0)
                    else:
                        delta = tuple(sum(a[axis] - b[axis] for a, b in zip(before, after))
                                      / len(supports) for axis in (0, 1))
                        axis = camera_left if action.startswith("strafe-") else camera_forward
                        sign = 1 if action in ("walk", "strafe-left") else -1
                        self.assertGreater(sign * sum(x * y for x, y in zip(delta, axis)), 0)
                        self.assertAlmostEqual(delta[0] * axis[1] - delta[1] * axis[0], 0)

    def test_ares_n_w_and_g_use_selected_camera_forward_gait_table(self):
        source = (
            Path(__file__).resolve().parents[1]
            / "Arduino" / "ARES" / "ARES.ino"
        ).read_text(encoding="utf-8")
        one_cycle = source.split("void runOneSimulationCycle()", 1)[1].split(
            "void runContinuousSimulationGait()", 1
        )[0]
        continuous = source.split(
            "void runContinuousSimulationGait()", 1
        )[1].split("uint32_t calibrationChecksum", 1)[0]
        single_frame = source.split(
            "bool applySimulationFrame(uint16_t frameIndex)", 1
        )[1].split("bool executeNextSimulationFrame()", 1)[0]

        selection = source.split("void selectGait(uint8_t mode)", 1)[1].split(
            "Adafruit_PWMServoDriver &driverFor", 1
        )[0]
        self.assertRegex(
            selection,
            r"selectedGaitCommands\s*=\s*mode == 2\s*\? RIPPLE_COMMANDS"
            r"\s*: mode == 3\s*\? WAVE_COMMANDS\s*: SIM_GAIT_CAMERA_FORWARD_COMMANDS;",
        )
        for body, frame_index in ((one_cycle, "frame"), (single_frame, "frameIndex")):
            with self.subTest(frame_index=frame_index):
                self.assertRegex(
                    body,
                    r"applySimulationFrameFromTable\(\s*selectedGaitCommands,\s*"
                    + frame_index + r",\s*selectedGaitFrameCount\)",
                )
                self.assertNotIn("SIM_GAIT_COMMANDS", body)
        self.assertIn("executeNextSimulationFrame()", continuous)

    def test_webots_uses_camera_forward_frames_and_projection(self):
        source = (
            Path(__file__).resolve().parents[1]
            / "controllers" / "hexapod_controller" / "hexapod_controller.py"
        ).read_text(encoding="utf-8")

        self.assertIn(
            "planner.next_frame(CAMERA_FORWARD_DIRECTION)", source
        )
        self.assertIn(
            "planner.next_frame(CAMERA_BACKWARD_DIRECTION)", source
        )
        self.assertIn("reference_yaw + 180.0", source)

    def test_handshake_accepts_ready_arduino(self):
        serial = FakeSerial([b"ACK:HELLO\n"])
        perform_handshake(serial, timeout=0.1)
        self.assertIn(b"HELLO\n", serial.writes)

    def test_handshake_retries_during_pre_arm_imu_warmup(self):
        serial = FakeSerial([
            b"NACK:HELLO:IMU_WARMING_UP\n",
            b"ACK:HELLO\n",
        ])

        perform_handshake(serial, timeout=0.1)

        self.assertTrue(serial.writes)
        self.assertEqual({b"HELLO\n"}, set(serial.writes))

    def test_imu_off_handshake_requires_exact_extended_ack(self):
        serial = FakeSerial([b"ACK:HELLO:IMU_OFF\n"])

        perform_handshake(serial, timeout=0.1, enable_imu=False)

        self.assertTrue(serial.writes)
        self.assertEqual({b"HELLO:IMU_OFF\n"}, set(serial.writes))

    def test_imu_off_handshake_never_falls_back_to_legacy_hello(self):
        serial = FakeSerial([b"NACK:NO_HANDSHAKE\n"])

        with self.assertRaisesRegex(RuntimeError, "NO_HANDSHAKE"):
            perform_handshake(serial, timeout=0.1, enable_imu=False)

        self.assertTrue(serial.writes)
        self.assertEqual({b"HELLO:IMU_OFF\n"}, set(serial.writes))

    def test_imu_off_handshake_rejects_legacy_ack(self):
        serial = FakeSerial([b"ACK:HELLO\n"])

        with self.assertRaisesRegex(RuntimeError, "모드 불일치"):
            perform_handshake(serial, timeout=0.1, enable_imu=False)

        self.assertEqual({b"HELLO:IMU_OFF\n"}, set(serial.writes))

    def test_imu_off_handshake_accumulates_partial_ack_after_noise(self):
        serial = FakeSerial([
            b"ARES_READY\r\nACK:HELLO:",
            b"IMU_OFF\n",
        ])

        perform_handshake(serial, timeout=0.1, enable_imu=False)

        self.assertEqual({b"HELLO:IMU_OFF\n"}, set(serial.writes))

    def test_imu_off_handshake_timeout_sends_only_extended_hello(self):
        serial = FakeSerial([])

        with self.assertRaisesRegex(RuntimeError, "핸드셰이크 실패"):
            perform_handshake(serial, timeout=0.01, enable_imu=False)

        self.assertTrue(serial.writes)
        self.assertEqual({b"HELLO:IMU_OFF\n"}, set(serial.writes))

    def test_imu_env_is_strict_and_defaults_enabled(self):
        with patch.dict(os.environ, {}, clear=True):
            self.assertTrue(_strict_env_bool("ARES_ENABLE_IMU", True))
        for value, expected in (("true", True), ("ON", True),
                                ("false", False), ("0", False)):
            with self.subTest(value=value), patch.dict(
                    os.environ, {"ARES_ENABLE_IMU": value}, clear=True):
                self.assertIs(
                    expected, _strict_env_bool("ARES_ENABLE_IMU", True)
                )
        with patch.dict(
                os.environ, {"ARES_ENABLE_IMU": "disabled"}, clear=True):
            with self.assertRaisesRegex(ValueError, "ARES_ENABLE_IMU"):
                _strict_env_bool("ARES_ENABLE_IMU", True)

    def test_posture_cannot_be_enabled_when_imu_is_disabled(self):
        with self.assertRaisesRegex(ValueError, "ARES_POSTURE_ENABLED"):
            validate_imu_posture_configuration(False, True)
        validate_imu_posture_configuration(False, False)
        validate_imu_posture_configuration(True, True)

    def test_handshake_rejects_servo_hardware_failure(self):
        serial = FakeSerial([b"NACK:HELLO:SERVO_HW\n"])
        with self.assertRaisesRegex(RuntimeError, "SERVO_HW"):
            perform_handshake(serial, timeout=0.1)

    def test_handshake_rejects_missing_calibration_in_both_imu_modes(self):
        for enable_imu in (True, False):
            with self.subTest(enable_imu=enable_imu):
                serial = FakeSerial([b"NACK:HELLO:CALIBRATION_REQUIRED\n", b"ACK:HELLO\n"])
                with self.assertRaisesRegex(RuntimeError, "CALIBRATION_REQUIRED.*보정값"):
                    perform_handshake(serial, timeout=0.1, enable_imu=enable_imu)
                self.assertEqual([b"HELLO\n" if enable_imu else b"HELLO:IMU_OFF\n"], serial.writes)

    def test_gait_stops_after_frame_nack(self):
        serial = FakeSerial([])
        gait = TripodGait(serial, ack_waiter=lambda _seq, _timeout: (False, "SERVO_HW"))

        with self.assertRaisesRegex(RuntimeError, "SERVO_HW"):
            gait.step()

        self.assertEqual(1, len(serial.writes))

    def test_gait_retries_same_frame_within_limit_then_stops_after_timeout(self):
        serial = FakeSerial([])
        gait = TripodGait(serial, ack_waiter=lambda _seq, _timeout: (False, "ACK_TIMEOUT"))

        with self.assertRaisesRegex(RuntimeError, "ACK_TIMEOUT"):
            gait.step()

        self.assertEqual(5, len(serial.writes))
        self.assertTrue(all(value == serial.writes[0]
                            for value in serial.writes))

    def test_gait_accepts_ack_from_same_sequence_retry(self):
        serial = FakeSerial([])
        responses = iter(((False, "ACK_TIMEOUT"), (True, None)))
        waits = []

        def wait(sequence, timeout):
            waits.append((sequence, timeout))
            return next(responses)

        gait = TripodGait(serial, ack_waiter=wait)
        with patch("gait.GAIT_SPEED", 0.0):
            self.assertTrue(gait._send_frame(
                solve_all([neutral_foot(index) for index in range(6)])
            ))

        self.assertEqual(2, len(serial.writes))
        self.assertEqual(serial.writes[0], serial.writes[1])
        self.assertEqual([1, 1], [sequence for sequence, _ in waits])
        self.assertLessEqual(waits[0][1], 0.20)
        self.assertLessEqual(waits[1][1], 0.20)

    def test_gait_retries_detected_wire_corruption_once(self):
        neutral = solve_all([neutral_foot(index) for index in range(6)])
        for first_reason in ("BAD_SHAPE", "ANGLE_RANGE", "CHECKSUM"):
            with self.subTest(reason=first_reason):
                serial = FakeSerial([])
                responses = iter(((False, first_reason), (True, None)))
                gait = TripodGait(
                    serial,
                    ack_waiter=lambda _sequence, _timeout: next(responses),
                )
                with patch("gait.GAIT_SPEED", 0.0):
                    self.assertTrue(gait._send_frame(neutral))
                self.assertEqual(2, len(serial.writes))
                self.assertEqual(serial.writes[0], serial.writes[1])

    def test_angle_frame_contains_valid_fnv_checksum(self):
        frame = build_angle_frame(
            solve_all([neutral_foot(index) for index in range(6)]), 17
        ).rstrip("\n")
        prefix, checksum_text = frame.rsplit(',"crc":', 1)
        checksum = 2166136261
        for value in prefix.encode("ascii"):
            checksum ^= value
            checksum = (checksum * 16777619) & 0xFFFFFFFF
        self.assertEqual(checksum, int(checksum_text[:-1]))

    def test_posture_diagnostic_commits_only_after_frame_ack(self):
        neutral_angles = solve_all([neutral_foot(index) for index in range(6)])

        for accepted, expected_state in ((True, "ACTIVE"), (False, "INVALID")):
            gait = TripodGait(
                FakeSerial([]),
                ack_waiter=lambda _seq, _timeout, value=accepted:
                    (value, None if value else "ACK_TIMEOUT"),
            )
            diagnostics = PostureDiagnostics()
            gait.planner.posture_diagnostics = diagnostics
            gait.planner.posture_compensator = types.SimpleNamespace(enabled=True)
            gait.planner._set_pending_posture(  # pylint: disable=protected-access
                PostureCorrection(roll_deg=1.0, pitch_deg=-1.0, state="ACTIVE"),
                1.0,
            )

            with patch("gait.GAIT_SPEED", 0.0):
                if accepted:
                    self.assertTrue(gait._send_frame(neutral_angles))
                else:
                    with self.assertRaisesRegex(RuntimeError, "ACK_TIMEOUT"):
                        gait._send_frame(neutral_angles)

            snapshot = diagnostics.snapshot()
            self.assertEqual(expected_state, snapshot.state)
            if accepted:
                self.assertEqual((1.0, -1.0),
                                 (snapshot.roll_deg, snapshot.pitch_deg))
            else:
                self.assertEqual((0.0, 0.0),
                                 (snapshot.roll_deg, snapshot.pitch_deg))

    def test_frame_nack_retains_last_acknowledged_applied_correction(self):
        responses = iter(((True, None), (False, "SERVO_HW")))
        gait = TripodGait(
            FakeSerial([]),
            ack_waiter=lambda _seq, _timeout: next(responses),
        )
        diagnostics = PostureDiagnostics()
        gait.planner.posture_diagnostics = diagnostics
        gait.planner.posture_compensator = types.SimpleNamespace(enabled=True)
        neutral_angles = solve_all([neutral_foot(index) for index in range(6)])

        gait.planner._set_pending_posture(  # pylint: disable=protected-access
            PostureCorrection(roll_deg=1.0, pitch_deg=-1.0, state="ACTIVE"),
            1.0,
        )
        with patch("gait.GAIT_SPEED", 0.0):
            self.assertTrue(gait._send_frame(neutral_angles))

        gait.planner._set_pending_posture(  # pylint: disable=protected-access
            PostureCorrection(roll_deg=2.0, pitch_deg=-2.0, state="ACTIVE"),
            1.0,
        )
        with self.assertRaisesRegex(RuntimeError, "SERVO_HW"):
            gait._send_frame(neutral_angles)

        snapshot = diagnostics.snapshot()
        self.assertEqual("INVALID", snapshot.state)
        self.assertEqual((1.0, -1.0),
                         (snapshot.roll_deg, snapshot.pitch_deg))

    def test_stop_request_aborts_phase_without_sending_more_frames(self):
        serial = FakeSerial([])
        gait = TripodGait(serial)
        stop_checks = 0

        def stop_requested():
            nonlocal stop_checks
            stop_checks += 1
            return stop_checks >= 3

        with patch("gait.GAIT_SPEED", 0.0), patch("gait.time.sleep", return_value=None):
            completed = gait.step(stop_requested=stop_requested)

        self.assertFalse(completed)
        self.assertEqual(0, gait.planner.frame_index)
        self.assertEqual(gait.planner.last_output_pos, gait.planner.foot_pos)
        self.assertLessEqual(len(serial.writes), 1)

    def test_ack_tracker_drops_responses_across_connections(self):
        tracker = FrameAckTracker()
        tracker.enable()
        self.assertTrue(tracker.feed_line("ACK:FRAME:1"))
        tracker.disable()
        # A receiver from the closed serial connection may finish one late read.
        self.assertTrue(tracker.feed_line("ACK:FRAME:2"))
        tracker.enable()

        self.assertEqual((False, "ACK_TIMEOUT"), tracker.wait(1, timeout=0.001))
        self.assertEqual((False, "ACK_TIMEOUT"), tracker.wait(2, timeout=0.001))

    def test_ack_wait_is_cancelled_when_connection_is_disabled(self):
        tracker = FrameAckTracker()
        tracker.enable()
        result = []
        waiter = threading.Thread(
            target=lambda: result.append(tracker.wait(7, timeout=1.0))
        )
        waiter.start()
        tracker.disable()
        waiter.join(timeout=0.1)

        self.assertFalse(waiter.is_alive())
        self.assertEqual([(False, "ACK_TRACKER_DISABLED")], result)

    def test_late_ack_from_old_receiver_is_ignored_after_reconnect(self):
        tracker = FrameAckTracker()
        old_generation = tracker.enable()
        tracker.disable(old_generation)
        new_generation = tracker.enable()

        self.assertTrue(
            tracker.feed_line("ACK:FRAME:1", old_generation)
        )
        self.assertEqual(
            (False, "ACK_TIMEOUT"),
            tracker.waiter(new_generation)(1, timeout=0.001),
        )
        self.assertTrue(
            tracker.feed_line("ACK:FRAME:1", new_generation)
        )
        self.assertEqual(
            (True, None), tracker.waiter(new_generation)(1, timeout=0.001)
        )

    def test_old_waiter_cannot_consume_new_connection_ack(self):
        tracker = FrameAckTracker()
        old_generation = tracker.enable()
        old_waiter = tracker.waiter(old_generation)
        tracker.disable(old_generation)
        new_generation = tracker.enable()
        tracker.feed_line("ACK:FRAME:1", new_generation)

        self.assertEqual(
            (False, "ACK_TRACKER_STALE_CONNECTION"),
            old_waiter(1, timeout=0.001),
        )
        self.assertEqual(
            (True, None), tracker.waiter(new_generation)(1, timeout=0.001)
        )

    def test_angle_normalization_is_bounded_and_rejects_non_finite_input(self):
        self.assertEqual(1.0, normalize_degrees(360_000_001.0))
        unsafe_angles = [(float("inf"), 0.0, 0.0)] * 6
        self.assertIsNone(build_angle_frame(unsafe_angles))


class MotionAppliedCallbackTest(unittest.TestCase):
    def setUp(self):
        self.hold_patch = patch("gait.GAIT_SPEED", 0.0)
        self.speed_patch = patch("gait.MAX_JOINT_SPEED_DEG_S", float("inf"))
        self.hold_patch.start()
        self.speed_patch.start()
        self.addCleanup(self.hold_patch.stop)
        self.addCleanup(self.speed_patch.stop)

    def test_notifies_after_first_ack_before_remaining_cycle(self):
        serial = FakeSerial([])
        events = []
        def acknowledge(sequence, _timeout):
            events.append(("ACK", sequence))
            return True, None
        gait = TripodGait(serial, ack_waiter=acknowledge, gait_mode="WAVE")
        gait.motion_applied_callback = lambda: events.append(("APPLIED", len(serial.writes)))
        self.assertTrue(gait.step())
        self.assertEqual([("ACK", 1), ("APPLIED", 1), ("ACK", 2)], events[:3])
        self.assertEqual(1, sum(event[0] == "APPLIED" for event in events))
        self.assertEqual(gait.planner.cycle_frame_count, len(serial.writes))

    def test_neutral_preparation_and_stand_do_not_notify_motion(self):
        serial = FakeSerial([])
        gait = TripodGait(serial, ack_waiter=lambda *_: (True, None))
        applied_at = []
        gait.motion_applied_callback = lambda: applied_at.append(len(serial.writes))
        self.assertTrue(gait.stand())
        self.assertEqual([], applied_at)
        serial.writes.clear()
        gait.active_action = "BACKWARD"
        self.assertTrue(gait.step(CAMERA_FORWARD_DIRECTION))
        # One neutral ACK precedes the first frame of the new direction.
        self.assertEqual([2], applied_at)

    def test_nack_or_ack_timeout_does_not_notify(self):
        for reason in ("SERVO_HW", "ACK_TIMEOUT"):
            gait = TripodGait(FakeSerial([]), ack_waiter=lambda *_, value=reason: (False, value))
            callback = Mock()
            gait.motion_applied_callback = callback
            with self.assertRaisesRegex(RuntimeError, reason):
                gait.step()
            callback.assert_not_called()

    def test_cancelled_first_frame_does_not_notify(self):
        for cancel_during_hold in (False, True):
            state = {"cancelled": not cancel_during_hold}
            def acknowledge(*_):
                state["cancelled"] = True
                return True, None
            gait = TripodGait(FakeSerial([]), ack_waiter=acknowledge)
            callback = Mock()
            gait.motion_applied_callback = callback
            with patch("gait.GAIT_SPEED", 0.08):
                self.assertFalse(gait.step(stop_requested=lambda: state["cancelled"]))
            callback.assert_not_called()

    def test_unacknowledged_direct_serial_does_not_notify(self):
        gait = TripodGait(FakeSerial([]))
        callback = Mock()
        gait.motion_applied_callback = callback
        self.assertTrue(gait.step())
        callback.assert_not_called()

    def test_later_frame_failure_still_propagates_after_one_notification(self):
        responses = iter(((True, None), (False, "SERVO_HW")))
        gait = TripodGait(FakeSerial([]), ack_waiter=lambda *_: next(responses))
        callback = Mock()
        gait.motion_applied_callback = callback
        with self.assertRaisesRegex(RuntimeError, "SERVO_HW"):
            gait.step()
        callback.assert_called_once_with()


if __name__ == "__main__":
    unittest.main()
