import json
import math
import re
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

from gait import (
    BODY_HEIGHT,
    FRAME_HOLD_AFTER_ACK_SEC,
    STEP_HEIGHT,
    STEPS,
    STAND_STEPS,
    FrameAckTracker,
    TripodGait,
    TripodGaitPlanner,
    build_angle_frame,
    neutral_foot,
    normalize_degrees,
    perform_handshake,
    support_trajectory,
    smooth_progress,
    swing_trajectory,
    to_servo_commands,
)
from IK import solve_all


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
    def test_arduino_and_pi_share_120ms_frame_hold_contract(self):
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
        self.assertEqual(120, int(arduino_hold.group(1)))
        self.assertEqual(
            int(arduino_hold.group(1)),
            round(FRAME_HOLD_AFTER_ACK_SEC * 1000),
        )
        self.assertEqual(36, int(frame_count.group(1)))
        self.assertAlmostEqual(
            4.32,
            int(frame_count.group(1)) * FRAME_HOLD_AFTER_ACK_SEC,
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

    def test_swing_uses_antdroid_transfer_midpoint(self):
        start = (0.0, 0.0, -BODY_HEIGHT)
        end = (40.0, 0.0, -BODY_HEIGHT)
        transfer = (0.0, 0.0, -BODY_HEIGHT)

        self.assertEqual(
            (0.0, 0.0, -BODY_HEIGHT + STEP_HEIGHT),
            swing_trajectory(start, end, 0.5, transfer),
        )
        middle = swing_trajectory(start, end, 0.75, transfer)
        self.assertAlmostEqual(20.0, middle[0])
        self.assertAlmostEqual(0.0, middle[1])
        self.assertAlmostEqual(-BODY_HEIGHT + STEP_HEIGHT * 0.5, middle[2])
        self.assertEqual(
            end,
            swing_trajectory(start, end, 1.0, transfer),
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
                    _, angles = planner.next_frame(1.0 if action == "forward" else -1.0)
                else:
                    _, angles = planner.next_turn_frame(action == "right")

                frame = build_angle_frame(angles, sequence)
                self.assertIsNotNone(frame, (action, sequence))
                payload = json.loads(frame)
                self.assertEqual(sequence, payload["seq"])
                self.assertEqual(3, len(payload["L"]))
                self.assertEqual(3, len(payload["R"]))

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
                        1.0 if action == "forward" else -1.0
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

        self.assertEqual(STAND_STEPS * 2, len(frames))
        touchdown = frames[STAND_STEPS - 1]
        for leg in range(6):
            self.assertAlmostEqual(starts[leg][0], touchdown[leg][0])
            self.assertAlmostEqual(starts[leg][1], touchdown[leg][1])
            self.assertAlmostEqual(neutral_foot(leg)[2], touchdown[leg][2])
        for leg in range(6):
            self.assertEqual(neutral_foot(leg), frames[-1][leg])

    def test_arduino_simulation_gait_table_matches_planner(self):
        header_path = (
            Path(__file__).resolve().parents[1]
            / "Arduino" / "ARES" / "simulation_gait.h"
        )
        header = header_path.read_text(encoding="utf-8")
        table_body = header.split("PROGMEM = {", 1)[1].rsplit("};", 1)[0]
        actual = [
            [int(value) for value in re.findall(r"-?\d+", line)]
            for line in table_body.splitlines()
            if "{" in line
        ]

        planner = TripodGaitPlanner()
        expected = []
        for _ in range(36):
            _, angles = planner.next_frame(1.0)
            commands = to_servo_commands(angles)
            self.assertIsNotNone(commands)
            expected.append([
                round(value * 10)
                for leg_commands in commands
                for value in leg_commands
            ])

        self.assertEqual(expected, actual)

    def test_handshake_accepts_ready_arduino(self):
        serial = FakeSerial([b"ACK:HELLO\n"])
        perform_handshake(serial, timeout=0.1)
        self.assertIn(b"HELLO\n", serial.writes)

    def test_handshake_rejects_servo_hardware_failure(self):
        serial = FakeSerial([b"NACK:HELLO:SERVO_HW\n"])
        with self.assertRaisesRegex(RuntimeError, "SERVO_HW"):
            perform_handshake(serial, timeout=0.1)

    def test_gait_stops_after_frame_nack(self):
        serial = FakeSerial([])
        gait = TripodGait(serial, ack_waiter=lambda _seq, _timeout: (False, "SERVO_HW"))

        with self.assertRaisesRegex(RuntimeError, "SERVO_HW"):
            gait.step()

        self.assertEqual(1, len(serial.writes))

    def test_gait_stops_after_ack_timeout(self):
        serial = FakeSerial([])
        gait = TripodGait(serial, ack_waiter=lambda _seq, _timeout: (False, "ACK_TIMEOUT"))

        with self.assertRaisesRegex(RuntimeError, "ACK_TIMEOUT"):
            gait.step()

        self.assertEqual(1, len(serial.writes))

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


if __name__ == "__main__":
    unittest.main()
