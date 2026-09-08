import unittest
from unittest.mock import patch

from gait import (CAMERA_BACKWARD_DIRECTION, CAMERA_FORWARD_DIRECTION, STEPS,
                  TripodGait, TripodGaitPlanner, to_servo_commands)
from posture import (
    AttitudeState,
    PostureCompensator,
    PostureConfig,
    PostureCorrection,
    PostureDiagnostics,
)


class FixedCompensator:
    enabled = True

    def __init__(self, roll_deg, pitch_deg, state="ACTIVE"):
        self.correction = PostureCorrection(
            roll_deg=roll_deg,
            pitch_deg=pitch_deg,
            state=state,
        )

    def next_correction(self):
        return self.correction

    apply = staticmethod(PostureCompensator.apply)


class RecordingCompensator(FixedCompensator):
    def __init__(self):
        super().__init__(3.0, 3.0)
        self.scales = []

    def apply(self, positions, leg_config, correction):
        self.scales.append(correction.roll_deg / self.correction.roll_deg)
        return list(positions)


class WriteSerial:
    def __init__(self):
        self.writes = []

    def write(self, value):
        self.writes.append(value)
        return len(value)


class PostureGaitIntegrationTest(unittest.TestCase):
    def test_diagnostic_snapshot_reports_disabled_and_source_health(self):
        diagnostics = PostureDiagnostics()
        disabled = TripodGaitPlanner(
            PostureCompensator(config=PostureConfig(enabled=False)),
            diagnostics=diagnostics,
        )
        disabled.next_frame(1.0)
        self.assertEqual(
            (False, "DISABLED", 0.0, 0.0, 0.0),
            tuple(vars(disabled.posture_snapshot()).values()),
        )

        for source_state in ("ACTIVE", "STALE", "INVALID"):
            planner = TripodGaitPlanner(
                FixedCompensator(1.0, -2.0, source_state),
                diagnostics=diagnostics,
            )
            planner.next_frame(1.0)
            planner.commit_posture()
            snapshot = planner.posture_snapshot()
            self.assertTrue(snapshot.enabled)
            self.assertEqual(source_state, snapshot.state)
            self.assertEqual(1.0, snapshot.scale)
            self.assertEqual((1.0, -2.0),
                             (snapshot.roll_deg, snapshot.pitch_deg))

    def test_disabled_correction_preserves_exact_legacy_output(self):
        planner = TripodGaitPlanner(PostureCompensator(
            config=PostureConfig(enabled=False)))
        legacy = TripodGaitPlanner(PostureCompensator(
            config=PostureConfig(enabled=False)))
        for _ in range(STEPS * 4):
            positions, angles = planner.next_frame(1.0)
            legacy_positions, legacy_angles = legacy.next_frame(1.0)
            self.assertEqual(legacy_positions, positions)
            self.assertEqual(legacy_angles, angles)
            self.assertEqual(
                to_servo_commands(legacy_angles),
                to_servo_commands(angles),
            )

    def test_posture_does_not_accumulate_into_planner_state(self):
        compensated = TripodGaitPlanner(FixedCompensator(3.0, -3.0))
        nominal = TripodGaitPlanner(PostureCompensator(
            config=PostureConfig(enabled=False)))
        saw_angle_difference = False
        for _ in range(STEPS * 4):
            positions, angles = compensated.next_frame(1.0)
            nominal_positions, nominal_angles = nominal.next_frame(1.0)
            self.assertEqual(nominal_positions, positions)
            self.assertEqual(nominal.foot_pos, compensated.foot_pos)
            self.assertEqual(nominal.last_output_pos, compensated.last_output_pos)
            saw_angle_difference |= angles != nominal_angles
        self.assertTrue(saw_angle_difference)

    def test_all_integer_corrections_to_three_degrees_are_safe(self):
        for roll in range(-3, 4):
            for pitch in range(-3, 4):
                for action in ("forward", "backward", "left", "right"):
                    planner = TripodGaitPlanner(FixedCompensator(roll, pitch))
                    for frame_index in range(STEPS * 2):
                        if action in ("forward", "backward"):
                            _, angles = planner.next_frame(
                                CAMERA_FORWARD_DIRECTION
                                if action == "forward"
                                else CAMERA_BACKWARD_DIRECTION)
                        else:
                            _, angles = planner.next_turn_frame(action == "right")
                        self.assertIsNotNone(
                            to_servo_commands(angles),
                            (roll, pitch, action, frame_index),
                        )

                stand_planner = TripodGaitPlanner(FixedCompensator(roll, pitch))
                for _ in range(STEPS // 2):
                    stand_planner.next_frame(1.0)
                for frame_index, (_positions, angles) in enumerate(
                        stand_planner.stand_frames()):
                    self.assertIsNotNone(
                        to_servo_commands(angles),
                        (roll, pitch, "stand", frame_index),
                    )

    def test_unsafe_correction_backs_off_before_nominal(self):
        compensator = RecordingCompensator()
        planner = TripodGaitPlanner(compensator, diagnostics=PostureDiagnostics())
        safe_commands = [[0.0, 0.0, 0.0] for _ in range(6)]
        with patch("gait.solve_all", return_value=[(0.0, 0.0, 0.0)] * 6), \
                patch("gait.to_servo_commands",
                      side_effect=[None, None, safe_commands]):
            result = planner._solve_positions(planner.foot_pos)

        self.assertEqual([(0.0, 0.0, 0.0)] * 6, result)
        self.assertEqual([1.0, 0.75, 0.5], compensator.scales)
        self.assertEqual(0.5, planner.last_posture_scale)
        planner.commit_posture()
        snapshot = planner.posture_snapshot()
        self.assertEqual("DEGRADED", snapshot.state)
        self.assertEqual(0.5, snapshot.scale)
        self.assertEqual((1.5, 1.5), (snapshot.roll_deg, snapshot.pitch_deg))

    def test_stale_source_outranks_reachability_degradation(self):
        compensator = RecordingCompensator()
        compensator.correction = PostureCorrection(
            roll_deg=3.0, pitch_deg=3.0, state="STALE")
        planner = TripodGaitPlanner(compensator, diagnostics=PostureDiagnostics())
        safe_commands = [[0.0, 0.0, 0.0] for _ in range(6)]
        with patch("gait.solve_all", return_value=[(0.0, 0.0, 0.0)] * 6), \
                patch("gait.to_servo_commands",
                      side_effect=[None, safe_commands]):
            planner._solve_positions(planner.foot_pos)

        planner.commit_posture()
        snapshot = planner.posture_snapshot()
        self.assertEqual("STALE", snapshot.state)
        self.assertEqual(0.75, snapshot.scale)

    def test_invalid_source_also_outranks_reachability_degradation(self):
        compensator = RecordingCompensator()
        compensator.correction = PostureCorrection(
            roll_deg=3.0, pitch_deg=3.0, state="INVALID")
        planner = TripodGaitPlanner(compensator, diagnostics=PostureDiagnostics())
        safe_commands = [[0.0, 0.0, 0.0] for _ in range(6)]
        with patch("gait.solve_all", return_value=[(0.0, 0.0, 0.0)] * 6), \
                patch("gait.to_servo_commands",
                      side_effect=[None, safe_commands]):
            planner._solve_positions(planner.foot_pos)
        planner.commit_posture()
        self.assertEqual("INVALID", planner.posture_snapshot().state)

    def test_diagnostic_commits_only_after_ack_and_failure_is_invalid(self):
        for ack_result, expected_state in (
                ((True, None), "ACTIVE"),
                ((False, "SERVO_HW"), "INVALID"),
                ((False, "ACK_TIMEOUT"), "INVALID")):
            diagnostics = PostureDiagnostics()
            planner = TripodGaitPlanner(
                FixedCompensator(1.0, -1.0), diagnostics=diagnostics)
            _positions, angles = planner.level_stand_frame()
            # IK planning alone must never appear as applied telemetry.
            self.assertEqual("INVALID", diagnostics.snapshot().state)
            gait = TripodGait(WriteSerial(), ack_waiter=lambda *_: ack_result)
            gait.planner = planner
            with patch("gait.GAIT_SPEED", 0.0), \
                    patch("gait.MAX_JOINT_SPEED_DEG_S", float("inf")):
                if ack_result[0]:
                    self.assertTrue(gait._send_frame(angles))
                else:
                    with self.assertRaises(RuntimeError):
                        gait._send_frame(angles)
            snapshot = diagnostics.snapshot()
            self.assertEqual(expected_state, snapshot.state)
            expected_angles = (1.0, -1.0) if ack_result[0] else (0.0, 0.0)
            self.assertEqual(expected_angles,
                             (snapshot.roll_deg, snapshot.pitch_deg))

    def test_serial_write_without_ack_does_not_commit_diagnostic(self):
        diagnostics = PostureDiagnostics()
        planner = TripodGaitPlanner(
            FixedCompensator(1.0, -1.0), diagnostics=diagnostics)
        _positions, angles = planner.level_stand_frame()
        gait = TripodGait(WriteSerial())
        gait.planner = planner
        with patch("gait.GAIT_SPEED", 0.0), \
                patch("gait.MAX_JOINT_SPEED_DEG_S", float("inf")):
            self.assertTrue(gait._send_frame(angles))
        snapshot = diagnostics.snapshot()
        self.assertEqual("INVALID", snapshot.state)
        self.assertEqual((0.0, 0.0), (snapshot.roll_deg, snapshot.pitch_deg))

    def test_failed_ack_retains_last_ack_proven_applied_diagnostic(self):
        diagnostics = PostureDiagnostics()
        compensator = FixedCompensator(1.0, -1.0)
        planner = TripodGaitPlanner(compensator, diagnostics=diagnostics)
        acknowledgements = iter(((True, None), (False, "SERVO_HW")))
        gait = TripodGait(
            WriteSerial(), ack_waiter=lambda *_: next(acknowledgements))
        gait.planner = planner

        with patch("gait.GAIT_SPEED", 0.0), \
                patch("gait.MAX_JOINT_SPEED_DEG_S", float("inf")):
            _positions, angles = planner.level_stand_frame()
            self.assertTrue(gait._send_frame(angles))
            self.assertEqual(
                ("ACTIVE", 1.0, 1.0, -1.0),
                tuple(vars(diagnostics.snapshot()).values())[1:],
            )

            compensator.correction = PostureCorrection(
                roll_deg=2.0, pitch_deg=-2.0, state="ACTIVE")
            _positions, angles = planner.level_stand_frame()
            with self.assertRaises(RuntimeError):
                gait._send_frame(angles)

        failed = diagnostics.snapshot()
        self.assertEqual(
            ("INVALID", 1.0, 1.0, -1.0),
            tuple(vars(failed).values())[1:],
        )

    def test_stationary_leveling_slews_stale_ack_frames_to_zero(self):
        state = AttitudeState()
        self.assertTrue(state.update({
            "seq": 1, "millis": 0, "roll": 3.0, "pitch": -3.0,
            "valid": True,
        }, received_at=0.0))
        compensator = PostureCompensator(state=state, config=PostureConfig(
            enabled=True,
            roll_gain=1.0,
            pitch_gain=1.0,
            deadband_deg=0.0,
            max_correction_deg=3.0,
            slew_deg_s=8.0,
            stale_timeout_sec=0.2,
        ))
        diagnostics = PostureDiagnostics()
        planner = TripodGaitPlanner(compensator, diagnostics=diagnostics)
        serial = WriteSerial()
        gait = TripodGait(serial, ack_waiter=lambda *_: (True, None))
        gait.planner = planner

        for now in (0.0, 0.125):
            with patch("posture.time.monotonic", return_value=now), \
                    patch("gait.GAIT_SPEED", 0.0), \
                    patch("gait.MAX_JOINT_SPEED_DEG_S", float("inf")):
                self.assertTrue(gait.level_stand_once())
        active = planner.posture_snapshot()
        with patch("posture.time.monotonic", return_value=0.5), \
                patch("gait.GAIT_SPEED", 0.0), \
                patch("gait.MAX_JOINT_SPEED_DEG_S", float("inf")):
            self.assertTrue(gait.level_stand_once())
        stale = planner.posture_snapshot()

        self.assertEqual("ACTIVE", active.state)
        self.assertEqual((1.0, -1.0),
                         (active.roll_deg, active.pitch_deg))
        self.assertEqual("STALE", stale.state)
        self.assertEqual((0.0, 0.0),
                         (stale.roll_deg, stale.pitch_deg))
        self.assertEqual(3, len(serial.writes))

    def test_disabled_level_stand_keeps_existing_stop_idle(self):
        serial = WriteSerial()
        gait = TripodGait(serial, ack_waiter=lambda *_: (True, None))
        gait.planner = TripodGaitPlanner(PostureCompensator(
            config=PostureConfig(enabled=False)))
        self.assertFalse(gait.posture_enabled)
        self.assertFalse(gait.level_stand_once())
        self.assertEqual([], serial.writes)

    def test_only_nominal_failure_reaches_existing_gait_error_path(self):
        compensator = RecordingCompensator()
        planner = TripodGaitPlanner(compensator)
        unsafe_angles = [None] * 6
        with patch("gait.solve_all", return_value=unsafe_angles), \
                patch("gait.to_servo_commands", return_value=None):
            result = planner._solve_positions(planner.foot_pos)

        self.assertIs(unsafe_angles, result)
        self.assertEqual([1.0, 0.75, 0.5, 0.25, 0.0], compensator.scales)
        self.assertEqual(0.0, planner.last_posture_scale)


if __name__ == "__main__":
    unittest.main()
