import math
import threading
import unittest

from gait import LEG_CONFIG, neutral_foot
from posture import (
    AttitudeState,
    PostureCompensator,
    PostureConfig,
    PostureCorrection,
    PostureDiagnostics,
)


class AttitudeStateTest(unittest.TestCase):
    def test_accepts_only_finite_uint32_forward_samples(self):
        state = AttitudeState()
        self.assertTrue(state.update(
            {"seq": 10, "millis": 20, "roll": 1.25, "pitch": -2.5},
            received_at=5.0,
        ))
        self.assertFalse(state.update(
            {"seq": 10, "millis": 21, "roll": 2.0, "pitch": 3.0},
            received_at=5.1,
        ))
        self.assertFalse(state.update(
            {"seq": 9, "millis": 22, "roll": 2.0, "pitch": 3.0},
            received_at=5.2,
        ))
        for bad_value in (float("nan"), float("inf"), True, "1"):
            self.assertFalse(state.update(
                {"seq": 11, "millis": 23, "roll": bad_value, "pitch": 0.0},
                received_at=5.3,
            ))
        self.assertFalse(state.update(
            {"seq": 11, "millis": 23, "roll": 0.0, "pitch": 0.0},
            received_at=4.9,
        ))

        snapshot = state.snapshot(now=5.4)
        self.assertEqual(10, snapshot.sequence)
        self.assertAlmostEqual(0.4, snapshot.age_sec)

    def test_sequence_rollover_is_newer_but_half_range_is_not(self):
        state = AttitudeState()
        sample = {"millis": 1, "roll": 0.0, "pitch": 0.0}
        self.assertTrue(state.update({**sample, "seq": 0xFFFFFFFE}, received_at=1.0))
        self.assertTrue(state.update({**sample, "seq": 1}, received_at=1.1))
        self.assertFalse(state.update(
            {**sample, "seq": 0x80000001}, received_at=1.2))
        self.assertEqual(1, state.snapshot(now=1.2).sequence)

    def test_invalid_sensor_sample_is_stored_but_not_fresh(self):
        state = AttitudeState()
        self.assertTrue(state.update(
            {"seq": 1, "millis": 1, "roll": 0.0, "pitch": 0.0,
             "valid": False},
            received_at=2.0,
        ))
        snapshot = state.snapshot(now=2.01)
        self.assertFalse(snapshot.valid)
        self.assertFalse(snapshot.is_fresh(1.0))

    def test_well_formed_invalid_duplicate_is_diagnostic_only(self):
        state = AttitudeState()
        current = {
            "seq": 7, "millis": 90, "roll": 1.5, "pitch": -2.5,
            "valid": True,
        }
        self.assertTrue(state.update(current, received_at=1.0))
        diagnostic = {**current, "valid": False}
        self.assertTrue(state.accepts_invalid_duplicate(diagnostic))
        self.assertFalse(state.accepts_invalid_duplicate({**diagnostic, "seq": 6}))
        self.assertFalse(state.accepts_invalid_duplicate({**diagnostic, "millis": 91}))
        self.assertFalse(state.accepts_invalid_duplicate({**diagnostic, "roll": "bad"}))
        self.assertEqual(7, state.snapshot(now=1.1).sequence)


class PostureCompensatorTest(unittest.TestCase):
    def test_posture_compensation_is_enabled_by_default(self):
        self.assertTrue(PostureConfig().enabled)

    def test_disabled_is_exact_identity(self):
        positions = [neutral_foot(index) for index in range(6)]
        compensator = PostureCompensator(
            AttitudeState(), PostureConfig(enabled=False))
        correction = compensator.next_correction(now=10.0)
        self.assertEqual(PostureCorrection(sequence=None), correction)
        self.assertEqual(
            positions,
            compensator.apply(positions, LEG_CONFIG, correction),
        )

    def test_gain_sign_deadband_clamp_and_slew_are_bounded(self):
        state = AttitudeState()
        state.update(
            {"seq": 1, "millis": 1, "roll": 20.0, "pitch": 10.0},
            received_at=0.0,
        )
        compensator = PostureCompensator(state, PostureConfig(
            enabled=True,
            roll_sign=1.0,
            pitch_sign=-1.0,
            roll_gain=0.5,
            pitch_gain=0.5,
            deadband_deg=1.0,
            max_correction_deg=3.0,
            slew_deg_s=8.0,
            stale_timeout_sec=1.0,
        ))
        first = compensator.next_correction(now=0.0)
        second = compensator.next_correction(now=0.25)
        third = compensator.next_correction(now=0.5)
        self.assertEqual((0.0, 0.0), (first.roll_deg, first.pitch_deg))
        self.assertEqual((2.0, -2.0), (second.roll_deg, second.pitch_deg))
        self.assertEqual((3.0, -3.0), (third.roll_deg, third.pitch_deg))

    def test_stale_sample_slews_back_to_zero(self):
        state = AttitudeState()
        state.update(
            {"seq": 1, "millis": 1, "roll": 10.0, "pitch": -10.0},
            received_at=0.0,
        )
        compensator = PostureCompensator(state, PostureConfig(
            enabled=True,
            roll_gain=1.0,
            pitch_gain=1.0,
            deadband_deg=0.0,
            max_correction_deg=3.0,
            slew_deg_s=8.0,
            stale_timeout_sec=0.5,
        ))
        compensator.next_correction(now=0.0)
        active = compensator.next_correction(now=0.25)
        stale = compensator.next_correction(now=0.75)
        self.assertEqual("ACTIVE", active.state)
        self.assertEqual((2.0, -2.0), (active.roll_deg, active.pitch_deg))
        self.assertEqual("STALE", stale.state)
        self.assertEqual((0.0, 0.0), (stale.roll_deg, stale.pitch_deg))

    def test_positive_roll_and_pitch_have_expected_fru_compensation_signs(self):
        positions = [neutral_foot(index) for index in range(6)]
        positive_roll = PostureCompensator.apply(
            positions, LEG_CONFIG, PostureCorrection(roll_deg=3.0))
        left_z = sum(positive_roll[index][2] for index in (0, 1, 2)) / 3
        right_z = sum(positive_roll[index][2] for index in (3, 4, 5)) / 3
        self.assertLess(left_z, right_z)  # left side up -> extend left legs

        positive_pitch = PostureCompensator.apply(
            positions, LEG_CONFIG, PostureCorrection(pitch_deg=3.0))
        front_z = (positive_pitch[0][2] + positive_pitch[3][2]) / 2
        rear_z = (positive_pitch[2][2] + positive_pitch[5][2]) / 2
        self.assertGreater(front_z, rear_z)  # nose down -> retract front legs

    def test_hard_safety_caps_cannot_be_configured_away(self):
        with self.assertRaises(ValueError):
            PostureConfig(max_correction_deg=3.01)
        with self.assertRaises(ValueError):
            PostureConfig(slew_deg_s=8.01)
        with self.assertRaises(ValueError):
            PostureConfig(roll_sign=0.0)

    def test_diagnostic_snapshot_is_atomic_across_threads(self):
        diagnostics = PostureDiagnostics()
        patterns = (
            (True, "ACTIVE", 1.0, 1.0, -1.0),
            (True, "DEGRADED", 0.5, 0.5, -0.5),
        )

        def writer(pattern):
            for _ in range(1000):
                diagnostics.record(
                    enabled=pattern[0], state=pattern[1], scale=pattern[2],
                    roll_deg=pattern[3], pitch_deg=pattern[4],
                )

        writers = [threading.Thread(target=writer, args=(pattern,))
                   for pattern in patterns]
        for thread in writers:
            thread.start()
        allowed = set(patterns) | {(False, "DISABLED", 0.0, 0.0, 0.0)}
        for _ in range(2000):
            value = diagnostics.snapshot()
            self.assertIn((value.enabled, value.state, value.scale,
                           value.roll_deg, value.pitch_deg), allowed)
        for thread in writers:
            thread.join()


if __name__ == "__main__":
    unittest.main()
