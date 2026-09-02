import re
import unittest
from pathlib import Path

from IK import solve_all
from gait import (CAMERA_BACKWARD_DIRECTION, CAMERA_FORWARD_DIRECTION, STEPS,
                  TripodGaitPlanner, neutral_foot, to_servo_commands)


PROJECT_ROOT = Path(__file__).resolve().parents[1]
ARES_SKETCH = PROJECT_ROOT / "Arduino" / "ARES" / "ARES.ino"
MAIN_SKETCH = PROJECT_ROOT / "Arduino" / "main" / "main.ino"


def _read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def _float_matrix(source: str, name: str) -> list[list[float]]:
    match = re.search(
        rf"const float {name}\[[^;=]+\]\s*=\s*\{{(.*?)\n\}};",
        source,
        re.DOTALL,
    )
    if match is None:
        raise AssertionError(f"missing C++ matrix: {name}")
    rows = re.findall(r"\{([^{}]+)\}", match.group(1))
    return [
        [float(token.rstrip("f")) for token in re.findall(r"-?\d+(?:\.\d+)?f", row)]
        for row in rows
    ]


def _calibration_bases(source: str) -> list[float]:
    match = re.search(
        r"ServoCalibration servoCalibration[^=]+\s*=\s*\{(.*?)\n\};",
        source,
        re.DOTALL,
    )
    if match is None:
        raise AssertionError("missing servoCalibration table")
    entries = re.findall(
        r"\{\s*164\s*,\s*307\s*,\s*451\s*,\s*"
        r"(-?\d+(?:\.\d+)?)f\s*,\s*(-?\d+(?:\.\d+)?)f\s*\}",
        match.group(1),
    )
    if len(entries) != 18:
        raise AssertionError(f"expected 18 calibration entries, got {len(entries)}")
    return [float(base) for base, _trim in entries]


def _calibration_version(source: str) -> int:
    match = re.search(r"CALIBRATION_VERSION\s*(?:=|\s)\s*(\d+)", source)
    if match is None:
        raise AssertionError("missing CALIBRATION_VERSION")
    return int(match.group(1))


class ServoMappingTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.ares_source = _read(ARES_SKETCH)
        cls.main_source = _read(MAIN_SKETCH)
        cls.direction = _float_matrix(cls.main_source, "SERVO_DIRECTION")
        cls.stand = _float_matrix(cls.main_source, "STAND_COMMAND")

    def physical_angle(self, command, leg_index, joint, trim=0.0):
        board = 0 if leg_index < 3 else 1
        return 90.0 + self.direction[board][joint] * (
            command - self.stand[board][joint]
        ) + trim

    def test_both_sketches_share_version_direction_stand_and_center(self):
        self.assertEqual(4, _calibration_version(self.ares_source))
        self.assertEqual(4, _calibration_version(self.main_source))
        self.assertEqual(
            [[1.0, 1.0, 1.0], [1.0, 1.0, 1.0]],
            self.direction,
        )
        self.assertEqual(
            self.direction,
            _float_matrix(self.ares_source, "SERVO_DIRECTION"),
        )
        self.assertEqual(
            [[0.0, -39.5, 35.1], [0.0, 39.5, -35.1]],
            self.stand,
        )
        self.assertEqual(
            self.stand,
            _float_matrix(self.ares_source, "STAND_COMMAND"),
        )
        self.assertEqual([90.0] * 18, _calibration_bases(self.ares_source))
        self.assertEqual([90.0] * 18, _calibration_bases(self.main_source))

    def test_all_18_neutral_commands_are_physical_center(self):
        commands = to_servo_commands(
            solve_all([neutral_foot(index) for index in range(6)])
        )
        self.assertIsNotNone(commands)
        for leg_index in range(6):
            for joint in range(3):
                self.assertAlmostEqual(
                    90.0,
                    self.physical_angle(commands[leg_index][joint], leg_index, joint),
                )

    def test_s_exact_center_and_k_zero_trim_are_identical(self):
        for leg_index in range(6):
            board = 0 if leg_index < 3 else 1
            for joint in range(3):
                k_command = self.stand[board][joint]
                self.assertEqual(90.0, self.physical_angle(k_command, leg_index, joint))
                for trim in (-30.0, -7.0, 0.0, 11.0, 30.0):
                    s_command = k_command - trim / self.direction[board][joint]
                    self.assertAlmostEqual(
                        90.0,
                        self.physical_angle(s_command, leg_index, joint, trim),
                    )

    def test_all_gait_physical_angles_keep_safe_margin(self):
        minimum = float("inf")
        maximum = float("-inf")
        for action in ("forward", "backward", "turn-left", "turn-right"):
            planner = TripodGaitPlanner()
            for _ in range(STEPS * 2 * 10):
                if action in ("forward", "backward"):
                    _, angles = planner.next_frame(
                        CAMERA_FORWARD_DIRECTION
                        if action == "forward"
                        else CAMERA_BACKWARD_DIRECTION
                    )
                else:
                    _, angles = planner.next_turn_frame(action == "turn-right")
                commands = to_servo_commands(angles)
                self.assertIsNotNone(commands)
                for leg_index in range(6):
                    for joint in range(3):
                        physical = self.physical_angle(
                            commands[leg_index][joint], leg_index, joint
                        )
                        minimum = min(minimum, physical)
                        maximum = max(maximum, physical)
                        # The firmware permits at most +/-30 degrees of trim.
                        self.assertGreater(physical - 30.0, 0.0)
                        self.assertLess(physical + 30.0, 180.0)
        self.assertGreaterEqual(minimum, 54.7)
        self.assertLessEqual(maximum, 125.3)

    def test_logical_command_is_validated_before_center_conversion(self):
        self.assertNotIn("commandOffset", self.ares_source)
        self.assertNotIn("SERVO_COMMAND_OFFSET", self.main_source)
        ares_function = self.ares_source.split("bool commandToPwm", 1)[1].split(
            "bool applyServo", 1
        )[0]
        main_function = self.main_source.split("bool angleToCalibratedPwm", 1)[1].split(
            "Adafruit_PWMServoDriver &servoDriver", 1
        )[0]
        self.assertLess(
            ares_function.index("validJointCommand(command"),
            ares_function.index("command - standCommand"),
        )
        self.assertLess(
            main_function.index("isValidJointAngle(angle"),
            main_function.index("angle - STAND_COMMAND"),
        )


if __name__ == "__main__":
    unittest.main()
