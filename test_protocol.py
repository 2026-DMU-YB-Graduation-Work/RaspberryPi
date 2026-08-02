import json
import unittest

from protocol import (
    build_sensor_payload,
    extract_command,
    extract_command_envelope,
    should_attempt_person_alert,
)


class ProtocolTest(unittest.TestCase):
    def test_accepts_timestamped_command(self):
        self.assertEqual(("WALK", 123), extract_command('{"gait":"WALK","issuedAt":123}'))

    def test_rejects_legacy_or_invalid_command(self):
        self.assertEqual((None, None), extract_command("WALK"))
        self.assertEqual((None, None), extract_command('{"gait":"WALK"}'))
        self.assertEqual((None, None), extract_command('[]'))
        self.assertEqual((None, None), extract_command('{"gait":"WALK","issuedAt":true}'))
        self.assertEqual((None, None), extract_command('{"gait":"WALK","issuedAt":1.5}'))
        self.assertEqual((None, None), extract_command('{"gait":"WALK","issuedAt":NaN}'))

    def test_preserves_command_id_for_result_correlation(self):
        envelope = extract_command_envelope(
            '{"commandId":"cmd-123","gait":"TURN_LEFT","issuedAt":123}'
        )
        self.assertEqual({
            "command": "TURN_LEFT",
            "issuedAt": 123,
            "commandId": "cmd-123",
        }, envelope)

    def test_rejects_invalid_command_id_type_or_size(self):
        for command_id in (123, "", "x" * 129):
            payload = json.dumps({
                "commandId": command_id,
                "gait": "WALK",
                "issuedAt": 123,
            })
            self.assertIsNone(extract_command_envelope(payload)["command"])

    def test_sensor_payload_requires_object_and_sanitizes_gyro(self):
        with self.assertRaises(ValueError):
            build_sensor_payload([], "robot-01", 123, {})

        payload = build_sensor_payload(
            {"gyro": "invalid"},
            "robot-01",
            123,
            {"posX": 1.0, "posY": 2.0, "heading": 3.0, "speed": 0.1},
        )
        self.assertEqual("robot-01", payload["robotId"])
        self.assertEqual(0.1, payload["gyro"]["speed"])
        self.assertEqual(1.0, payload["position"]["posX"])

    def test_person_alert_retry_and_success_cooldown(self):
        self.assertTrue(should_attempt_person_alert(100, 0, 0, 60, 5))
        self.assertFalse(should_attempt_person_alert(101, 0, 100, 60, 5))
        self.assertTrue(should_attempt_person_alert(106, 0, 100, 60, 5))
        self.assertFalse(should_attempt_person_alert(120, 100, 100, 60, 5))


if __name__ == "__main__":
    unittest.main()
