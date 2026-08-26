import importlib.util
import json
import os
import sys
import time
import types
import unittest
from pathlib import Path
from unittest.mock import Mock, patch


class FakeMqttClient:
    def username_pw_set(self, *_args, **_kwargs):
        pass

    def tls_set(self, *_args, **_kwargs):
        pass

    def will_set(self, *_args, **_kwargs):
        pass

    def reconnect_delay_set(self, *_args, **_kwargs):
        pass

    def publish(self, *_args, **_kwargs):
        return types.SimpleNamespace(rc=0)


def load_runtime_module():
    os.environ.update({
        "ARES_VIDEO_ACCESS_KEY": "test-video-key-at-least-32-characters",
        "ARES_MQTT_USERNAME": "test-user",
        "ARES_MQTT_PASSWORD": "test-password",
        "ARES_MQTT_TLS": "false",
        "ARES_ENABLE_YOLO": "false",
    })
    sys.modules.setdefault("cv2", Mock())
    picamera = types.ModuleType("picamera2")
    picamera.Picamera2 = Mock
    sys.modules["picamera2"] = picamera
    mqtt = types.ModuleType("paho.mqtt.client")
    mqtt.Client = FakeMqttClient
    mqtt.MQTT_ERR_SUCCESS = 0
    paho = types.ModuleType("paho")
    paho_mqtt = types.ModuleType("paho.mqtt")
    paho_mqtt.client = mqtt
    paho.mqtt = paho_mqtt
    sys.modules["paho"] = paho
    sys.modules["paho.mqtt"] = paho_mqtt
    sys.modules["paho.mqtt.client"] = mqtt
    module_path = Path(__file__).with_name("app.py")
    spec = importlib.util.spec_from_file_location("ares_app_runtime_test", module_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


RUNTIME = load_runtime_module()


class AppCommandProtocolTest(unittest.TestCase):
    def setUp(self):
        self.results = Mock()
        self.motion = Mock()
        self.motion.set_command.return_value = True
        self.motion.is_command_applied.return_value = False
        RUNTIME.publish_command_result = self.results
        RUNTIME.robot_motion = self.motion
        RUNTIME.last_command_issued_at = 0

    def send(self, payload):
        message = types.SimpleNamespace(
            topic=RUNTIME.MQTT_TOPIC_COMMANDS,
            payload=json.dumps(payload).encode("utf-8"),
        )
        RUNTIME.on_message(None, None, message)

    def test_already_stopped_command_reports_received_then_applied(self):
        issued_at = int(time.time() * 1000)
        self.motion.is_command_applied.return_value = True
        self.send({"commandId": "cmd-stop", "issuedAt": issued_at, "gait": "STOP"})
        context = {"commandId": "cmd-stop", "issuedAt": issued_at, "gait": "STOP"}

        self.assertEqual([
            unittest.mock.call(context, "RECEIVED", None),
            unittest.mock.call(context, "APPLIED"),
        ], self.results.call_args_list)

    def test_already_applied_walk_heartbeat_reports_received_then_applied(self):
        issued_at = int(time.time() * 1000)
        self.motion.is_command_applied.return_value = True
        self.send({"commandId": "cmd-walk", "issuedAt": issued_at, "gait": "WALK"})
        context = {"commandId": "cmd-walk", "issuedAt": issued_at, "gait": "WALK"}

        self.assertEqual([
            unittest.mock.call(context, "RECEIVED", None),
            unittest.mock.call(context, "APPLIED"),
        ], self.results.call_args_list)

    def test_same_pending_gait_contexts_are_received_then_all_applied(self):
        controller = self.ready_controller()
        controller.set_result_callback(self.results)
        controller.gait.step.side_effect = lambda **_kwargs: self.stop_and_complete(controller)
        RUNTIME.robot_motion = controller
        now = int(time.time() * 1000)

        self.send({"commandId": "cmd-a", "issuedAt": now, "gait": "WALK"})
        self.send({"commandId": "cmd-b", "issuedAt": now + 1, "gait": "WALK"})
        controller.running = True
        controller._run(controller.worker_generation)

        context_a = {"commandId": "cmd-a", "issuedAt": now, "gait": "WALK"}
        context_b = {"commandId": "cmd-b", "issuedAt": now + 1, "gait": "WALK"}
        self.assertEqual([
            unittest.mock.call(context_a, "RECEIVED", None),
            unittest.mock.call(context_b, "RECEIVED", None),
            unittest.mock.call(context_a, "APPLIED"),
            unittest.mock.call(context_b, "APPLIED"),
        ], self.results.call_args_list)

    def test_supersede_fails_every_pending_context(self):
        controller = self.ready_controller()
        controller.set_result_callback(self.results)
        contexts = self.pending_walk_contexts(controller)

        replacement = {"commandId": "cmd-c", "issuedAt": 3, "gait": "TURN_LEFT"}
        self.assertTrue(controller.set_command("TURN_LEFT", replacement))

        self.assertEqual([
            unittest.mock.call(contexts[0], "FAILED", "SUPERSEDED"),
            unittest.mock.call(contexts[1], "FAILED", "SUPERSEDED"),
        ], self.results.call_args_list)

    def test_timeout_fails_every_pending_context(self):
        controller = self.ready_controller(command_timeout_sec=1.5)
        controller.set_result_callback(self.results)
        contexts = self.pending_walk_contexts(controller)
        version = controller.command_version
        controller.command_received_at = 100.0

        with patch.object(RUNTIME.time, "monotonic", return_value=102.0):
            self.assertTrue(controller._command_changed(version))

        self.assertEqual("STOP", controller.command)
        self.assertEqual([
            unittest.mock.call(contexts[0], "FAILED", "COMMAND_TIMEOUT"),
            unittest.mock.call(contexts[1], "FAILED", "COMMAND_TIMEOUT"),
        ], self.results.call_args_list)

    def test_gait_failure_fails_every_pending_context(self):
        controller = self.ready_controller()
        controller.set_result_callback(self.results)
        controller.set_fault_callback(Mock())
        contexts = self.pending_walk_contexts(controller)
        controller.gait.step.side_effect = RuntimeError("servo write failed")
        controller.running = True

        controller._run(controller.worker_generation)

        self.assertEqual([
            unittest.mock.call(contexts[0], "FAILED", "servo write failed"),
            unittest.mock.call(contexts[1], "FAILED", "servo write failed"),
        ], self.results.call_args_list)

    def test_invalid_clock_skew_and_stale_commands_report_failed_reason(self):
        now = int(time.time() * 1000)
        cases = [
            ({"commandId": "invalid", "issuedAt": now, "gait": "FLY"}, "INVALID_COMMAND"),
            ({"commandId": "skew", "issuedAt": now - 100_000, "gait": "WALK"}, "CLOCK_SKEW"),
        ]
        for payload, reason in cases:
            with self.subTest(reason=reason):
                self.results.reset_mock()
                RUNTIME.last_command_issued_at = 0
                self.send(payload)
                self.assertEqual("FAILED", self.results.call_args.args[1])
                self.assertEqual(reason, self.results.call_args.args[2])

        self.results.reset_mock()
        RUNTIME.last_command_issued_at = now
        self.send({"commandId": "stale", "issuedAt": now, "gait": "WALK"})
        self.assertEqual("FAILED", self.results.call_args.args[1])
        self.assertEqual("STALE_COMMAND", self.results.call_args.args[2])

    def test_command_heartbeat_changes_only_after_timeout(self):
        controller = RUNTIME.RobotMotionController(
            Mock(), enabled=True, command_timeout_sec=1.5)
        controller.command = "WALK"
        controller.command_received_at = 100.0

        with patch.object(RUNTIME.time, "monotonic", return_value=101.0):
            self.assertFalse(controller._command_changed(controller.command_version))
            self.assertEqual("WALK", controller.command)
        with patch.object(RUNTIME.time, "monotonic", return_value=102.0):
            self.assertTrue(controller._command_changed(controller.command_version))
            self.assertEqual("STOP", controller.command)

    def test_500ms_heartbeat_keeps_120ms_24_frame_cycle_active(self):
        controller = self.ready_controller(command_timeout_sec=1.5)
        clock = [100.0]
        heartbeat_interval = 0.5
        frame_period = 0.12
        frame_count = 24
        next_heartbeat = clock[0] + heartbeat_interval
        heartbeat_count = 0

        def run_slow_cycle(**kwargs):
            nonlocal next_heartbeat, heartbeat_count
            stop_requested = kwargs["stop_requested"]
            cycle_started_at = clock[0]
            for frame_index in range(frame_count):
                frame_end = cycle_started_at + (frame_index + 1) * frame_period
                while next_heartbeat <= frame_end:
                    clock[0] = next_heartbeat
                    self.assertTrue(controller.set_command("WALK"))
                    next_heartbeat += heartbeat_interval
                    heartbeat_count += 1
                clock[0] = frame_end
                self.assertFalse(stop_requested())
            controller.running = False
            return True

        controller.gait.step.side_effect = run_slow_cycle
        with patch.object(RUNTIME.time, "monotonic", side_effect=lambda: clock[0]):
            self.assertTrue(controller.set_command("WALK"))
            original_version = controller.command_version
            controller.running = True
            controller._run(controller.worker_generation)

        self.assertGreater(frame_period * frame_count, controller.command_timeout_sec)
        self.assertEqual(5, heartbeat_count)
        self.assertEqual(original_version, controller.command_version)
        self.assertEqual("WALK", controller.command)
        self.assertEqual("WALK", controller.applied_command)
        controller.gait.step.assert_called_once()

    @staticmethod
    def ready_controller(command_timeout_sec=1.5):
        controller = RUNTIME.RobotMotionController(
            Mock(), enabled=True, command_timeout_sec=command_timeout_sec)
        controller.serial = types.SimpleNamespace(is_open=True)
        controller.gait = Mock()
        return controller

    @staticmethod
    def pending_walk_contexts(controller):
        contexts = [
            {"commandId": "cmd-a", "issuedAt": 1, "gait": "WALK"},
            {"commandId": "cmd-b", "issuedAt": 2, "gait": "WALK"},
        ]
        assert controller.set_command("WALK", contexts[0])
        assert controller.set_command("WALK", contexts[1])
        return contexts

    @staticmethod
    def stop_and_complete(controller):
        controller.running = False
        return True


if __name__ == "__main__":
    unittest.main()
