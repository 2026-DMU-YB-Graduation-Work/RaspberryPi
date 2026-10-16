import importlib.util
import json
import os
import sys
import time
import tempfile
import threading
import types
import unittest

import numpy as np
from pathlib import Path
from unittest.mock import Mock, patch

from gait import STEPS


class FakePublishInfo:
    def __init__(self, published=True, rc=0, mid=1):
        self.rc = rc
        self.mid = mid
        self.published = published

    def is_published(self):
        return self.published


class FailingPublishInfo(FakePublishInfo):
    def is_published(self):
        raise RuntimeError("publish state unavailable")


class FakeMqttClient:
    def __init__(self, *_args, **_kwargs):
        self.subscribe_result = (0, 1)
        self.max_queued_messages = None

    def username_pw_set(self, *_args, **_kwargs):
        pass

    def tls_set(self, *_args, **_kwargs):
        pass

    def will_set(self, *_args, **_kwargs):
        pass

    def reconnect_delay_set(self, *_args, **_kwargs):
        pass

    def max_queued_messages_set(self, value):
        self.max_queued_messages = value

    def publish(self, *_args, **_kwargs):
        return FakePublishInfo()

    def subscribe(self, *_args, **_kwargs):
        return self.subscribe_result


def load_runtime_module():
    os.environ.update({
        "ARES_VIDEO_ACCESS_KEY": "test-video-key-at-least-32-characters",
        "ARES_MQTT_USERNAME": "test-user",
        "ARES_MQTT_PASSWORD": "test-password",
        "ARES_MQTT_TLS": "false",
        "ARES_ENABLE_YOLO": "false",
        "ARES_HARDWARE_LOCKOUT_FILE": f"/tmp/ares-test-lockout-{os.getpid()}",
    })
    Path(os.environ["ARES_HARDWARE_LOCKOUT_FILE"]).unlink(missing_ok=True)
    sys.modules.setdefault("cv2", Mock())
    picamera = types.ModuleType("picamera2")
    picamera.Picamera2 = Mock
    sys.modules["picamera2"] = picamera
    mqtt = types.ModuleType("paho.mqtt.client")
    mqtt.Client = FakeMqttClient
    mqtt.MQTT_ERR_SUCCESS = 0
    mqtt.MQTT_ERR_QUEUE_SIZE = 15
    mqtt.MQTT_LOG_ERR = 8
    mqtt.MQTT_LOG_WARNING = 4
    mqtt.CallbackAPIVersion = types.SimpleNamespace(VERSION2=2)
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
ORIGINAL_PUBLISH_COMMAND_RESULT = RUNTIME.publish_command_result
ORIGINAL_ROBOT_MOTION = RUNTIME.robot_motion


class AppCommandProtocolTest(unittest.TestCase):
    def setUp(self):
        self.results = Mock()
        self.motion = Mock()
        self.motion.set_command.return_value = True
        self.motion.is_command_applied.return_value = False
        self.motion.is_motion_state_unconfirmed.return_value = False
        RUNTIME.publish_command_result = self.results
        RUNTIME.robot_motion = self.motion
        RUNTIME.last_command_issued_at = 0
        RUNTIME.mqtt_connected.set()
        RUNTIME.command_result_publish_gate.clear()

    def tearDown(self):
        # This suite replaces module globals because on_message resolves them at
        # call time. Restore them so later integration-style tests exercise the
        # real command-result publisher instead of this class's Mock.
        RUNTIME.publish_command_result = ORIGINAL_PUBLISH_COMMAND_RESULT
        RUNTIME.robot_motion = ORIGINAL_ROBOT_MOTION
        RUNTIME.command_puback_tracker.fail_pending("TEST_RESET")
        RUNTIME.terminal_result_reservations.clear()
        RUNTIME.command_result_publish_gate.clear()
        RUNTIME.hardware_supervisor.clear_motion_guard()

    def send(self, payload, retain=False):
        message = types.SimpleNamespace(
            topic=RUNTIME.MQTT_TOPIC_COMMANDS,
            payload=json.dumps(payload).encode("utf-8"),
            retain=retain,
        )
        RUNTIME.on_message(None, None, message)

    def test_recent_retained_movement_never_starts_or_renews_heartbeat(self):
        now = int(time.time() * 1000)
        self.send({"commandId": "retained-walk", "issuedAt": now, "gait": "WALK"},
                  retain=True)

        self.motion.set_command.assert_not_called()
        self.assertEqual(0, RUNTIME.last_command_issued_at)
        self.assertEqual("RETAINED_COMMAND", self.results.call_args.args[2])
        self.assertFalse(self.results.call_args.kwargs["cache"])

    def test_fast_stop_completion_is_published_after_received(self):
        now = int(time.time() * 1000)
        published = []

        def complete_stop(_command, context):
            ORIGINAL_PUBLISH_COMMAND_RESULT(context, "APPLIED")
            return True

        self.motion.set_command.side_effect = complete_stop
        with patch.object(RUNTIME, "publish_command_result", ORIGINAL_PUBLISH_COMMAND_RESULT), \
                patch.object(RUNTIME, "_submit_command_result_payload",
                             side_effect=lambda payload, *_args:
                             published.append(payload["status"]) or True):
            self.send({"commandId": "fast-stop", "issuedAt": now, "gait": "STOP"})

        self.assertEqual(["RECEIVED", "APPLIED"], published)

    def test_unavailable_stop_still_publishes_standalone_failure(self):
        now = int(time.time() * 1000)
        published = []
        self.motion.set_command.return_value = False
        with patch.object(RUNTIME, "publish_command_result", ORIGINAL_PUBLISH_COMMAND_RESULT), \
                patch.object(RUNTIME, "_submit_command_result_payload",
                             side_effect=lambda payload, *_args:
                             published.append(payload) or True):
            self.send({"commandId": "unavailable-stop", "issuedAt": now, "gait": "STOP"})

        self.assertEqual(["FAILED"], [payload["status"] for payload in published])
        self.assertEqual("ARDUINO_NOT_READY", published[0]["reason"])

    def test_old_stop_completion_cannot_erase_new_walk_guard(self):
        controller = self.ready_controller()
        context = {"commandId": "previous-stop", "issuedAt": 1, "gait": "STOP"}
        controller.command_contexts = [context]
        controller.command_context_version = controller.command_version
        controller.gait.stand.side_effect = lambda *_args: self.stop_and_complete(controller)
        with tempfile.TemporaryDirectory() as directory:
            guard = Path(directory) / "motion-guard"
            supervisor = RUNTIME.HardwareSupervisor(controller, Mock(), guard)
            controller.set_stop_applied_callback(supervisor.clear_motion_guard_if_stopped)
            controller.set_result_callback(lambda *_args: self.send({
                "commandId": "next-walk", "issuedAt": int(time.time() * 1000),
                "gait": "WALK",
            }))
            with patch.object(RUNTIME, "robot_motion", controller), \
                    patch.object(RUNTIME, "hardware_supervisor", supervisor):
                controller.running = True
                controller._run(controller.worker_generation)
            self.assertEqual("WALK", controller.command)
            self.assertTrue(guard.is_file())
            self.assertFalse(supervisor.clear_motion_guard_if_stopped())

    def test_stop_guard_clear_cannot_interleave_motion_admission(self):
        controller = self.ready_controller()
        controller.applied_command = "STOP"
        attempts = []
        started = threading.Event()
        with tempfile.TemporaryDirectory() as directory:
            guard = Path(directory) / "motion-guard"
            supervisor = RUNTIME.HardwareSupervisor(controller, Mock(), guard)

            def clear_guard():
                started.set()
                attempts.append(supervisor.clear_motion_guard_if_stopped())

            worker = threading.Thread(target=clear_guard)

            def received(*_args):
                worker.start()
                self.assertTrue(started.wait(1.0))
                return True

            self.results.side_effect = received
            with patch.object(RUNTIME, "robot_motion", controller), \
                    patch.object(RUNTIME, "hardware_supervisor", supervisor):
                self.send({"commandId": "admitting-walk", "issuedAt": int(time.time() * 1000),
                           "gait": "WALK"})
                worker.join(1.0)
            self.assertFalse(worker.is_alive())
            self.assertEqual([False], attempts)
            self.assertEqual("WALK", controller.command)
            self.assertTrue(guard.is_file())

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

    def test_disconnect_after_received_cannot_reapply_walk_after_stop(self):
        issued_at = int(time.time() * 1000)

        def publish_side_effect(_context, status, _reason=None):
            if status == "RECEIVED":
                RUNTIME.on_disconnect(None, None, 7)
            return True

        self.results.side_effect = publish_side_effect
        self.send({"commandId": "cmd-epoch", "issuedAt": issued_at, "gait": "WALK"})

        self.assertEqual([unittest.mock.call("STOP")], self.motion.set_command.call_args_list)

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

    def test_first_motion_frame_reports_applied_before_cycle_finishes(self):
        controller = self.ready_controller()
        controller.set_result_callback(self.results)
        context = {"commandId": "first-frame", "issuedAt": 1, "gait": "WALK"}
        controller.set_command("WALK", context)

        def run_cycle(**_kwargs):
            self.assertFalse(controller.is_command_applied("WALK"))
            controller.gait.motion_applied_callback()
            self.assertTrue(controller.is_command_applied("WALK"))
            self.results.assert_called_once_with(context, "APPLIED")
            return self.stop_and_complete(controller)

        controller.gait.step.side_effect = run_cycle
        controller.running = True
        controller._run(controller.worker_generation)
        self.results.assert_called_once_with(context, "APPLIED")

    def test_old_motion_frame_callback_cannot_confirm_new_command(self):
        controller = self.ready_controller()
        controller.set_command("WALK")
        previous_version = controller.command_version
        controller.set_command("TURN_LEFT")

        controller._mark_command_applied("WALK", previous_version)

        self.assertIsNone(controller.applied_command)
        self.assertEqual("TURN_LEFT", controller.command)

    def test_stop_has_no_first_frame_completion_callback(self):
        controller = self.ready_controller()
        controller.applied_command = None

        def stand(_cancelled):
            self.assertIsNone(controller.gait.motion_applied_callback)
            self.assertFalse(controller.is_command_applied("STOP"))
            return self.stop_and_complete(controller)

        controller.gait.stand.side_effect = stand
        controller.running = True
        controller._run(controller.worker_generation)
        self.assertTrue(controller.is_command_applied("STOP"))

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

    def test_500ms_heartbeat_keeps_smooth_80ms_cycle_active(self):
        controller = self.ready_controller(command_timeout_sec=1.5)
        clock = [100.0]
        heartbeat_interval = 0.5
        frame_period = 0.08
        frame_count = STEPS * 2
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

    def test_walk_and_backward_follow_camera_front_direction_contract(self):
        cases = (
            ("WALK", RUNTIME.CAMERA_FORWARD_DIRECTION),
            ("BACKWARD", RUNTIME.CAMERA_BACKWARD_DIRECTION),
        )
        for command, expected_direction in cases:
            with self.subTest(command=command):
                controller = self.ready_controller()
                controller.command = command
                controller.running = True
                controller.gait.step.side_effect = lambda **_kwargs: (
                    setattr(controller, "running", False) or True
                )

                controller._run(controller.worker_generation)

                controller.gait.step.assert_called_once_with(
                    direction=expected_direction,
                    stop_requested=unittest.mock.ANY,
                )

    def test_strafe_and_arbitrary_vector_commands_use_vector_gait(self):
        self.assertEqual(
            "MOVE_VECTOR:0.000,-1.000",
            RUNTIME.normalize_command("STRAFE_LEFT"),
        )
        self.assertEqual(
            "MOVE_VECTOR:0.000,1.000",
            RUNTIME.normalize_command("STRAFE_RIGHT"),
        )
        self.assertEqual(
            "MOVE_VECTOR:-0.707,0.707",
            RUNTIME.normalize_command("move_vector:-0.707,0.707"),
        )
        self.assertIsNone(RUNTIME.normalize_command("MOVE_VECTOR:2,0"))

        controller = self.ready_controller()
        controller.command = "MOVE_VECTOR:-0.707,0.707"
        controller.running = True
        controller.gait.move_vector.side_effect = lambda *_args, **_kwargs: (
            setattr(controller, "running", False) or True
        )

        controller._run(controller.worker_generation)

        controller.gait.move_vector.assert_called_once_with(
            -0.707, 0.707, stop_requested=unittest.mock.ANY)

    def test_strafe_odometry_matches_camera_left_and_right_at_rotated_headings(self):
        for heading in (0.0, 90.0):
            for alias, side in (("STRAFE_LEFT", 1), ("STRAFE_RIGHT", -1)):
                with self.subTest(heading=heading, alias=alias):
                    controller = self.ready_controller()
                    controller.command = RUNTIME.normalize_command(alias)
                    controller.heading = heading
                    controller.position_updated_at = 100.0
                    with patch.object(RUNTIME.time, "monotonic", return_value=101.0):
                        position = controller.position_snapshot()
                    # World heading zero is camera-forward +X, with +Y left.
                    expected_x = -side * controller.nominal_speed_mps if heading == 90 else 0.0
                    expected_y = side * controller.nominal_speed_mps if heading == 0 else 0.0
                    self.assertAlmostEqual(expected_x, position["posX"], places=3)
                    self.assertAlmostEqual(expected_y, position["posY"], places=3)

    def test_disabled_posture_keeps_existing_indefinite_stop_wait(self):
        controller = self.ready_controller()
        controller.command = "STOP"
        controller.running = True
        controller.condition.wait = Mock(
            side_effect=lambda: setattr(controller, "running", False)
        )

        controller._run(controller.worker_generation)

        controller.gait.stand.assert_called_once()
        controller.gait.level_stand_once.assert_not_called()
        controller.condition.wait.assert_called_once_with()

    def test_enabled_posture_levels_stop_without_duplicate_applied_result(self):
        controller = self.ready_controller()
        controller.gait.posture_enabled = True
        controller.set_result_callback(self.results)
        context = {"commandId": "stop-1", "issuedAt": 1, "gait": "STOP"}
        controller.command = "STOP"
        controller.applied_command = None
        controller.command_contexts = [context]
        controller.command_context_version = controller.command_version
        controller.running = True
        controller.gait.level_stand_once.side_effect = lambda **_kwargs: (
            setattr(controller, "running", False) or True
        )

        controller._run(controller.worker_generation)

        controller.gait.stand.assert_called_once()
        controller.gait.level_stand_once.assert_called_once()
        self.results.assert_called_once_with(context, "APPLIED")

    def test_new_command_cancels_periodic_stop_leveling_immediately(self):
        controller = self.ready_controller()
        controller.gait.posture_enabled = True
        controller.command = "STOP"
        controller.running = True

        def replace_during_level(*, stop_requested):
            self.assertTrue(controller.set_command("WALK"))
            self.assertTrue(stop_requested())
            return False

        controller.gait.level_stand_once.side_effect = replace_during_level
        controller.gait.step.side_effect = lambda **_kwargs: (
            setattr(controller, "running", False) or True
        )

        controller._run(controller.worker_generation)

        controller.gait.level_stand_once.assert_called_once()
        controller.gait.step.assert_called_once()

    @staticmethod
    def ready_controller(command_timeout_sec=1.5):
        controller = RUNTIME.RobotMotionController(
            Mock(), enabled=True, command_timeout_sec=command_timeout_sec)
        controller.serial = types.SimpleNamespace(is_open=True)
        controller.gait = Mock()
        controller.gait.posture_enabled = False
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


class MqttReliabilityTest(unittest.TestCase):
    def setUp(self):
        RUNTIME.mqtt_connected.clear()
        RUNTIME.last_command_issued_at = 0
        RUNTIME.command_result_cache.clear()
        RUNTIME.command_result_publish_gate.clear()
        RUNTIME.terminal_result_reservations.clear()

    def tearDown(self):
        RUNTIME.mqtt_connected.clear()
        RUNTIME.command_result_cache.clear()
        RUNTIME.command_result_publish_gate.clear()
        RUNTIME.terminal_result_reservations.clear()
        RUNTIME.hardware_supervisor.clear_motion_guard()

    @staticmethod
    def message(payload):
        return types.SimpleNamespace(
            topic=RUNTIME.MQTT_TOPIC_COMMANDS,
            payload=json.dumps(payload).encode("utf-8"),
        )

    def test_exact_qos_duplicate_replies_with_cached_applied_not_stale(self):
        issued_at = int(time.time() * 1000)
        context = {"commandId": "cmd-dup", "issuedAt": issued_at, "gait": "WALK"}
        RUNTIME.command_result_cache.remember(context, "APPLIED")
        RUNTIME.last_command_issued_at = issued_at

        with patch.object(RUNTIME, "publish_command_result") as publish:
            RUNTIME.on_message(None, None, self.message(context))

        publish.assert_called_once_with(context, "APPLIED", None, cache=False)

    def test_same_command_id_with_conflicting_identity_fails_without_overwrite(self):
        issued_at = int(time.time() * 1000)
        original = {"commandId": "cmd-conflict", "issuedAt": issued_at, "gait": "WALK"}
        conflicting = dict(original, gait="STOP")
        RUNTIME.command_result_cache.remember(original, "RECEIVED")

        with patch.object(RUNTIME, "publish_command_result") as publish:
            RUNTIME.on_message(None, None, self.message(conflicting))

        publish.assert_called_once_with(
            conflicting, "FAILED", "COMMAND_ID_CONFLICT", cache=False
        )
        self.assertEqual("RECEIVED", RUNTIME.command_result_cache.get("cmd-conflict")["status"])

    def test_command_result_cache_is_bounded(self):
        cache = RUNTIME.CommandResultCache(capacity=2)
        for index in range(3):
            cache.remember(
                {"commandId": "cmd-{}".format(index), "issuedAt": index, "gait": "STOP"},
                "RECEIVED",
            )
        self.assertIsNone(cache.get("cmd-0"))
        self.assertIsNotNone(cache.get("cmd-1"))
        self.assertIsNotNone(cache.get("cmd-2"))

    def test_terminal_command_result_never_regresses_to_received(self):
        cache = RUNTIME.CommandResultCache(capacity=2)
        context = {"commandId": "cmd-terminal", "issuedAt": 1, "gait": "WALK"}
        cache.remember(context, "APPLIED")

        effective = cache.remember(context, "RECEIVED")

        self.assertEqual("APPLIED", effective["status"])
        self.assertEqual("APPLIED", cache.get("cmd-terminal")["status"])

    def test_pi_not_healthy_until_matching_suback_and_denial_stays_unhealthy(self):
        client = Mock()
        client.subscribe.return_value = (0, 41)
        motion = Mock()
        motion.is_hardware_ready.return_value = True

        with patch.object(RUNTIME, "robot_motion", motion), \
                patch.object(RUNTIME, "publish_robot_status") as publish_status:
            RUNTIME.on_connect(client, None, {}, 0)
            self.assertFalse(RUNTIME.mqtt_connected.is_set())
            publish_status.assert_not_called()

            RUNTIME.on_subscribe(client, None, 40, [1])
            self.assertFalse(RUNTIME.mqtt_connected.is_set())
            RUNTIME.on_subscribe(client, None, 41, [128])
            self.assertFalse(RUNTIME.mqtt_connected.is_set())
            publish_status.assert_not_called()

            RUNTIME.on_connect(client, None, {}, 0)
            RUNTIME.on_subscribe(client, None, 41, [1])
            self.assertTrue(RUNTIME.mqtt_connected.is_set())
            publish_status.assert_called_once_with("ONLINE")


class PubAckTrackerTest(unittest.TestCase):
    def setUp(self):
        RUNTIME.mqtt_connected.set()
        RUNTIME.mqtt_publish_confirmed.clear()

    def tearDown(self):
        RUNTIME.mqtt_connected.clear()
        RUNTIME.mqtt_publish_confirmed.clear()

    @staticmethod
    def tracker(capacity=2, timeout_sec=1.0):
        return RUNTIME.PubAckTracker(
            capacity=capacity,
            timeout_sec=timeout_sec,
            auto_start=False,
        )

    def test_rc_success_is_only_submission_until_puback(self):
        tracker = self.tracker()
        info = FakePublishInfo(published=False, mid=7)
        client = Mock()
        client.publish.return_value = info
        completion = Mock()

        with patch.object(RUNTIME, "puback_tracker", tracker), \
                patch.object(RUNTIME, "mqtt_client", client):
            submitted = RUNTIME._publish_qos1(
                "test/topic", "{}", label="test", completion=completion
            )

        self.assertTrue(submitted)
        completion.assert_not_called()
        self.assertEqual(1, tracker.pending_count)

        info.published = True
        tracker.check_pending()

        completion.assert_called_once_with(True, None)
        self.assertEqual(0, tracker.pending_count)

    def test_puback_timeout_fails_once_and_late_ack_is_ignored(self):
        tracker = self.tracker(capacity=1, timeout_sec=0.1)
        info = FakePublishInfo(published=False)
        completion = Mock()
        reservation = tracker.reserve()
        self.assertIsNotNone(reservation)
        self.assertTrue(tracker.track_reserved(
            reservation, info, completion, "test"
        ))

        tracker.check_pending(now=time.monotonic() + 1.0)
        completion.assert_called_once_with(False, "PUBACK_TIMEOUT")
        self.assertEqual(1, tracker.pending_count)
        self.assertIsNone(tracker.reserve())

        info.published = True
        tracker.check_pending(now=time.monotonic() + 2.0)
        completion.assert_called_once_with(False, "PUBACK_TIMEOUT")
        self.assertEqual(0, tracker.pending_count)
        self.assertIsNotNone(tracker.reserve())

    def test_timeout_retries_cannot_outgrow_paho_accounting_bound(self):
        tracker = self.tracker(capacity=1, timeout_sec=0.1)
        info = FakePublishInfo(published=False)
        reservation = tracker.reserve()
        self.assertTrue(tracker.track_reserved(
            reservation, info, Mock(), "sensor"
        ))

        tracker.check_pending(now=time.monotonic() + 1.0)

        self.assertEqual(1, tracker.pending_count)
        self.assertIsNone(tracker.reserve())

    def test_puback_state_error_fails_entry_without_stopping_tracker(self):
        tracker = self.tracker()
        failed = Mock()
        confirmed = Mock()
        failed_reservation = tracker.reserve()
        self.assertIsNotNone(failed_reservation)
        self.assertTrue(tracker.track_reserved(
            failed_reservation, FailingPublishInfo(), failed, "bad"
        ))
        confirmed_reservation = tracker.reserve()
        self.assertIsNotNone(confirmed_reservation)
        self.assertTrue(tracker.track_reserved(
            confirmed_reservation, FakePublishInfo(published=True), confirmed, "good"
        ))

        tracker.check_pending()

        failed.assert_called_once()
        self.assertTrue(failed.call_args.args[1].startswith("PUBACK_ERROR:"))
        confirmed.assert_called_once_with(True, None)
        self.assertEqual(0, tracker.pending_count)

    def test_capacity_full_rejects_before_calling_paho_publish(self):
        tracker = self.tracker(capacity=1)
        first = FakePublishInfo(published=False)
        client = Mock()
        client.publish.return_value = first

        with patch.object(RUNTIME, "puback_tracker", tracker), \
                patch.object(RUNTIME, "mqtt_client", client):
            self.assertTrue(RUNTIME._publish_qos1("test/one", "{}"))
            self.assertFalse(RUNTIME._publish_qos1("test/two", "{}"))

        client.publish.assert_called_once()
        self.assertEqual(1, tracker.pending_count)

    def test_disconnect_fails_pending_and_late_ack_does_not_recomplete(self):
        tracker = self.tracker()
        info = FakePublishInfo(published=False)
        completion = Mock()
        reservation = tracker.reserve()
        self.assertIsNotNone(reservation)
        self.assertTrue(tracker.track_reserved(
            reservation, info, completion, "test"
        ))
        motion = Mock()

        with patch.object(RUNTIME, "puback_tracker", tracker), \
                patch.object(RUNTIME, "robot_motion", motion):
            RUNTIME.on_disconnect(None, None, 7)

        completion.assert_called_once_with(False, "MQTT_DISCONNECTED")
        motion.set_command.assert_called_once_with("STOP")
        info.published = True
        tracker.check_pending()
        completion.assert_called_once_with(False, "MQTT_DISCONNECTED")

    def test_disconnect_invalidates_only_pre_disconnect_reservation(self):
        tracker = self.tracker(capacity=1)
        stale = tracker.reserve()
        self.assertIsNotNone(stale)

        tracker.fail_pending("MQTT_DISCONNECTED")
        current = tracker.reserve()
        self.assertIsNotNone(current)

        tracker.cancel_reservation(stale)
        self.assertIsNone(tracker.reserve())
        self.assertFalse(tracker.track_reserved(
            stale, FakePublishInfo(), Mock(), "stale"
        ))
        self.assertTrue(tracker.track_reserved(
            current, FakePublishInfo(published=True), Mock(), "current"
        ))

    def test_paho_queue_full_is_bounded_submission_failure(self):
        tracker = self.tracker()
        client = Mock()
        client.publish.return_value = FakePublishInfo(
            published=False,
            rc=RUNTIME.mqtt.MQTT_ERR_QUEUE_SIZE,
        )
        RUNTIME.mqtt_publish_confirmed.set()

        with patch.object(RUNTIME, "puback_tracker", tracker), \
                patch.object(RUNTIME, "mqtt_client", client):
            self.assertFalse(RUNTIME._publish_qos1("test/full", "{}"))

        self.assertEqual(0, tracker.pending_count)
        self.assertFalse(RUNTIME.mqtt_publish_confirmed.is_set())
        client.publish.assert_called_once()

    def test_client_has_explicit_paho_outbound_queue_bound(self):
        self.assertEqual(
            RUNTIME.MQTT_MAX_QUEUED_MESSAGES,
            RUNTIME.mqtt_client.max_queued_messages,
        )

    def test_non_positive_paho_queue_bound_is_rejected_at_startup(self):
        with patch.dict(
                os.environ, {"ARES_MQTT_MAX_QUEUED_MESSAGES": "0"}):
            with self.assertRaisesRegex(RuntimeError, "1 이상"):
                load_runtime_module()

    def test_paho_queue_reserves_capacity_for_both_tracker_classes(self):
        with patch.dict(os.environ, {
                "ARES_MQTT_PUBACK_MAX_PENDING": "64",
                "ARES_MQTT_COMMAND_PUBACK_MAX_PENDING": "128",
                "ARES_MQTT_MAX_QUEUED_MESSAGES": "191",
        }):
            with self.assertRaisesRegex(RuntimeError, "상한의 합 이상"):
                load_runtime_module()


class CommandResultPublishingTest(unittest.TestCase):
    def setUp(self):
        RUNTIME.mqtt_connected.set()
        RUNTIME.mqtt_publish_confirmed.clear()
        RUNTIME.command_result_cache.clear()
        RUNTIME.command_result_publish_gate.clear()

    def tearDown(self):
        RUNTIME.mqtt_connected.clear()
        RUNTIME.mqtt_publish_confirmed.clear()
        RUNTIME.command_result_cache.clear()
        RUNTIME.command_result_publish_gate.clear()

    @staticmethod
    def context(command_id="cmd-publish"):
        return {"commandId": command_id, "issuedAt": 100, "gait": "STOP"}

    def test_telemetry_full_does_not_block_received_then_applied(self):
        telemetry = RUNTIME.PubAckTracker(capacity=1, auto_start=False)
        telemetry_reservation = telemetry.reserve()
        telemetry.track_reserved(
            telemetry_reservation, FakePublishInfo(published=False), Mock(), "sensor"
        )
        command = RUNTIME.PubAckTracker(capacity=2, auto_start=False)
        gate = RUNTIME.CommandResultPublishGate()
        client = Mock()
        client.publish.side_effect = [
            FakePublishInfo(published=False, mid=10),
            FakePublishInfo(published=False, mid=11),
        ]
        context = self.context()

        with patch.object(RUNTIME, "puback_tracker", telemetry), \
                patch.object(RUNTIME, "command_puback_tracker", command), \
                patch.object(RUNTIME, "command_result_publish_gate", gate), \
                patch.object(RUNTIME, "mqtt_client", client):
            self.assertTrue(RUNTIME.publish_command_result(context, "RECEIVED"))
            self.assertTrue(RUNTIME.publish_command_result(context, "APPLIED"))

        statuses = [json.loads(call.args[1])["status"]
                    for call in client.publish.call_args_list]
        self.assertEqual(["RECEIVED", "APPLIED"], statuses)
        self.assertEqual(1, telemetry.pending_count)
        self.assertEqual(2, command.pending_count)

    def test_received_capacity_rejection_suppresses_applied_only_publish(self):
        command = RUNTIME.PubAckTracker(capacity=1, auto_start=False)
        occupied_info = FakePublishInfo(published=False)
        occupied = command.reserve()
        command.track_reserved(occupied, occupied_info, Mock(), "occupied")
        gate = RUNTIME.CommandResultPublishGate()
        client = Mock()
        context = self.context("cmd-denied")

        with patch.object(RUNTIME, "command_puback_tracker", command), \
                patch.object(RUNTIME, "command_result_publish_gate", gate), \
                patch.object(RUNTIME, "mqtt_client", client):
            self.assertFalse(RUNTIME.publish_command_result(context, "RECEIVED"))
            occupied_info.published = True
            command.check_pending()
            self.assertFalse(RUNTIME.publish_command_result(context, "APPLIED"))

        client.publish.assert_not_called()

    def test_failed_received_submission_is_not_cached_for_qos_replay(self):
        command = RUNTIME.PubAckTracker(capacity=2, auto_start=False)
        client = Mock()
        client.publish.return_value = FakePublishInfo(
            published=False, rc=RUNTIME.mqtt.MQTT_ERR_QUEUE_SIZE
        )
        context = self.context("cmd-received-submit-failed")

        with patch.object(RUNTIME, "command_puback_tracker", command), \
                patch.object(RUNTIME, "mqtt_client", client):
            self.assertFalse(
                RUNTIME.publish_command_result(context, "RECEIVED")
            )

        self.assertIsNone(
            RUNTIME.command_result_cache.get(context["commandId"])
        )

    def test_received_failure_keeps_guard_until_physical_stop_callback(self):
        with tempfile.TemporaryDirectory() as directory:
            lockout_path = Path(directory) / "hardware-lockout"
            motion = Mock()
            motion.is_motion_state_unconfirmed.return_value = True
            supervisor = RUNTIME.HardwareSupervisor(
                motion, Mock(), lockout_path
            )
            command = RUNTIME.PubAckTracker(capacity=2, auto_start=False)
            client = Mock()
            client.publish.return_value = FakePublishInfo(
                published=False, rc=RUNTIME.mqtt.MQTT_ERR_QUEUE_SIZE
            )
            now = int(time.time() * 1000)
            message = types.SimpleNamespace(
                topic=RUNTIME.MQTT_TOPIC_COMMANDS,
                payload=json.dumps({
                    "commandId": "cmd-guard-stop",
                    "issuedAt": now,
                    "gait": "WALK",
                }).encode("utf-8"),
            )
            RUNTIME.last_command_issued_at = 0

            with patch.object(RUNTIME, "command_puback_tracker", command), \
                    patch.object(RUNTIME, "mqtt_client", client), \
                    patch.object(RUNTIME, "robot_motion", motion), \
                    patch.object(RUNTIME, "hardware_supervisor", supervisor):
                RUNTIME.on_message(None, None, message)

            motion.set_command.assert_called_once_with("STOP")
            self.assertTrue(lockout_path.is_file())
            motion.is_motion_state_unconfirmed.return_value = False
            self.assertTrue(supervisor.clear_motion_guard())
            self.assertFalse(lockout_path.exists())

    def test_cached_old_stop_applied_cannot_clear_current_motion_guard(self):
        with tempfile.TemporaryDirectory() as directory:
            lockout_path = Path(directory) / "hardware-lockout"
            motion = Mock()
            supervisor = RUNTIME.HardwareSupervisor(
                motion, Mock(), lockout_path
            )
            current = self.context("cmd-current-walk")
            current["gait"] = "WALK"
            self.assertTrue(supervisor.arm_motion_guard(current))
            old_stop = self.context("cmd-old-stop")

            with patch.object(RUNTIME, "hardware_supervisor", supervisor), \
                    patch.object(
                        RUNTIME, "_submit_command_result_payload", return_value=True
                    ):
                self.assertTrue(RUNTIME.publish_command_result(
                    old_stop, "APPLIED", cache=False
                ))

            self.assertTrue(lockout_path.is_file())

    def test_disconnect_after_real_received_submission_caches_terminal_failure(self):
        with tempfile.TemporaryDirectory() as directory:
            lockout_path = Path(directory) / "hardware-lockout"
            motion = Mock()
            motion.is_motion_state_unconfirmed.return_value = False
            supervisor = RUNTIME.HardwareSupervisor(
                motion, Mock(), lockout_path
            )
            command = RUNTIME.PubAckTracker(capacity=2, auto_start=False)
            client = Mock()
            client.publish.return_value = FakePublishInfo(published=False)
            now = int(time.time() * 1000)
            context_id = "cmd-real-epoch"
            message = types.SimpleNamespace(
                topic=RUNTIME.MQTT_TOPIC_COMMANDS,
                payload=json.dumps({
                    "commandId": context_id,
                    "issuedAt": now,
                    "gait": "WALK",
                }).encode("utf-8"),
            )
            original_publish = RUNTIME.publish_command_result

            def publish_then_disconnect(context, status, reason=None, cache=True):
                submitted = original_publish(context, status, reason, cache)
                if status == "RECEIVED" and submitted:
                    RUNTIME.on_disconnect(None, None, 7)
                return submitted

            RUNTIME.last_command_issued_at = 0
            with patch.object(RUNTIME, "command_puback_tracker", command), \
                    patch.object(RUNTIME, "mqtt_client", client), \
                    patch.object(RUNTIME, "robot_motion", motion), \
                    patch.object(RUNTIME, "hardware_supervisor", supervisor), \
                    patch.object(
                        RUNTIME, "publish_command_result", side_effect=publish_then_disconnect
                    ):
                RUNTIME.on_message(None, None, message)

            cached = RUNTIME.command_result_cache.get(context_id)
            self.assertEqual("FAILED", cached["status"])
            self.assertEqual("MQTT_CONNECTION_EPOCH_CHANGED", cached["reason"])
            self.assertNotIn(
                unittest.mock.call("WALK", unittest.mock.ANY),
                motion.set_command.call_args_list,
            )

    def test_terminal_racing_received_is_deferred_and_keeps_paho_order(self):
        command = RUNTIME.PubAckTracker(capacity=2, auto_start=False)
        gate = RUNTIME.CommandResultPublishGate()
        client = Mock()
        context = self.context("cmd-race")
        publish_count = 0

        def publish_side_effect(*_args, **_kwargs):
            nonlocal publish_count
            publish_count += 1
            if publish_count == 1:
                self.assertTrue(RUNTIME.publish_command_result(context, "APPLIED"))
            return FakePublishInfo(published=False, mid=publish_count)

        client.publish.side_effect = publish_side_effect
        with patch.object(RUNTIME, "command_puback_tracker", command), \
                patch.object(RUNTIME, "command_result_publish_gate", gate), \
                patch.object(RUNTIME, "mqtt_client", client):
            self.assertTrue(RUNTIME.publish_command_result(context, "RECEIVED"))

        statuses = [json.loads(call.args[1])["status"]
                    for call in client.publish.call_args_list]
        self.assertEqual(["RECEIVED", "APPLIED"], statuses)
        self.assertEqual(2, command.pending_count)

    def test_full_command_result_tracker_rejects_walk_before_motion(self):
        command = RUNTIME.PubAckTracker(capacity=1, auto_start=False)
        occupied = command.reserve()
        command.track_reserved(
            occupied, FakePublishInfo(published=False), Mock(), "occupied"
        )
        motion = Mock()
        now = int(time.time() * 1000)
        message = types.SimpleNamespace(
            topic=RUNTIME.MQTT_TOPIC_COMMANDS,
            payload=json.dumps({
                "commandId": "cmd-backpressure",
                "issuedAt": now,
                "gait": "WALK",
            }).encode("utf-8"),
        )
        RUNTIME.last_command_issued_at = 0

        with patch.object(RUNTIME, "command_puback_tracker", command), \
                patch.object(RUNTIME, "robot_motion", motion):
            RUNTIME.on_message(None, None, message)

        motion.set_command.assert_called_once_with("STOP")
        self.assertEqual(0, RUNTIME.last_command_issued_at)

    def test_hardware_disconnect_drains_terminal_reservation(self):
        command = RUNTIME.PubAckTracker(capacity=1, auto_start=False)
        context = self.context("cmd-disconnect-drain")
        token = command.reserve()
        RUNTIME.terminal_result_reservations.put(context, token)
        ack_tracker = Mock()
        controller = RUNTIME.RobotMotionController(ack_tracker, enabled=True)
        controller.serial = Mock()
        controller.command = "WALK"
        controller.applied_command = None
        controller.command_contexts = [context]
        controller.set_result_callback(RUNTIME.publish_command_result)
        RUNTIME.mqtt_connected.clear()

        with patch.object(RUNTIME, "command_puback_tracker", command):
            controller.disconnect_hardware("test serial loss")

        replacement = command.reserve()
        self.assertIsNotNone(replacement)
        command.cancel_reservation(replacement)
        self.assertIsNone(RUNTIME.terminal_result_reservations.take(context))


class PersonAlertPubAckTest(unittest.TestCase):
    def test_alert_state_changes_only_after_confirmed_puback(self):
        stream = RUNTIME.VideoStream()
        completion = {}

        def submit(_confidence, callback, **_kwargs):
            completion["callback"] = callback
            return True

        with patch.object(RUNTIME, "publish_person_alert", side_effect=submit), \
                patch.object(RUNTIME.time, "monotonic", return_value=100.0):
            stream._update_person_detection(0.9)

        self.assertTrue(stream.alert_pending)
        self.assertFalse(stream.person_present)
        self.assertEqual(float("-inf"), stream.last_alert_success_at)

        with patch.object(RUNTIME.time, "monotonic", return_value=101.0):
            completion["callback"](True, None)

        self.assertFalse(stream.alert_pending)
        self.assertTrue(stream.person_present)
        self.assertEqual(101.0, stream.last_alert_success_at)

    def test_cooldown_keeps_no_stale_detection_until_an_attempt_is_allowed(self):
        stream = RUNTIME.VideoStream()
        stream.last_alert_success_at = 100.0
        with patch.object(RUNTIME, "publish_person_alert") as publish:
            with patch.object(RUNTIME.time, "monotonic", return_value=120.0):
                stream._update_person_detection(0.8, {"timestamp": 1000})
            self.assertIsNone(stream.person_event)
            with patch.object(RUNTIME.time, "monotonic", return_value=160.0):
                stream._update_person_detection(0.9, {"timestamp": 2000})
        self.assertEqual(2000, stream.person_event["timestamp"])
        publish.assert_called_once()

    def test_submission_failure_clears_pending_without_false_success(self):
        stream = RUNTIME.VideoStream()

        with patch.object(RUNTIME, "publish_person_alert", return_value=False), \
                patch.object(RUNTIME.time, "monotonic", return_value=100.0):
            stream._update_person_detection(0.9)

        self.assertFalse(stream.alert_pending)
        self.assertFalse(stream.person_present)
        self.assertEqual(float("-inf"), stream.last_alert_success_at)
        self.assertEqual(100.0, stream.last_alert_attempt_at)

    def test_timeout_uses_retry_delay_not_success_cooldown(self):
        stream = RUNTIME.VideoStream()
        completions = []
        event_ids = []

        def submit(_confidence, callback, **kwargs):
            completions.append(callback)
            event_ids.append(kwargs["detection"]["eventId"])
            return True

        with patch.object(RUNTIME, "publish_person_alert", side_effect=submit):
            with patch.object(RUNTIME.time, "monotonic", return_value=100.0):
                stream._update_person_detection(0.9)
            completions[0](False, "PUBACK_TIMEOUT")
            with patch.object(RUNTIME.time, "monotonic", return_value=104.9):
                stream._update_person_detection(0.9)
            self.assertEqual(1, len(completions))
            with patch.object(RUNTIME.time, "monotonic", return_value=105.0):
                stream._update_person_detection(0.9)

        self.assertEqual(2, len(completions))
        self.assertEqual(1, len(set(event_ids)))
        self.assertEqual(float("-inf"), stream.last_alert_success_at)


class PiYoloModelPathTest(unittest.TestCase):
    def test_hailo_loader_does_not_fall_back_to_ultralytics(self):
        module = types.ModuleType("hailo_detector")
        module.HailoDetector = Mock(side_effect=RuntimeError("Hailo library unavailable"))
        cpu = types.ModuleType("ultralytics")
        cpu.YOLO = Mock()
        with patch.dict(sys.modules, {"hailo_detector": module, "ultralytics": cpu}), \
                patch.object(RUNTIME, "YOLO_BACKEND", "hailo"), \
                patch.object(RUNTIME, "YOLO_IMAGE_SIZE", 640), \
                patch.object(RUNTIME, "resolve_yolo_model_path", return_value=Path("test.hef")):
            with self.assertRaisesRegex(RuntimeError, "Hailo library unavailable"):
                RUNTIME.load_yolo_model()
        module.HailoDetector.assert_called_once_with(Path("test.hef"))
        cpu.YOLO.assert_not_called()

    def test_hailo_rejects_incorrect_image_size(self):
        with patch.object(RUNTIME, "YOLO_BACKEND", "hailo"), \
                patch.object(RUNTIME, "YOLO_IMAGE_SIZE", 320), \
                patch.object(RUNTIME, "resolve_yolo_model_path", return_value=Path("test.hef")):
            with self.assertRaisesRegex(ValueError, "IMAGE_SIZE=640"):
                RUNTIME.load_yolo_model()

    def test_accepts_ncnn_model_directory_for_pi5(self):
        with tempfile.TemporaryDirectory() as directory:
            model_directory = Path(directory) / "yolov8n_ncnn_model"
            model_directory.mkdir()
            self.assertEqual(
                model_directory,
                RUNTIME.resolve_yolo_model_path(model_directory),
            )

    def test_rejects_missing_model_path(self):
        with tempfile.TemporaryDirectory() as directory:
            missing = Path(directory) / "missing.pt"
            with self.assertRaises(FileNotFoundError):
                RUNTIME.resolve_yolo_model_path(missing)


class PiYoloFrameTest(unittest.TestCase):
    def test_camera_requests_opencv_bgr_layout_and_configured_resolution(self):
        stream = RUNTIME.VideoStream()
        camera = Mock()
        camera.create_video_configuration.return_value = {"configured": True}
        with patch.object(RUNTIME, "Picamera2", return_value=camera):
            stream._open_camera()
        camera.create_video_configuration.assert_called_once_with(main={
            "size": (RUNTIME.CAMERA_WIDTH, RUNTIME.CAMERA_HEIGHT),
            "format": "RGB888",
        })
        camera.configure.assert_called_once_with({"configured": True})
        camera.start.assert_called_once_with()
        self.assertTrue(stream.camera_ready)

    def test_opencv_backend_opens_and_releases_usb_camera(self):
        stream = RUNTIME.VideoStream()
        camera = Mock()
        camera.isOpened.return_value = True
        with patch.object(RUNTIME, "CAMERA_BACKEND", "opencv"), \
                patch.object(RUNTIME, "CAMERA_DEVICE", "/dev/video7"), \
                patch.object(RUNTIME.cv2, "VideoCapture", return_value=camera):
            stream._open_camera()
            RUNTIME.cv2.VideoCapture.assert_called_once_with(
                "/dev/video7", RUNTIME.cv2.CAP_V4L2)
            self.assertTrue(stream.camera_ready)
            stream._close_camera()
        camera.release.assert_called_once_with()
        self.assertFalse(stream.camera_ready)

    def test_local_inference_produces_annotated_jpeg_and_matching_detection(self):
        stream = RUNTIME.VideoStream()
        stream.running = True
        stream.yolo_enabled = True
        frame = np.zeros((480, 640, 3), dtype=np.uint8)
        frame[0, 0] = [10, 20, 30]
        stream.camera = Mock()
        stream.camera.capture_array.return_value = frame
        boxes = Mock()
        boxes.cls.tolist.return_value = [0, 2]
        boxes.conf.tolist.return_value = [0.91, 0.99]
        boxes.xyxy.tolist.return_value = [[10, 20, 110, 220], [0, 0, 5, 5]]
        result = Mock(boxes=boxes)
        annotated = np.full_like(frame, 7)
        result.plot.return_value = annotated
        inference = Mock(return_value=[result])
        encoded = Mock()
        encoded.tobytes.return_value = b"annotated-jpeg"
        seen = []

        def record(confidence, detection):
            seen.append((confidence, detection))
            stream.running = False

        with patch.object(RUNTIME, "model", inference), \
                patch.object(RUNTIME.cv2, "imencode", return_value=(True, encoded)) as jpeg, \
                patch.object(stream, "_update_person_detection", side_effect=record):
            stream._capture_loop()

        self.assertEqual(b"annotated-jpeg", stream.latest_frame)
        self.assertTrue(np.array_equal(frame, inference.call_args.args[0]))
        self.assertTrue(np.array_equal(annotated, jpeg.call_args.args[1]))
        self.assertEqual(RUNTIME.JPEG_QUALITY, jpeg.call_args.args[2][1])
        self.assertEqual(0.91, seen[0][0])
        self.assertEqual(640, seen[0][1]["frameWidth"])
        self.assertEqual(
            {"x": 10.0, "y": 20.0, "width": 100.0, "height": 200.0},
            seen[0][1]["boundingBox"],
        )
        self.assertEqual(320, inference.call_args.kwargs["imgsz"])
        self.assertEqual([0], inference.call_args.kwargs["classes"])

    def test_inference_failure_does_not_publish_raw_frame(self):
        stream = RUNTIME.VideoStream()
        stream.running = True
        stream.yolo_enabled = True
        stream.camera = Mock()
        stream.camera.capture_array.return_value = np.zeros((480, 640, 3), dtype=np.uint8)
        stream.latest_frame = b"old-frame"
        stream.last_frame_at = time.monotonic()
        with patch.object(RUNTIME, "model", Mock(side_effect=RuntimeError("inference failed"))), \
                patch.object(RUNTIME.time, "sleep", side_effect=lambda _delay: setattr(stream, "running", False)):
            stream._capture_loop()
        self.assertIsNone(stream.latest_frame)
        self.assertIsNone(stream.last_frame_at)
        self.assertIn("inference failed", stream.yolo_error)


class PiYoloAlertContractTest(unittest.TestCase):
    def test_person_alert_keeps_frame_metadata_for_backend_and_frontend(self):
        detection = {
            "timestamp": 1_790_000_000_123,
            "position": {"posX": 3.0, "posY": 4.0, "heading": 180.0},
            "frameWidth": 640,
            "frameHeight": 480,
            "boundingBox": {"x": 12.5, "y": 20.0, "width": 50.0, "height": 100.0},
        }
        motion = Mock()
        motion.position_snapshot.return_value = {
            "posX": 1.0, "posY": 2.0, "heading": 90.0,
        }
        with patch.object(RUNTIME, "robot_motion", motion), \
                patch.object(RUNTIME, "_publish_qos1", return_value=True) as publish:
            self.assertTrue(RUNTIME.publish_person_alert(
                0.87654, detection=detection))

        topic, body = publish.call_args.args
        payload = json.loads(body)
        self.assertEqual(RUNTIME.MQTT_TOPIC_ALERT, topic)
        self.assertEqual(detection["timestamp"], payload["timestamp"])
        self.assertEqual("person", payload["objectType"])
        self.assertEqual(0.8765, payload["detectionConfidence"])
        self.assertEqual(detection["boundingBox"], payload["boundingBox"])
        self.assertEqual(640, payload["frameWidth"])
        self.assertEqual(480, payload["frameHeight"])
        self.assertEqual("DEAD_RECKONING", payload["locationSource"])
        self.assertEqual(3.0, payload["posX"])
        motion.position_snapshot.assert_not_called()
        self.assertEqual(
            detection["timestamp"],
            int(RUNTIME.datetime.fromisoformat(payload["detectedAt"]).timestamp() * 1000),
        )
        self.assertTrue(payload["eventId"].startswith(RUNTIME.ROBOT_ID + ":"))

    def test_missing_model_rejects_video_without_disabling_control_service(self):
        with patch.object(RUNTIME, "ENABLE_YOLO", True), \
                patch.object(RUNTIME, "model", None):
            response = RUNTIME.app.test_client().get(
                "/video_feed",
                headers={"X-Ares-Video-Key": RUNTIME.VIDEO_ACCESS_KEY},
            )
        self.assertEqual(503, response.status_code)


class PiHailoFrameTest(unittest.TestCase):
    def test_hailo_annotation_and_alert_keep_original_frame_metadata(self):
        stream = RUNTIME.VideoStream()
        stream.running = stream.yolo_enabled = True
        camera = Mock()
        stream.camera = camera
        camera.capture_array.return_value = np.zeros((480, 640, 3), dtype=np.uint8)
        annotated = np.ones((480, 640, 3), dtype=np.uint8)
        detector = Mock()
        detector.infer.return_value = (annotated, [(20, 30, 80, 160, .8), (160, 120, 480, 360, .95)])
        encoded = Mock()
        encoded.tobytes.return_value = b'hailo-annotated'
        motion = Mock()
        position = {'posX': 1.0, 'posY': 2.0, 'heading': 90.0}
        motion.position_snapshot.return_value = position

        def stop_after_detection(*args, **kwargs):
            stream.running = False

        with patch.object(RUNTIME, 'YOLO_BACKEND', 'hailo'), \
                patch.object(RUNTIME, 'model', detector), \
                patch.object(RUNTIME, 'robot_motion', motion), \
                patch.object(RUNTIME.cv2, 'imencode', return_value=(True, encoded)) as jpeg, \
                patch.object(stream, '_update_person_detection', side_effect=stop_after_detection) as alert:
            stream._capture_loop()
        detector.assert_not_called()  # No Ultralytics-style model(frame, device='cpu') call.
        detector.infer.assert_called_once()
        detector.close.assert_called_once()
        self.assertIs(annotated, jpeg.call_args.args[1])
        self.assertEqual(b'hailo-annotated', stream.latest_frame)
        self.assertIsNotNone(stream.yolo_inference_ms)
        self.assertIsNone(stream.yolo_error)
        self.assertEqual(.95, alert.call_args.args[0])
        detection = alert.call_args.kwargs['detection']
        self.assertEqual(position, detection['position'])
        self.assertEqual((640, 480), (detection['frameWidth'], detection['frameHeight']))
        self.assertEqual({'x': 160.0, 'y': 120.0, 'width': 320.0, 'height': 240.0}, detection['boundingBox'])
        self.assertIsInstance(detection['timestamp'], int)

    def test_hailo_failure_clears_video_and_health_without_cpu_or_alert(self):
        stream = RUNTIME.VideoStream()
        stream.running = stream.yolo_enabled = True
        stream.camera = Mock()
        stream.camera.capture_array.return_value = np.zeros((480, 640, 3), dtype=np.uint8)
        stream.latest_frame = b'old-frame'
        stream.last_frame_at = time.monotonic()
        stream.yolo_inference_ms = 12.0
        detector = Mock()
        detector.infer.side_effect = RuntimeError('Hailo timeout')
        with patch.object(RUNTIME, 'YOLO_BACKEND', 'hailo'), \
                patch.object(RUNTIME, 'ENABLE_YOLO', True), \
                patch.object(RUNTIME, 'model', detector), \
                patch.object(RUNTIME, 'video_stream', stream), \
                patch.object(RUNTIME.cv2, 'imencode') as jpeg, \
                patch.object(stream, '_update_person_detection') as alert, \
                patch.object(RUNTIME.time, 'sleep', side_effect=lambda _: setattr(stream, 'running', False)):
            stream._capture_loop()
            response = RUNTIME.app.test_client().get('/health', headers={
                'X-Ares-Video-Key': RUNTIME.VIDEO_ACCESS_KEY})
        self.assertIsNone(stream.latest_frame)
        self.assertIsNone(stream.last_frame_at)
        self.assertIsNone(stream.yolo_inference_ms)
        self.assertEqual('Hailo timeout', stream.yolo_error)
        self.assertEqual('hailo', response.json['yoloBackend'])
        self.assertFalse(response.json['videoFresh'])
        self.assertEqual('degraded', response.json['status'])
        alert.assert_not_called()
        jpeg.assert_not_called()
        detector.assert_not_called()
        detector.close.assert_called_once()


class HealthEndpointTest(unittest.TestCase):
    def setUp(self):
        RUNTIME.video_stream.last_frame_at = time.monotonic()

    def tearDown(self):
        RUNTIME.video_stream.last_frame_at = None

    def get_health(self):
        return RUNTIME.app.test_client().get(
            "/health",
            headers={"X-Ares-Video-Key": RUNTIME.VIDEO_ACCESS_KEY},
        )

    def test_health_is_ok_only_when_every_required_runtime_is_ready(self):
        motion = Mock()
        motion.is_hardware_ready.return_value = True
        with patch.object(RUNTIME, "robot_motion", motion), \
                patch.object(RUNTIME.video_stream, "camera_ready", True), \
                patch.object(RUNTIME.video_stream, "running", True):
            RUNTIME.mqtt_connected.set()
            RUNTIME.mqtt_publish_confirmed.set()
            response = self.get_health()
        RUNTIME.mqtt_connected.clear()
        RUNTIME.mqtt_publish_confirmed.clear()

        self.assertEqual(200, response.status_code)
        self.assertEqual("ok", response.json["status"])
        self.assertTrue(response.json["mqtt"])
        self.assertTrue(response.json["mqttPublishConfirmed"])

    def test_health_is_degraded_and_exposes_mqtt_disconnect(self):
        motion = Mock()
        motion.is_hardware_ready.return_value = True
        RUNTIME.mqtt_connected.clear()
        RUNTIME.mqtt_publish_confirmed.clear()
        with patch.object(RUNTIME, "robot_motion", motion), \
                patch.object(RUNTIME.video_stream, "camera_ready", True), \
                patch.object(RUNTIME.video_stream, "running", True):
            response = self.get_health()

        self.assertEqual(200, response.status_code)
        self.assertEqual("degraded", response.json["status"])
        self.assertFalse(response.json["mqtt"])
        self.assertFalse(response.json["mqttPublishConfirmed"])

    def test_stale_video_degrades_health_even_when_hardware_and_mqtt_are_ready(self):
        motion = Mock()
        motion.is_hardware_ready.return_value = True
        RUNTIME.mqtt_connected.set()
        RUNTIME.mqtt_publish_confirmed.set()
        try:
            with patch.object(RUNTIME, "robot_motion", motion), \
                    patch.object(RUNTIME.video_stream, "camera_ready", True), \
                    patch.object(RUNTIME.video_stream, "running", True), \
                    patch.object(RUNTIME.video_stream, "last_frame_at", time.monotonic() - 6):
                response = self.get_health()
        finally:
            RUNTIME.mqtt_connected.clear()
            RUNTIME.mqtt_publish_confirmed.clear()
        self.assertEqual("degraded", response.json["status"])
        self.assertFalse(response.json["videoFresh"])

    def test_health_authentication_is_unchanged(self):
        response = RUNTIME.app.test_client().get("/health")

        self.assertEqual(401, response.status_code)

    def test_each_required_runtime_can_degrade_health(self):
        cases = (
            (False, True, True, True, True),
            (True, False, True, True, True),
            (True, True, False, True, True),
            (True, True, True, False, True),
            (True, True, True, True, False),
        )
        for camera, video_worker, arduino, mqtt_ready, publish_ready in cases:
            with self.subTest(
                    camera=camera, videoWorker=video_worker,
                    arduino=arduino, mqtt=mqtt_ready,
                    mqttPublishConfirmed=publish_ready):
                motion = Mock()
                motion.is_hardware_ready.return_value = arduino
                if mqtt_ready:
                    RUNTIME.mqtt_connected.set()
                else:
                    RUNTIME.mqtt_connected.clear()
                if publish_ready:
                    RUNTIME.mqtt_publish_confirmed.set()
                else:
                    RUNTIME.mqtt_publish_confirmed.clear()
                with patch.object(RUNTIME, "robot_motion", motion), \
                        patch.object(RUNTIME.video_stream, "camera_ready", camera), \
                        patch.object(RUNTIME.video_stream, "running", video_worker):
                    response = self.get_health()
                self.assertEqual("degraded", response.json["status"])
        RUNTIME.mqtt_connected.clear()
        RUNTIME.mqtt_publish_confirmed.clear()

    def test_puback_confirmation_recovers_health_and_timeout_degrades_it(self):
        motion = Mock()
        motion.is_hardware_ready.return_value = True
        tracker = RUNTIME.PubAckTracker(timeout_sec=0.1, auto_start=False)
        confirmed = FakePublishInfo(published=False, mid=20)
        timed_out = FakePublishInfo(published=False, mid=21)
        client = Mock()
        client.publish.side_effect = [confirmed, timed_out]
        RUNTIME.mqtt_connected.set()
        RUNTIME.mqtt_publish_confirmed.clear()

        with patch.object(RUNTIME, "robot_motion", motion), \
                patch.object(RUNTIME.video_stream, "camera_ready", True), \
                patch.object(RUNTIME.video_stream, "running", True), \
                patch.object(RUNTIME, "puback_tracker", tracker), \
                patch.object(RUNTIME, "mqtt_client", client):
            self.assertEqual("degraded", self.get_health().json["status"])
            self.assertTrue(RUNTIME._publish_qos1("test/health", "{}"))
            confirmed.published = True
            tracker.check_pending()
            self.assertEqual("ok", self.get_health().json["status"])

            self.assertTrue(RUNTIME._publish_qos1("test/health", "{}"))
            tracker.check_pending(now=time.monotonic() + 1.0)
            response = self.get_health()

        self.assertEqual("degraded", response.json["status"])
        self.assertFalse(response.json["mqttPublishConfirmed"])
        RUNTIME.mqtt_connected.clear()
        RUNTIME.mqtt_publish_confirmed.clear()


class SerialLineAccumulatorTest(unittest.TestCase):
    def test_partial_ack_is_not_dispatched_until_newline_arrives(self):
        accumulator = RUNTIME.SerialLineAccumulator(max_line_bytes=512)

        self.assertEqual([], accumulator.feed(b"ACK:F"))
        self.assertEqual([], accumulator.feed(b"RAME:7"))
        self.assertEqual(["ACK:FRAME:7"], accumulator.feed(b"\n"))

    def test_multiple_lines_and_partial_tail_are_preserved(self):
        accumulator = RUNTIME.SerialLineAccumulator(max_line_bytes=512)

        self.assertEqual(
            ["ACK:FRAME:1", 'IMU:{"seq":2}'],
            accumulator.feed(b'ACK:FRAME:1\nIMU:{"seq":2}\nSENS'),
        )
        self.assertEqual(
            ['SENSOR:{"millis":3}'],
            accumulator.feed(b'OR:{"millis":3}\n'),
        )

    def test_oversized_line_is_dropped_and_next_line_recovers(self):
        accumulator = RUNTIME.SerialLineAccumulator(max_line_bytes=8)

        self.assertEqual([], accumulator.feed(b"123456789"))
        self.assertEqual(["OK"], accumulator.feed(b"discarded\nOK\n"))


class ArduinoReconnectStateTest(unittest.TestCase):
    def test_successful_connection_resets_imu_sequence_history(self):
        tracker = Mock()
        tracker.enable.return_value = 7
        controller = RUNTIME.RobotMotionController(tracker, enabled=True)
        serial = types.SimpleNamespace(is_open=True)

        with patch.object(RUNTIME, "connect_serial", return_value=serial), \
                patch.object(RUNTIME, "TripodGait", return_value=Mock()), \
                patch.object(RUNTIME.attitude_state, "reset") as reset:
            self.assertTrue(controller.start())

        reset.assert_called_once_with()
        self.assertEqual(7, controller.ack_generation)

    def test_disconnect_invalidates_ack_generation_and_imu_history(self):
        tracker = Mock()
        controller = RUNTIME.RobotMotionController(tracker, enabled=True)
        serial = types.SimpleNamespace(is_open=True, close=Mock())
        controller.serial = serial
        controller.gait = Mock()
        controller.ack_generation = 7

        with patch.object(RUNTIME.attitude_state, "reset") as reset:
            controller.disconnect_hardware("test disconnect")

        tracker.disable.assert_called_once_with(7)
        reset.assert_called_once_with()
        serial.close.assert_called_once_with()
        self.assertIsNone(controller.serial)

    def test_runtime_i2c_fault_latches_supervisor_and_blocks_reopen(self):
        tracker = Mock()
        motion = Mock()
        motion.serial = types.SimpleNamespace()
        motion.is_hardware_ready.return_value = False
        motion.is_motion_state_unconfirmed.return_value = False
        supervisor = RUNTIME.HardwareSupervisor(motion, tracker)

        with patch.object(RUNTIME, "publish_robot_status") as publish_status:
            supervisor.report_failure("Arduino I2C timeout latch 감지")
            supervisor.running = True
            supervisor.wake_event.wait = Mock(
                side_effect=lambda _timeout: setattr(supervisor, "running", False)
            )
            supervisor._run()

        self.assertEqual(
            "Arduino I2C timeout latch 감지", supervisor.hardware_lockout_reason
        )
        motion.start.assert_not_called()
        publish_status.assert_called_with(
            "ERROR", "Arduino I2C timeout latch 감지"
        )

    def test_initial_i2c_timeout_handshake_latches_without_typed_gait_error(self):
        tracker = Mock()
        motion = Mock()
        motion.is_hardware_ready.return_value = False
        motion.start.return_value = False
        motion.last_start_error = "Arduino HELLO 거부: I2C_TIMEOUT"
        supervisor = RUNTIME.HardwareSupervisor(motion, tracker)
        supervisor.running = True
        supervisor.wake_event.wait = Mock(
            side_effect=lambda _timeout: setattr(supervisor, "running", False)
        )

        with patch.object(RUNTIME, "publish_robot_status"):
            supervisor._run()

        motion.start.assert_called_once_with()
        self.assertEqual(
            "Arduino HELLO 거부: I2C_TIMEOUT", supervisor.hardware_lockout_reason
        )

    def test_serial_timeout_latched_nack_blocks_automatic_dtr_reopen(self):
        tracker = Mock()
        motion = Mock()
        motion.is_hardware_ready.return_value = False
        motion.start.return_value = False
        motion.last_start_error = "Arduino HELLO 거부: SERIAL_TIMEOUT_LATCHED"
        supervisor = RUNTIME.HardwareSupervisor(motion, tracker)
        run_count = 0

        def finish_after_second_wait(_timeout):
            nonlocal run_count
            run_count += 1
            if run_count >= 2:
                supervisor.running = False

        supervisor.running = True
        supervisor.wake_event.wait = Mock(side_effect=finish_after_second_wait)

        with patch.object(RUNTIME, "publish_robot_status") as publish_status:
            supervisor._run()

        motion.start.assert_called_once_with()
        self.assertEqual(
            "Arduino HELLO 거부: SERIAL_TIMEOUT_LATCHED",
            supervisor.hardware_lockout_reason,
        )
        publish_status.assert_called_with(
            "ERROR", "Arduino HELLO 거부: SERIAL_TIMEOUT_LATCHED"
        )

    def test_generic_serial_fault_keeps_reconnect_enabled(self):
        tracker = Mock()
        motion = Mock()
        motion.serial = types.SimpleNamespace()
        motion.is_hardware_ready.return_value = False
        motion.is_motion_state_unconfirmed.return_value = False
        motion.start.return_value = False
        motion.last_start_error = "serial timeout"
        supervisor = RUNTIME.HardwareSupervisor(motion, tracker)

        with patch.object(RUNTIME, "publish_robot_status"):
            supervisor.report_failure("serial watchdog timeout")
            supervisor.running = True
            supervisor.wake_event.wait = Mock(
                side_effect=lambda _timeout: setattr(supervisor, "running", False)
            )
            supervisor._run()

        self.assertIsNone(supervisor.hardware_lockout_reason)
        motion.start.assert_called_once_with()

    def test_missing_calibration_is_reported_to_dashboard_without_marking_online(self):
        motion = Mock()
        motion.is_hardware_ready.return_value = False
        motion.start.return_value = False
        motion.last_start_error = (
            "Arduino HELLO 거부: CALIBRATION_REQUIRED — "
            "받침대에서 ARES 보정값을 저장한 뒤 다시 시작하세요."
        )
        supervisor = RUNTIME.HardwareSupervisor(motion, Mock())
        supervisor.running = True
        supervisor.wake_event.wait = Mock(
            side_effect=lambda _timeout: setattr(supervisor, "running", False)
        )
        with patch.object(RUNTIME, "publish_robot_status") as publish_status:
            supervisor._run()
        publish_status.assert_called_once_with("ERROR", motion.last_start_error)
        motion.start_worker.assert_not_called()


class ArduinoSensorReceiverProtocolTest(unittest.TestCase):
    def setUp(self):
        self.ack_tracker = Mock()
        self.attitude_update = Mock(return_value=True)
        update_patcher = patch.object(
            RUNTIME.attitude_state, "update", self.attitude_update
        )
        update_patcher.start()
        self.addCleanup(update_patcher.stop)
        self.receiver = RUNTIME.ArduinoSensorReceiver(
            types.SimpleNamespace(), self.ack_tracker, 4
        )

    def test_imu_line_updates_shared_attitude_without_mqtt_publish(self):
        self.ack_tracker.feed_line.return_value = False
        payload = {
            "seq": 42,
            "millis": 1000,
            "roll": 1.25,
            "pitch": -2.5,
            "valid": True,
        }

        with patch.object(RUNTIME, "publish_sensor_data") as publish:
            accepted = self.receiver._handle_line("IMU:" + json.dumps(payload))

        self.attitude_update.assert_called_once_with(payload)
        publish.assert_not_called()
        self.assertTrue(accepted)

    def test_invalid_imu_json_is_dropped_without_touching_attitude(self):
        self.ack_tracker.feed_line.return_value = False

        accepted = self.receiver._handle_line("IMU:{broken")

        self.attitude_update.assert_not_called()
        self.assertFalse(accepted)

    def test_latched_i2c_fault_in_imu_forces_hardware_reconnect(self):
        fault_callback = Mock()
        receiver = RUNTIME.ArduinoSensorReceiver(
            types.SimpleNamespace(), self.ack_tracker, 4, fault_callback
        )
        receiver.running = True
        self.ack_tracker.feed_line.return_value = False
        payload = {
            "seq": 42,
            "millis": 1000,
            "roll": 1.25,
            "pitch": -2.5,
            "valid": False,
            "busFault": True,
        }

        accepted = receiver._handle_line("IMU:" + json.dumps(payload))

        self.assertFalse(accepted)
        self.assertFalse(receiver.running)
        self.attitude_update.assert_not_called()
        fault_callback.assert_called_once_with("Arduino I2C timeout latch 감지")

    def test_i2c_fault_reports_verified_pca_source(self):
        fault_callback = Mock()
        receiver = RUNTIME.ArduinoSensorReceiver(
            types.SimpleNamespace(), self.ack_tracker, 4, fault_callback
        )
        receiver.running = True
        self.ack_tracker.feed_line.return_value = False
        payload = {
            "seq": 42,
            "millis": 1000,
            "roll": 1.25,
            "pitch": -2.5,
            "valid": False,
            "busFault": True,
            "busFaultSource": "PCA_0X41",
        }

        accepted = receiver._handle_line("IMU:" + json.dumps(payload))

        self.assertFalse(accepted)
        fault_callback.assert_called_once_with(
            "Arduino I2C timeout latch 감지: PCA_0X41"
        )

    def test_i2c_fault_reaches_supervisor_disconnect_and_error_status(self):
        source_serial = types.SimpleNamespace()
        motion = Mock()
        motion.serial = source_serial
        supervisor = RUNTIME.HardwareSupervisor(motion, self.ack_tracker)
        receiver = RUNTIME.ArduinoSensorReceiver(
            source_serial,
            self.ack_tracker,
            4,
            lambda reason: supervisor.report_failure(reason, source_serial),
        )
        receiver.running = True
        self.ack_tracker.feed_line.return_value = False

        with patch.object(RUNTIME, "publish_robot_status") as publish_status:
            accepted = receiver._handle_line(
                'IMU:{"seq":42,"valid":false,"busFault":true}'
            )

        self.assertFalse(accepted)
        motion.disconnect_hardware.assert_called_once_with(
            "Arduino I2C timeout latch 감지"
        )
        publish_status.assert_called_once_with(
            "ERROR", "Arduino I2C timeout latch 감지"
        )

    def test_motion_hold_latched_status_reaches_supervisor_and_blocks_reopen(self):
        source_serial = types.SimpleNamespace()
        motion = Mock()
        motion.serial = source_serial
        motion.is_hardware_ready.return_value = False
        supervisor = RUNTIME.HardwareSupervisor(motion, self.ack_tracker)
        receiver = RUNTIME.ArduinoSensorReceiver(
            source_serial,
            self.ack_tracker,
            4,
            lambda reason: supervisor.report_failure(reason, source_serial),
        )
        receiver.running = True
        self.ack_tracker.feed_line.return_value = False

        with patch.object(RUNTIME, "publish_robot_status") as publish_status:
            accepted = receiver._handle_line(
                "STATUS:SERIAL_TIMEOUT:MOTION_HOLD_LATCHED"
            )
            supervisor.running = True
            supervisor.wake_event.wait = Mock(
                side_effect=lambda _timeout: setattr(supervisor, "running", False)
            )
            supervisor._run()

        self.assertFalse(accepted)
        self.assertFalse(receiver.running)
        self.assertEqual(
            "Arduino SERIAL_TIMEOUT_LATCHED 감지",
            supervisor.hardware_lockout_reason,
        )
        motion.disconnect_hardware.assert_called_once_with(
            "Arduino SERIAL_TIMEOUT_LATCHED 감지"
        )
        motion.start.assert_not_called()
        publish_status.assert_called_once_with(
            "ERROR", "Arduino SERIAL_TIMEOUT_LATCHED 감지"
        )

    def test_motion_latch_persist_failure_also_blocks_serial_reopen(self):
        source_serial = types.SimpleNamespace()
        motion = Mock()
        motion.serial = source_serial
        supervisor = RUNTIME.HardwareSupervisor(motion, self.ack_tracker)
        receiver = RUNTIME.ArduinoSensorReceiver(
            source_serial,
            self.ack_tracker,
            4,
            lambda reason: supervisor.report_failure(reason, source_serial),
        )
        receiver.running = True
        self.ack_tracker.feed_line.return_value = False

        with patch.object(RUNTIME, "publish_robot_status") as publish_status:
            accepted = receiver._handle_line(
                "STATUS:SERIAL_TIMEOUT:MOTION_HOLD_LATCH_PERSIST_FAILED"
            )

        self.assertFalse(accepted)
        self.assertFalse(receiver.running)
        self.assertEqual(
            "Arduino SERIAL_TIMEOUT_LATCH 저장 실패 감지",
            supervisor.hardware_lockout_reason,
        )
        motion.disconnect_hardware.assert_called_once_with(
            "Arduino SERIAL_TIMEOUT_LATCH 저장 실패 감지"
        )
        publish_status.assert_called_once_with(
            "ERROR", "Arduino SERIAL_TIMEOUT_LATCH 저장 실패 감지"
        )

    def test_protocol_loss_during_unconfirmed_motion_persists_across_restart(self):
        with tempfile.TemporaryDirectory() as directory:
            lockout_path = Path(directory) / "hardware-lockout"
            source_serial = types.SimpleNamespace()
            motion = Mock()
            motion.serial = source_serial
            motion.is_motion_state_unconfirmed.return_value = True
            first = RUNTIME.HardwareSupervisor(
                motion, self.ack_tracker, lockout_path
            )

            with patch.object(RUNTIME, "publish_robot_status"):
                first.report_failure(
                    "5초 동안 Arduino 데이터와 ACK를 수신하지 못함",
                    source_serial,
                )

            expected = first.hardware_lockout_reason
            self.assertIn("motion state unconfirmed", expected)
            self.assertEqual(expected, lockout_path.read_text().strip())

            restarted_motion = Mock()
            restarted_motion.is_hardware_ready.return_value = False
            restarted = RUNTIME.HardwareSupervisor(
                restarted_motion, self.ack_tracker, lockout_path
            )
            restarted.running = True
            restarted.wake_event.wait = Mock(
                side_effect=lambda _timeout: setattr(restarted, "running", False)
            )
            restarted._run()

            self.assertEqual(expected, restarted.hardware_lockout_reason)
            restarted_motion.start.assert_not_called()

    def test_gait_ack_timeout_during_unconfirmed_motion_is_persistent_lockout(self):
        with tempfile.TemporaryDirectory() as directory:
            lockout_path = Path(directory) / "hardware-lockout"
            source_serial = types.SimpleNamespace()
            motion = Mock()
            motion.serial = source_serial
            motion.is_motion_state_unconfirmed.return_value = True
            supervisor = RUNTIME.HardwareSupervisor(
                motion, self.ack_tracker, lockout_path
            )

            with patch.object(RUNTIME, "publish_robot_status"):
                supervisor.report_failure(
                    "보행 프레임 전송 실패: ACK_TIMEOUT", source_serial
                )

            self.assertIn(
                "motion state unconfirmed", supervisor.hardware_lockout_reason
            )
            self.assertTrue(lockout_path.is_file())

    def test_idle_hold_and_similar_status_lines_do_not_latch(self):
        fault_callback = Mock()
        receiver = RUNTIME.ArduinoSensorReceiver(
            types.SimpleNamespace(), self.ack_tracker, 4, fault_callback
        )
        receiver.running = True
        self.ack_tracker.feed_line.return_value = False

        for line in (
            "STATUS:SERIAL_TIMEOUT:IDLE_HOLD",
            "STATUS:SERIAL_TIMEOUT:MOTION_HOLD_LATCHED_EXTRA",
            "STATUS:SERIAL_TIMEOUT:MOTION_HOLD_LATCHE",
        ):
            with self.subTest(line=line):
                self.assertFalse(receiver._handle_line(line))

        self.assertTrue(receiver.running)
        fault_callback.assert_not_called()

    def test_non_bus_imu_failure_remains_telemetry_not_disconnect(self):
        fault_callback = Mock()
        receiver = RUNTIME.ArduinoSensorReceiver(
            types.SimpleNamespace(), self.ack_tracker, 4, fault_callback
        )
        self.ack_tracker.feed_line.return_value = False
        payload = {
            "seq": 43,
            "millis": 1010,
            "roll": 1.25,
            "pitch": -2.5,
            "valid": False,
            "busFault": False,
        }

        accepted = receiver._handle_line("IMU:" + json.dumps(payload))

        self.assertTrue(accepted)
        self.attitude_update.assert_called_once_with(payload)
        fault_callback.assert_not_called()

    def test_well_formed_stale_duplicate_is_not_reported_as_protocol_error(self):
        self.ack_tracker.feed_line.return_value = False
        self.attitude_update.return_value = False
        payload = {
            "seq": 43,
            "millis": 1010,
            "roll": 1.25,
            "pitch": -2.5,
            "valid": False,
            "busFault": False,
        }

        with patch.object(
                RUNTIME.attitude_state, "accepts_invalid_duplicate",
                return_value=True) as duplicate, \
                patch("builtins.print") as output:
            accepted = self.receiver._handle_line("IMU:" + json.dumps(payload))

        self.assertTrue(accepted)
        duplicate.assert_called_once_with(payload)
        self.assertFalse(any(
            "형식/순서 오류" in str(call) for call in output.call_args_list
        ))

    def test_ack_is_dispatched_before_payload_routing(self):
        self.ack_tracker.feed_line.return_value = True

        accepted = self.receiver._handle_line('IMU:{"seq":1}')

        self.ack_tracker.feed_line.assert_called_once_with(
            'IMU:{"seq":1}', 4
        )
        self.attitude_update.assert_not_called()
        self.assertTrue(accepted)

    def test_unrecognized_bytes_do_not_keep_dead_connection_alive(self):
        fault_callback = Mock()
        serial = types.SimpleNamespace(
            # No empty read is needed: continuous invalid traffic must still
            # trip the validated-record watchdog.
            read_until=Mock(side_effect=[b"garbage\n"]),
            port="/dev/test",
            baudrate=115200,
            is_open=True,
            in_waiting=0,
        )
        receiver = RUNTIME.ArduinoSensorReceiver(
            serial, self.ack_tracker, 4, fault_callback
        )
        receiver.last_receive_at = 100.0
        receiver.running = True
        self.ack_tracker.feed_line.return_value = False

        with patch.object(RUNTIME.time, "monotonic", return_value=106.0):
            receiver._run()

        fault_callback.assert_called_once_with(
            "5초 동안 Arduino 데이터와 ACK를 수신하지 못함"
        )
        self.assertEqual(1, serial.read_until.call_count)

    def test_valid_sensor_record_counts_as_receiver_liveness(self):
        self.ack_tracker.feed_line.return_value = False
        with patch.object(RUNTIME, "normalize_sensor_payload", return_value={}), \
                patch.object(RUNTIME, "publish_sensor_data"):
            accepted = self.receiver._handle_line('SENSOR:{"millis":1}')

        self.assertTrue(accepted)

    def test_latched_i2c_fault_in_slow_sensor_forces_reconnect(self):
        fault_callback = Mock()
        receiver = RUNTIME.ArduinoSensorReceiver(
            types.SimpleNamespace(), self.ack_tracker, 4, fault_callback
        )
        receiver.running = True
        self.ack_tracker.feed_line.return_value = False

        with patch.object(RUNTIME, "publish_sensor_data") as publish:
            accepted = receiver._handle_line(
                'SENSOR:{"posture":{"busFault":true}}'
            )

        self.assertFalse(accepted)
        self.assertFalse(receiver.running)
        publish.assert_not_called()
        fault_callback.assert_called_once_with("Arduino I2C timeout latch 감지")


class SensorPostureDiagnosticTest(unittest.TestCase):
    def setUp(self):
        motion_patcher = patch.object(RUNTIME, "robot_motion", Mock())
        motion_patcher.start()
        self.addCleanup(motion_patcher.stop)
        RUNTIME.robot_motion.position_snapshot.return_value = {
            "posX": 0.0, "posY": 0.0, "heading": 0.0, "speed": 0.0,
        }

    def test_preserves_arduino_state_and_merges_actual_pi_compensation(self):
        diagnostic = types.SimpleNamespace(
            enabled=True,
            state="DEGRADED",
            scale=0.5,
            roll_deg=1.25,
            pitch_deg=-2.0,
        )
        with patch.object(
                RUNTIME.posture_diagnostics, "snapshot", return_value=diagnostic):
            result = RUNTIME.normalize_sensor_payload({
                "posture": {"state": "ACTIVE", "roll": 4.0, "pitch": -3.0}
            })

        self.assertEqual("ACTIVE", result["posture"]["state"])
        self.assertEqual(4.0, result["posture"]["roll"])
        self.assertTrue(result["posture"]["compensationEnabled"])
        self.assertEqual("DEGRADED", result["posture"]["compensationState"])
        self.assertEqual(0.5, result["posture"]["compensationScale"])
        self.assertEqual(1.25, result["posture"]["appliedRoll"])
        self.assertEqual(-2.0, result["posture"]["appliedPitch"])

    def test_invalid_diagnostic_fails_closed_without_losing_sensor_payload(self):
        diagnostic = types.SimpleNamespace(
            enabled=True,
            state="ACTIVE",
            scale=float("nan"),
            roll_deg=99.0,
            pitch_deg=0.0,
        )
        with patch.object(
                RUNTIME.posture_diagnostics, "snapshot", return_value=diagnostic):
            result = RUNTIME.normalize_sensor_payload({
                "posture": {"state": "CALIBRATING"}
            })

        self.assertEqual("CALIBRATING", result["posture"]["state"])
        self.assertTrue(result["posture"]["compensationEnabled"])
        self.assertEqual("INVALID", result["posture"]["compensationState"])
        self.assertEqual(0.0, result["posture"]["compensationScale"])
        self.assertEqual(0.0, result["posture"]["appliedRoll"])
        self.assertEqual(0.0, result["posture"]["appliedPitch"])

class ArduinoImuFirmwareContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.source = (
            Path(__file__).resolve().parents[1] / "Arduino" / "main" / "main.ino"
        ).read_text(encoding="utf-8")

    def test_checked_100hz_mpu_read_and_wire_timeout_are_present(self):
        self.assertRegex(self.source, r"#define\s+IMU_SAMPLE_INTERVAL_US\s+10000UL")
        self.assertIn("Wire.setWireTimeout(", self.source)
        self.assertIn("I2Cdev::readTimeout", self.source)
        self.assertIn("I2Cdev::readBytes(", self.source)
        self.assertNotIn("accelgyro.getMotion6(", self.source)

    def test_control_transmit_is_serviced_before_imu_and_slow_sensors(self):
        loop = self.source[self.source.index("void loop()") :]
        control_tx = loop.index("serviceSerialTransmit();")
        imu = loop.index("serviceImu();")
        sensors = loop.index("serviceSensors();")
        self.assertLess(control_tx, imu)
        self.assertLess(imu, sensors)

    def test_imu_and_slow_sensor_transmit_buffers_are_separate(self):
        self.assertIn("char imuTx[", self.source)
        self.assertIn("char sensorTx[", self.source)
        self.assertRegex(self.source, r"#define\s+IMU_TX_INTERVAL_US\s+40000UL")

    def test_i2c_timeout_latches_only_when_runtime_pca_probe_fails(self):
        imu_read = self.source[
            self.source.index("bool readMpuMotion14"):
            self.source.index("void updateImuEstimate")
        ]
        self.assertIn("if (!servoOutputsArmed && !handshakeComplete)", imu_read)
        self.assertIn("preArmImuTimeout = true;", imu_read)
        self.assertIn("runtimeImuTimeoutPending = true;", imu_read)
        recovery = self.source[
            self.source.index("bool recoverSharedBusAfterRuntimeImuTimeout"):
            self.source.index("bool preArmPcaControllersReachableReadOnly")
        ]
        self.assertIn("probeI2cRegisterReadOnly(0x40, 0x00)", recovery)
        self.assertIn("probeI2cRegisterReadOnly(0x41, 0x00)", recovery)
        self.assertIn("i2cBusTimedOut = true;", recovery)
        self.assertNotIn("i2cBusTimedOut = timedOut;", self.source)
        self.assertIn('queueControl("NACK:HELLO:I2C_TIMEOUT")', self.source)
        self.assertIn('reason = "I2C_TIMEOUT"', self.source)

    def test_i2c_timeout_immediately_invalidates_high_rate_imu_record(self):
        prepare = self.source[
            self.source.index("void prepareImuFrame"):
            self.source.index("void prepareSensorFrame")
        ]
        self.assertRegex(
            prepare,
            r'doc\["valid"\]\s*=\s*!i2cBusTimedOut\s*&&',
        )
        self.assertIn('const bool busFault = i2cBusTimedOut;', prepare)
        self.assertIn('doc["busFault"] = busFault;', prepare)
        self.assertIn('doc["busFaultSource"] = i2cFaultSourceName();', prepare)
        self.assertIn("imu.sequence != imu.lastTxSequence", prepare)
        self.assertIn("if (!stateChanged) return;", prepare)

        sensor = self.source[
            self.source.index("void prepareSensorFrame"):
            self.source.index("void serviceDht")
        ]
        self.assertIn('posture["busFault"] = i2cBusTimedOut;', sensor)

    def test_bias_requires_consecutive_stationary_samples(self):
        self.assertIn(
            "imu.biasSumX = imu.biasSumY = imu.biasSumZ = 0.0f;",
            self.source,
        )
        self.assertRegex(self.source, r"imu\.calibrationCount\s*=\s*0;")

    def test_dht_is_cached_and_only_read_in_ack_or_fail_safe_window(self):
        prepare_start = self.source.index("void prepareSensorFrame")
        prepare_end = self.source.index("void serviceDht", prepare_start)
        prepare = self.source[prepare_start:prepare_end]
        self.assertNotIn("dht.read", prepare)
        service_start = prepare_end
        service_end = self.source.index("void startUltrasonicMeasurement", service_start)
        service = self.source[service_start:service_end]
        self.assertIn("dhtAfterAcceptedFrame", service)
        self.assertIn("const bool ackWindow", service)
        self.assertIn("const bool holdWindow", service)
        self.assertIn("DHT_QUIET_WINDOW_MS", service)
        self.assertIn("DHT_ACK_WINDOW_MAX_MS", service)
        self.assertRegex(
            self.source,
            r"dhtAfterAcceptedFrame\s*=\s*accepted\s*&&\s*"
            r"!replayedAcceptedFrame\s*&&\s*responseQueued",
        )
        self.assertIn(
            "if (Serial.available() > 0) dhtAfterAcceptedFrame = false;",
            self.source,
        )

    def test_frame_response_has_dedicated_priority_buffer(self):
        self.assertIn("char frameTx[CONTROL_TX_SIZE]", self.source)
        transmit = self.source[
            self.source.index("void serviceSerialTransmit"):
            self.source.index("void prepareImuFrame")
        ]
        self.assertLess(transmit.index("if (frameTxBusy())"),
                        transmit.index("if (imuTxLength > 0)"))

    def test_rx_backpressure_prevents_frame_ack_queue_overflow(self):
        receive = self.source[
            self.source.index("void serviceSerialReceive"):
            self.source.index("void setup()")
        ]
        self.assertIn("controlTxCount < CONTROL_TX_DEPTH", receive)
        self.assertIn("&& !frameTxBusy()", receive)
        self.assertIn("const bool responseQueued = queueFrameResult", self.source)

    def test_firmware_timers_are_unsigned_subtraction_for_wraparound(self):
        self.assertRegex(
            self.source,
            r'const uint32_t elapsed\s*=\s*\(uint32_t\)\(nowUs - imu\.lastAttemptAtUs\)',
        )
        self.assertIn("(uint32_t)(now - lastCommandAt) > SERIAL_TIMEOUT_MS", self.source)
        self.assertIn("nowMs - lastDhtAt < SENSOR_INTERVAL_MS", self.source)

    def test_only_an_applied_frame_feeds_motion_watchdog(self):
        command = self.source[
            self.source.index("bool processCommand"):
            self.source.index("void processLine")
        ]
        self.assertEqual(1, command.count("lastCommandAt = millis();"))
        self.assertLess(
            command.index("if (!setAllServos"),
            command.index("lastCommandAt = millis();"),
        )

    def test_sensor_age_is_backend_bounded(self):
        self.assertIn("return 300000UL", self.source)
        self.assertIn("ageMs > 300000UL ? 300000UL", self.source)


if __name__ == "__main__":
    unittest.main()
