import cv2
import hmac
import json
import os
import math
import re
import ssl
import time
import threading
from pathlib import Path
import paho.mqtt.client as mqtt
from flask import Flask, Response, abort, request
from picamera2 import Picamera2


def load_local_env():
    env_path = Path(os.getenv("ARES_ENV_FILE", "/etc/ares/ares.env"))
    if not env_path.exists():
        return

    for raw_line in env_path.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue

        key, value = line.split("=", 1)
        os.environ.setdefault(key.strip(), value.strip().strip("\"'"))


load_local_env()

from gait import FrameAckTracker, TripodGait, connect_serial
from protocol import (build_sensor_payload, extract_command_envelope,
                      should_attempt_person_alert)

app = Flask(__name__)

VIDEO_ACCESS_KEY = os.getenv("ARES_VIDEO_ACCESS_KEY", "")
if len(VIDEO_ACCESS_KEY) < 32:
    raise RuntimeError("ARES_VIDEO_ACCESS_KEY는 32자 이상의 임의 값이어야 합니다.")

# 하드웨어를 초기화하기 전에 필수 런타임 설정을 먼저 검증한다.
MQTT_BROKER = os.getenv("ARES_MQTT_BROKER", "localhost")
MQTT_PORT = int(os.getenv("ARES_MQTT_PORT", "8883"))
MQTT_USERNAME = os.getenv("ARES_MQTT_USERNAME", "")
MQTT_PASSWORD = os.getenv("ARES_MQTT_PASSWORD", "")
MQTT_TLS = os.getenv("ARES_MQTT_TLS", "true").lower() not in ("0", "false", "no")
MQTT_CA_CERT = os.getenv("ARES_MQTT_CA_CERT", "")
if not MQTT_USERNAME or not MQTT_PASSWORD:
    raise RuntimeError("ARES_MQTT_USERNAME과 ARES_MQTT_PASSWORD를 설정해야 합니다.")
if MQTT_TLS and (not MQTT_CA_CERT or not Path(MQTT_CA_CERT).is_file()):
    raise RuntimeError("TLS MQTT 사용 시 ARES_MQTT_CA_CERT에 CA 인증서 경로를 설정해야 합니다.")

ROBOT_ID = os.getenv("ARES_ROBOT_ID", "robot-01")
if re.fullmatch(r"[A-Za-z0-9_-]{1,64}", ROBOT_ID) is None:
    raise RuntimeError("ARES_ROBOT_ID는 영문, 숫자, _, -만 사용해 1~64자로 설정해야 합니다.")
ENABLE_GAIT = os.getenv("ARES_ENABLE_GAIT", "false").lower() not in ("0", "false", "no")
COMMAND_TIMEOUT_SEC = max(0.5, float(os.getenv("ARES_COMMAND_TIMEOUT_SEC", "1.5")))
COMMAND_CLOCK_SKEW_MS = max(1_000, int(os.getenv("ARES_COMMAND_CLOCK_SKEW_MS", "30000")))
PERSON_ALERT_COOLDOWN_SEC = max(5.0, float(os.getenv("ARES_PERSON_ALERT_COOLDOWN_SEC", "60")))
PERSON_ALERT_RETRY_SEC = 5.0
NOMINAL_SPEED_MPS = max(0.0, float(os.getenv("ARES_NOMINAL_SPEED_MPS", "0.08")))
NOMINAL_TURN_RATE_DPS = max(0.0, float(os.getenv("ARES_NOMINAL_TURN_RATE_DPS", "20")))

ENABLE_YOLO = os.getenv("ARES_ENABLE_YOLO", "false").lower() in ("1", "true", "yes")
model = None
if ENABLE_YOLO:
    try:
        from ultralytics import YOLO
        model_path = Path(os.getenv("ARES_YOLO_MODEL", "yolov8n.pt"))
        if not model_path.is_absolute():
            model_path = Path(__file__).with_name(model_path.name)
        if not model_path.is_file():
            raise FileNotFoundError(f"YOLO 모델 파일이 없습니다: {model_path}")
        model = YOLO(str(model_path))
    except Exception as exc:
        print(f"[Video] YOLO 모델 로드 실패, 원본 영상만 송출: {exc}")

# MQTT
MQTT_TOPIC_SENSORS = f"hexapod/{ROBOT_ID}/sensors"
MQTT_TOPIC_COMMANDS = f"hexapod/{ROBOT_ID}/command"
MQTT_TOPIC_STATUS = f"hexapod/{ROBOT_ID}/status"
MQTT_TOPIC_ALERT = f"hexapod/{ROBOT_ID}/alert"
MQTT_TOPIC_COMMAND_RESULTS = f"hexapod/{ROBOT_ID}/command-result"
mqtt_client = mqtt.Client()
if MQTT_USERNAME:
    mqtt_client.username_pw_set(MQTT_USERNAME, MQTT_PASSWORD)
if MQTT_TLS:
    mqtt_client.tls_set(ca_certs=MQTT_CA_CERT, tls_version=ssl.PROTOCOL_TLS_CLIENT)
mqtt_connected = threading.Event()
last_command_issued_at = 0

if MQTT_BROKER in {"localhost", "127.0.0.1"}:
    print(
        "[MQTT] 경고: 브로커가 localhost로 설정됨. "
        "Spring 백엔드와 Mosquitto가 다른 PC에 있다면 "
        "ARES_MQTT_BROKER=<백엔드_PC_IP>로 실행해야 합니다."
    )


class RobotMotionController:
    def __init__(self, ack_tracker, enabled=True, command_timeout_sec=1.5,
                 nominal_speed_mps=0.08, nominal_turn_rate_dps=20.0):
        self.ack_tracker = ack_tracker
        self.enabled = enabled
        self.serial = None
        self.gait = None
        self.command = "STOP"
        self.command_version = 0
        self.command_received_at = time.monotonic()
        self.command_timeout_sec = command_timeout_sec
        self.condition = threading.Condition()
        self.running = False
        self.worker_started = False
        self.nominal_speed_mps = nominal_speed_mps
        self.nominal_turn_rate_dps = nominal_turn_rate_dps
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.heading = 0.0
        self.position_updated_at = time.monotonic()
        self.connection_lock = threading.RLock()
        self.worker_generation = 0
        self.ack_generation = None
        self.fault_callback = None
        self.result_callback = None
        self.command_contexts = []
        self.command_context_version = None
        self.applied_command = None

    def set_fault_callback(self, callback):
        self.fault_callback = callback

    def set_result_callback(self, callback):
        self.result_callback = callback

    def is_hardware_ready(self):
        with self.connection_lock:
            return self.serial is not None and bool(getattr(self.serial, "is_open", True))

    def _update_position_locked(self):
        now = time.monotonic()
        elapsed = min(1.0, max(0.0, now - self.position_updated_at))
        self.position_updated_at = now
        if self.command in {"TURN_LEFT", "TURN_RIGHT"}:
            direction = 1.0 if self.command == "TURN_LEFT" else -1.0
            self.heading = (self.heading + direction * self.nominal_turn_rate_dps * elapsed) % 360.0
        elif self.command in {"WALK", "BACKWARD"}:
            direction = 1.0 if self.command == "WALK" else -1.0
            distance = direction * self.nominal_speed_mps * elapsed
            radians = math.radians(self.heading)
            self.pos_x += math.cos(radians) * distance
            self.pos_y += math.sin(radians) * distance

    def position_snapshot(self):
        with self.condition:
            self._update_position_locked()
            moving = self.command in {"WALK", "BACKWARD"}
            return {
                "posX": round(self.pos_x, 3),
                "posY": round(self.pos_y, 3),
                "heading": round(self.heading, 1),
                "speed": self.nominal_speed_mps if moving else 0.0,
            }

    def start(self):
        with self.connection_lock:
            if self.is_hardware_ready():
                return True
            connected_serial = None
            ack_generation = None
            try:
                connected_serial = connect_serial()
                ack_generation = self.ack_tracker.enable()
                connected_gait = (
                    TripodGait(
                        connected_serial,
                        self.ack_tracker.waiter(ack_generation),
                    )
                    if self.enabled else None
                )
            except Exception as exc:
                if ack_generation is not None:
                    self.ack_tracker.disable(ack_generation)
                if connected_serial is not None:
                    try:
                        connected_serial.close()
                    except Exception as close_exc:
                        print(f"[Robot] 실패한 연결의 시리얼 정리 실패: {close_exc}")
                print(f"[Robot] 아두이노 시리얼 연결 실패: {exc}")
                return False

            self.serial = connected_serial
            self.gait = connected_gait
            self.ack_generation = ack_generation
            self.command = "STOP"
            self.applied_command = "STOP"
            self.command_contexts = []
            self.command_context_version = None
            self.command_received_at = time.monotonic()
            if not self.enabled:
                print("[Robot] 서기 전용 모드: Arduino standDefault 유지, 보행 명령 비활성화")
            return True

    def disconnect_hardware(self, reason):
        with self.connection_lock:
            serial_to_close = self.serial
            ack_generation = self.ack_generation
            self.serial = None
            self.gait = None
            self.ack_generation = None
            self.running = False
            self.worker_started = False
            self.worker_generation += 1
            self.ack_tracker.disable(ack_generation)
            with self.condition:
                self.command = "STOP"
                self.command_contexts = []
                self.command_context_version = None
                self.command_version += 1
                self.condition.notify_all()
        if serial_to_close is not None:
            try:
                serial_to_close.close()
            except Exception as close_exc:
                print(f"[Robot] 시리얼 연결 종료 실패: {close_exc}")
        print(f"[Robot] 아두이노 연결 해제: {reason}")

    def start_worker(self):
        if not self.enabled or self.gait is None or self.worker_started:
            return
        self.running = True
        self.worker_started = True
        self.worker_generation += 1
        generation = self.worker_generation
        threading.Thread(target=self._run, args=(generation,), daemon=True).start()
        print("[Robot] 보행 제어 worker 시작")

    def set_command(self, command, command_context=None):
        if not self.enabled:
            print(f"[Robot] 서기 전용 모드에서 명령 무시: {command}")
            return False
        if not self.is_hardware_ready() or self.gait is None:
            print(f"[Robot] 아두이노 연결이 없어 명령 무시: {command}")
            return False

        normalized = normalize_command(command)
        if normalized is None:
            print(f"[Robot] 알 수 없는 명령 무시: {command}")
            return False

        superseded_contexts = []
        with self.condition:
            self._update_position_locked()
            self.command_received_at = time.monotonic()
            if self.command == normalized:
                if self.applied_command != normalized and command_context is not None:
                    known_ids = {item.get("commandId") for item in self.command_contexts}
                    if command_context.get("commandId") not in known_ids:
                        self.command_contexts.append(command_context)
                return True
            superseded_contexts = list(self.command_contexts)
            self.command = normalized
            self.applied_command = None
            self.command_version += 1
            self.command_contexts = [command_context] if command_context is not None else []
            self.command_context_version = self.command_version
            self.condition.notify_all()
        if self.result_callback is not None:
            for superseded in superseded_contexts:
                self.result_callback(superseded, "FAILED", "SUPERSEDED")
        print(f"[Robot] 명령 설정: {normalized}")
        return True

    def _command_changed(self, version):
        timed_out_contexts = []
        with self.condition:
            if self.command_version != version:
                return True
            if self.command != "STOP" \
                    and time.monotonic() - self.command_received_at > self.command_timeout_sec:
                print(
                    f"[Robot] 명령 heartbeat {self.command_timeout_sec:.1f}초 초과: STOP 전환"
                )
                self._update_position_locked()
                self.command = "STOP"
                self.applied_command = None
                timed_out_contexts = list(self.command_contexts)
                self.command_version += 1
                self.command_contexts = []
                self.command_context_version = None
                self.condition.notify_all()
            else:
                return False
        if self.result_callback is not None:
            for context in timed_out_contexts:
                self.result_callback(context, "FAILED", "COMMAND_TIMEOUT")
        return True

    def is_command_applied(self, command):
        with self.condition:
            return self.applied_command == command

    def _run(self, generation):
        last_stopped = False
        while self.running and generation == self.worker_generation:
            with self.condition:
                command = self.command
                version = self.command_version
                if command == "STOP" and last_stopped:
                    self.condition.wait()
                    continue

            try:
                cancelled = lambda: self._command_changed(version)
                completed = False
                if command == "STOP":
                    completed = self.gait.stand(cancelled)
                    last_stopped = completed
                elif command == "WALK":
                    completed = self.gait.step(direction=1.0, stop_requested=cancelled)
                    last_stopped = False
                elif command == "BACKWARD":
                    completed = self.gait.step(direction=-1.0, stop_requested=cancelled)
                    last_stopped = False
                elif command == "TURN_LEFT":
                    completed = self.gait.turn(clockwise=False, stop_requested=cancelled)
                    last_stopped = False
                elif command == "TURN_RIGHT":
                    completed = self.gait.turn(clockwise=True, stop_requested=cancelled)
                    last_stopped = False
                if completed:
                    with self.condition:
                        if self.command_version != version:
                            continue
                        self.applied_command = command
                        completed_contexts = list(self.command_contexts) \
                            if self.command_context_version == version else []
                        self.command_contexts = []
                    if self.result_callback is not None:
                        for context in completed_contexts:
                            self.result_callback(context, "APPLIED")
            except Exception as exc:
                print(f"[Robot] 명령 실행 실패: {exc}")
                with self.connection_lock:
                    if generation != self.worker_generation:
                        return
                callback = self.fault_callback
                with self.condition:
                    failed_contexts = list(self.command_contexts) \
                        if self.command_context_version == version else []
                    if self.command_context_version == version:
                        self.command_contexts = []
                if self.result_callback is not None:
                    for context in failed_contexts:
                        self.result_callback(context, "FAILED", str(exc))
                if callback is not None:
                    callback(f"보행 프레임 전송 실패: {exc}")
                else:
                    self.disconnect_hardware(exc)
                return


def normalize_command(command):
    if command is None:
        return None

    value = str(command).strip().upper()
    aliases = {
        "FORWARD": "WALK",
        "W": "WALK",
        "BACK": "BACKWARD",
        "REVERSE": "BACKWARD",
        "S": "BACKWARD",
        "LEFT": "TURN_LEFT",
        "A": "TURN_LEFT",
        "RIGHT": "TURN_RIGHT",
        "D": "TURN_RIGHT",
        "IDLE": "STOP",
        "EMERGENCY_STOP": "STOP",
    }
    value = aliases.get(value, value)
    return value if value in {"WALK", "BACKWARD", "TURN_LEFT", "TURN_RIGHT", "STOP"} else None


frame_ack_tracker = FrameAckTracker()
robot_motion = RobotMotionController(
    frame_ack_tracker,
    enabled=ENABLE_GAIT,
    command_timeout_sec=COMMAND_TIMEOUT_SEC,
    nominal_speed_mps=NOMINAL_SPEED_MPS,
    nominal_turn_rate_dps=NOMINAL_TURN_RATE_DPS,
)


class ArduinoSensorReceiver:
    def __init__(self, ser, ack_tracker, connection_generation,
                 fault_callback=None):
        self.serial = ser
        self.ack_tracker = ack_tracker
        self.connection_generation = connection_generation
        self.fault_callback = fault_callback
        self.running = False
        self.last_receive_at = time.monotonic()
        self.pending_sensor_payload = ""
        self.pending_sensor_active = False

    def start(self):
        if self.serial is None:
            print("[Sensor] 아두이노 시리얼 연결이 없어 센서 수신을 시작하지 않음")
            return

        self.running = True
        threading.Thread(target=self._run, daemon=True).start()
        print(
            f"[Sensor] 아두이노 센서 수신 worker 시작 | "
            f"port={self.serial.port} baud={self.serial.baudrate}"
        )

    def _run(self):
        while self.running:
            try:
                raw = self.serial.read_until(b"\n")
            except Exception as exc:
                print(f"[Sensor] 시리얼 읽기 실패: {exc}")
                if self.fault_callback is not None:
                    self.fault_callback(f"시리얼 읽기 실패: {exc}")
                return

            if not raw:
                now = time.monotonic()
                if now - self.last_receive_at >= 5:
                    print(
                        f"[Sensor] 5초 동안 수신 데이터 없음 | "
                        f"port={self.serial.port} "
                        f"open={self.serial.is_open} "
                        f"waiting={self.serial.in_waiting}",
                        flush=True,
                    )
                    if self.fault_callback is not None:
                        self.fault_callback("5초 동안 Arduino 데이터와 ACK를 수신하지 못함")
                    return
                continue

            self.last_receive_at = time.monotonic()
            line = raw.decode("ascii", errors="replace").strip()
            if not line:
                continue

            if self.ack_tracker.feed_line(line, self.connection_generation):
                continue
            print(f"[Serial RX] {line}", flush=True)

            sensor_marker = line.find("SENSOR:")
            if sensor_marker >= 0:
                self.pending_sensor_payload = line[sensor_marker + len("SENSOR:"):]
                self.pending_sensor_active = True
            elif self.pending_sensor_active:
                self.pending_sensor_payload += line
            else:
                continue

            payload = extract_first_json_object(self.pending_sensor_payload)
            if payload is None:
                print(
                    "[Sensor] SENSOR payload 대기 중: "
                    f"{self.pending_sensor_payload!r}"
                )
                if len(self.pending_sensor_payload) > 512:
                    print("[Sensor] SENSOR payload 버퍼 초과, 폐기")
                    self.pending_sensor_payload = ""
                    self.pending_sensor_active = False
                continue

            self.pending_sensor_payload = ""
            self.pending_sensor_active = False
            self._publish_sensor_line(payload)

    def _publish_sensor_line(self, payload):
        try:
            data = json.loads(payload)
        except json.JSONDecodeError as exc:
            print(f"[Sensor] JSON 파싱 실패: {exc} payload={payload!r}")
            return

        try:
            sensor_data = normalize_sensor_payload(data)
        except (TypeError, ValueError) as exc:
            print(f"[Sensor] 센서 payload 형식 오류, 폐기: {exc} payload={payload!r}")
            return
        publish_sensor_data(sensor_data)


def extract_first_json_object(text):
    start = text.find("{")
    if start < 0:
        return None

    depth = 0
    in_string = False
    escape = False

    for index in range(start, len(text)):
        char = text[index]

        if escape:
            escape = False
            continue

        if char == "\\" and in_string:
            escape = True
            continue

        if char == '"':
            in_string = not in_string
            continue

        if in_string:
            continue

        if char == "{":
            depth += 1
        elif char == "}":
            depth -= 1
            if depth == 0:
                return text[start:index + 1]

    return None


class HardwareSupervisor:
    RETRY_INTERVAL_SEC = 5.0

    def __init__(self, motion_controller, ack_tracker):
        self.motion_controller = motion_controller
        self.ack_tracker = ack_tracker
        self.running = False
        self.wake_event = threading.Event()
        self.receiver = None
        self.motion_controller.set_fault_callback(self.report_failure)

    def start(self):
        if self.running:
            return
        self.running = True
        threading.Thread(target=self._run, daemon=True).start()
        print("[Robot] Arduino 연결 감시 worker 시작")

    def report_failure(self, reason, source_serial=None):
        if source_serial is not None and source_serial is not self.motion_controller.serial:
            print(f"[Robot] 이미 교체된 시리얼 연결의 오류 무시: {reason}")
            return
        self.motion_controller.disconnect_hardware(reason)
        publish_robot_status("ERROR", reason)
        self.wake_event.set()

    def _run(self):
        while self.running:
            try:
                if not self.motion_controller.is_hardware_ready():
                    if self.motion_controller.start():
                        connected_serial = self.motion_controller.serial
                        self.receiver = ArduinoSensorReceiver(
                            connected_serial,
                            self.ack_tracker,
                            self.motion_controller.ack_generation,
                            lambda reason, source=connected_serial:
                                self.report_failure(reason, source),
                        )
                        self.receiver.start()
                        self.motion_controller.start_worker()
                        publish_robot_status("ONLINE")
                    else:
                        publish_robot_status("ERROR", "Arduino 연결 실패")
            except Exception as exc:
                reason = f"Arduino 연결 감시 오류: {exc}"
                self.motion_controller.disconnect_hardware(reason)
                publish_robot_status("ERROR", reason)

            self.wake_event.wait(self.RETRY_INTERVAL_SEC)
            self.wake_event.clear()


hardware_supervisor = HardwareSupervisor(robot_motion, frame_ack_tracker)


def normalize_sensor_payload(data):
    position = robot_motion.position_snapshot()
    return build_sensor_payload(
        data,
        ROBOT_ID,
        int(time.time() * 1000),
        position,
    )


def publish_sensor_data(sensor_data):
    if not mqtt_connected.is_set():
        print(
            f"[MQTT] 센서 발행 실패: 브로커 {MQTT_BROKER}:{MQTT_PORT}에 연결되지 않음"
        )
        return False

    result = mqtt_client.publish(
        MQTT_TOPIC_SENSORS,
        json.dumps(sensor_data, separators=(",", ":")),
        qos=1,
    )
    if result.rc != mqtt.MQTT_ERR_SUCCESS:
        print(f"[MQTT] 센서 발행 실패: rc={result.rc}, topic={MQTT_TOPIC_SENSORS}")
        return False

    print(f"[MQTT] Sensor sent: topic={MQTT_TOPIC_SENSORS} data={sensor_data}")
    return True


def publish_person_alert(detection_confidence):
    if not mqtt_connected.is_set():
        print("[MQTT] 사람 탐지 alert 발행 보류: 브로커 연결 안 됨")
        return False

    position = robot_motion.position_snapshot()
    payload = {
        "robotId": ROBOT_ID,
        "timestamp": int(time.time() * 1000),
        "detectionConfidence": round(float(detection_confidence), 4),
        "posX": position["posX"],
        "posY": position["posY"],
        "heading": position["heading"],
    }
    result = mqtt_client.publish(
        MQTT_TOPIC_ALERT,
        json.dumps(payload, separators=(",", ":")),
        qos=1,
    )
    if result.rc != mqtt.MQTT_ERR_SUCCESS:
        print(f"[MQTT] 사람 탐지 alert 발행 실패: rc={result.rc}")
        return False

    print(f"[MQTT] 사람 탐지 alert 발행: {payload}")
    return True


def publish_robot_status(status, reason=None):
    if not mqtt_connected.is_set():
        return False
    payload = {
        "status": status,
        "hardwareReady": robot_motion.is_hardware_ready(),
        "reportedAt": int(time.time() * 1000),
    }
    if reason:
        payload["reason"] = str(reason)[:200]
    result = mqtt_client.publish(
        MQTT_TOPIC_STATUS,
        json.dumps(payload, separators=(",", ":")),
        qos=1,
        retain=True,
    )
    return result.rc == mqtt.MQTT_ERR_SUCCESS


def publish_command_result(context, status, reason=None):
    if not mqtt_connected.is_set() or not context:
        return False
    payload = {
        "robotId": ROBOT_ID,
        "commandId": context["commandId"],
        "issuedAt": context["issuedAt"],
        "gait": context["gait"],
        "status": status,
        "reportedAt": int(time.time() * 1000),
    }
    if reason:
        payload["reason"] = str(reason)[:200]
    result = mqtt_client.publish(
        MQTT_TOPIC_COMMAND_RESULTS,
        json.dumps(payload, separators=(",", ":")),
        qos=1,
    )
    return result.rc == mqtt.MQTT_ERR_SUCCESS


robot_motion.set_result_callback(publish_command_result)


def on_connect(client, userdata, flags, rc):
    if rc == 0:
        mqtt_connected.set()
        print(f"[MQTT] 브로커 연결 성공: {MQTT_BROKER}:{MQTT_PORT}")
        client.subscribe(MQTT_TOPIC_COMMANDS, qos=1)
        if robot_motion.is_hardware_ready():
            publish_robot_status("ONLINE")
        else:
            publish_robot_status("ERROR", "Arduino 연결 대기 중")
        print(f"[MQTT] Command subscribe: {MQTT_TOPIC_COMMANDS}")
    else:
        mqtt_connected.clear()
        robot_motion.set_command("STOP")
        print(f"[MQTT] 브로커 연결 실패: rc={rc}, broker={MQTT_BROKER}:{MQTT_PORT}")


def on_disconnect(client, userdata, rc):
    mqtt_connected.clear()
    robot_motion.set_command("STOP")
    print(f"[MQTT] 브로커 연결 끊김: rc={rc}")


def on_message(client, userdata, msg):
    global last_command_issued_at
    payload = msg.payload.decode("utf-8", errors="ignore")
    print(f"[MQTT] Received: topic={msg.topic} payload={payload}")

    if msg.topic == MQTT_TOPIC_COMMANDS:
        envelope = extract_command_envelope(payload)
        command = envelope["command"]
        issued_at = envelope["issuedAt"]
        command_id = envelope["commandId"]
        if issued_at is None:
            print("[MQTT] issuedAt이 없는 잘못된 명령 무시")
            return
        rejection_context = {
            "commandId": command_id,
            "issuedAt": issued_at,
            "gait": str(command).strip().upper() if command is not None else "INVALID",
        } if command_id else None
        if command is None:
            print("[MQTT] 보행 명령이 없는 메시지 거부")
            publish_command_result(rejection_context, "FAILED", "INVALID_COMMAND")
            return
        normalized_command = normalize_command(command)
        if normalized_command is None:
            print(f"[MQTT] 허용되지 않은 명령 거부: {command}")
            publish_command_result(rejection_context, "FAILED", "INVALID_COMMAND")
            return
        if rejection_context is not None:
            rejection_context["gait"] = normalized_command
        now_ms = int(time.time() * 1000)
        if issued_at < now_ms - COMMAND_CLOCK_SKEW_MS \
                or issued_at > now_ms + COMMAND_CLOCK_SKEW_MS:
            print(f"[MQTT] 허용 시각 범위를 벗어난 명령 무시: {issued_at}")
            publish_command_result(rejection_context, "FAILED", "CLOCK_SKEW")
            return
        if issued_at <= last_command_issued_at:
            print(f"[MQTT] 오래되거나 중복된 명령 무시: {issued_at}")
            publish_command_result(rejection_context, "FAILED", "STALE_COMMAND")
            return
        last_command_issued_at = issued_at
        context = {
            "commandId": envelope["commandId"] or f"legacy-{issued_at}",
            "issuedAt": issued_at,
            "gait": normalized_command,
        }
        accepted = robot_motion.set_command(normalized_command, context)
        publish_command_result(
            context,
            "RECEIVED" if accepted else "FAILED",
            None if accepted else "ARDUINO_NOT_READY",
        )
        if accepted and robot_motion.is_command_applied(normalized_command):
            publish_command_result(context, "APPLIED")

mqtt_client.will_set(
    MQTT_TOPIC_STATUS,
    payload='{"status":"OFFLINE"}',
    qos=1,
    retain=True,
)
mqtt_client.reconnect_delay_set(min_delay=1, max_delay=30)
mqtt_client.on_connect = on_connect
mqtt_client.on_disconnect = on_disconnect
mqtt_client.on_message = on_message


def start_mqtt_client():
    try:
        print(f"[MQTT] 브로커 연결 시도: {MQTT_BROKER}:{MQTT_PORT}")
        mqtt_client.connect_async(MQTT_BROKER, MQTT_PORT, 60)
        mqtt_client.loop_start()
    except Exception as exc:
        print(f"[MQTT] 브로커 연결 예외: {MQTT_BROKER}:{MQTT_PORT} - {exc}")


class VideoStream:
    def __init__(self):
        self.condition = threading.Condition()
        self.latest_frame = None
        self.frame_id = 0
        self.running = False
        self.yolo_enabled = model is not None
        self.person_present = False
        self.person_missing_frames = 0
        self.last_alert_attempt_at = float("-inf")
        self.last_alert_success_at = float("-inf")
        self.camera = None
        self.camera_ready = False

    def start(self):
        with self.condition:
            if self.running:
                return
            self.running = True
        threading.Thread(target=self._capture_loop, daemon=True).start()
        print("[Video] 카메라/YOLO worker 시작")

    def _open_camera(self):
        camera = Picamera2()
        config = camera.create_video_configuration(main={"size": (640, 480)})
        camera.configure(config)
        camera.start()
        self.camera = camera
        self.camera_ready = True
        print("[Video] 카메라 초기화 완료")

    def _close_camera(self):
        camera = self.camera
        self.camera = None
        self.camera_ready = False
        if camera is not None:
            try:
                camera.stop()
            except Exception as exc:
                print(f"[Video] 카메라 stop 실패: {exc}")
            try:
                camera.close()
            except Exception as exc:
                print(f"[Video] 카메라 close 실패: {exc}")

    def _capture_loop(self):
        while self.running:
            if self.camera is None:
                try:
                    self._open_camera()
                except Exception as exc:
                    self._close_camera()
                    print(f"[Video] 카메라 초기화 실패, 2초 후 재시도: {exc}")
                    time.sleep(2.0)
                    continue
            try:
                frame = self.camera.capture_array()
                frame = frame[:, :, :3]
                frame = frame[:, :, ::-1]
                annotated_frame = frame
                if self.yolo_enabled:
                    try:
                        results = model(
                            frame,
                            imgsz=320,
                            conf=0.5,
                            device='cpu',
                            verbose=False
                        )
                        result = results[0]
                        annotated_frame = result.plot()
                        person_confidences = [
                            confidence
                            for class_id, confidence in zip(
                                result.boxes.cls.tolist(),
                                result.boxes.conf.tolist(),
                            )
                            if int(class_id) == 0
                        ]
                        self._update_person_detection(
                            max(person_confidences) if person_confidences else None
                        )
                    except Exception as exc:
                        self.yolo_enabled = False
                        print(f"[Video] YOLO 비활성화 후 원본 영상 송출: {exc}")
                encoded, buffer = cv2.imencode('.jpg', annotated_frame)
                if not encoded:
                    continue

                with self.condition:
                    self.latest_frame = buffer.tobytes()
                    self.frame_id += 1
                    self.condition.notify_all()
            except Exception as exc:
                self._close_camera()
                print(f"[Video] 프레임 처리 실패, 카메라 재연결 예정: {exc}")
                time.sleep(1.0)

    def _update_person_detection(self, confidence):
        if confidence is not None:
            self.person_missing_frames = 0
            if self.person_present:
                return

            now = time.monotonic()
            if not should_attempt_person_alert(
                    now,
                    self.last_alert_success_at,
                    self.last_alert_attempt_at,
                    PERSON_ALERT_COOLDOWN_SEC,
                    PERSON_ALERT_RETRY_SEC):
                return
            self.last_alert_attempt_at = now
            if publish_person_alert(confidence):
                self.last_alert_success_at = now
                self.person_present = True
            return

        if self.person_present:
            self.person_missing_frames += 1
            if self.person_missing_frames >= 15:
                self.person_present = False
                self.person_missing_frames = 0

    def generate(self):
        last_frame_id = -1
        try:
            while True:
                with self.condition:
                    self.condition.wait_for(
                        lambda: self.latest_frame is not None
                        and self.frame_id != last_frame_id
                    )
                    frame_bytes = self.latest_frame
                    last_frame_id = self.frame_id

                yield (b'--frame\r\n'
                       b'Content-Type: image/jpeg\r\n\r\n'
                       + frame_bytes + b'\r\n')
        except GeneratorExit:
            print("[Video] 클라이언트 스트림 연결 종료")


video_stream = VideoStream()


@app.route('/video_feed')
def video_feed():
    provided_key = request.headers.get("X-Ares-Video-Key", "")
    if not hmac.compare_digest(provided_key, VIDEO_ACCESS_KEY):
        abort(401)
    video_stream.start()
    return Response(
        video_stream.generate(),
        mimetype='multipart/x-mixed-replace; boundary=frame',
        headers={
            "Cache-Control": "no-store, no-cache, must-revalidate, max-age=0",
            "Pragma": "no-cache",
        }
    )


@app.route('/health')
def health():
    provided_key = request.headers.get("X-Ares-Video-Key", "")
    if not hmac.compare_digest(provided_key, VIDEO_ACCESS_KEY):
        abort(401)
    return {
        "status": "ok",
        "camera": video_stream.camera_ready,
        "arduino": robot_motion.is_hardware_ready(),
        "videoWorker": video_stream.running,
        "yolo": video_stream.yolo_enabled,
    }


if __name__ == "__main__":
    video_stream.start()
    hardware_supervisor.start()
    start_mqtt_client()
    print("Flask 서버 실행 중...")
    app.run(host='0.0.0.0', port=5000, threaded=True)
