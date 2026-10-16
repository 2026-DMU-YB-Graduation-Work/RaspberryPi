import cv2
import hmac
import json
import os
import math
import re
import ssl
import time
import threading
import uuid
from datetime import datetime, timezone
from collections import OrderedDict
from pathlib import Path
import paho.mqtt.client as mqtt
from flask import Flask, Response, abort, request

Picamera2 = None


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

from gait import (CAMERA_BACKWARD_DIRECTION, CAMERA_FORWARD_DIRECTION,
                  FrameAckTracker, TripodGait, canonical_vector_command,
                  connect_serial, parse_vector_command)
from posture import attitude_state, posture_diagnostics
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
HARDWARE_LOCKOUT_FILE = Path(os.getenv(
    "ARES_HARDWARE_LOCKOUT_FILE", "/var/lib/ares/hardware-lockout"
))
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
MQTT_PUBACK_TIMEOUT_SEC = max(
    0.1, float(os.getenv("ARES_MQTT_PUBACK_TIMEOUT_SEC", "3.0"))
)
MQTT_PUBACK_MAX_PENDING = max(
    1, int(os.getenv("ARES_MQTT_PUBACK_MAX_PENDING", "64"))
)
MQTT_COMMAND_PUBACK_MAX_PENDING = max(
    2, int(os.getenv("ARES_MQTT_COMMAND_PUBACK_MAX_PENDING", "128"))
)
MQTT_MAX_QUEUED_MESSAGES = int(
    os.getenv("ARES_MQTT_MAX_QUEUED_MESSAGES", "256")
)
if MQTT_MAX_QUEUED_MESSAGES < 1:
    raise RuntimeError("ARES_MQTT_MAX_QUEUED_MESSAGES는 1 이상이어야 합니다.")
if MQTT_MAX_QUEUED_MESSAGES < (
        MQTT_PUBACK_MAX_PENDING + MQTT_COMMAND_PUBACK_MAX_PENDING):
    raise RuntimeError(
        "ARES_MQTT_MAX_QUEUED_MESSAGES는 telemetry와 command-result "
        "PUBACK 상한의 합 이상이어야 합니다."
    )
NOMINAL_SPEED_MPS = max(0.0, float(os.getenv("ARES_NOMINAL_SPEED_MPS", "0.08")))
NOMINAL_TURN_RATE_DPS = max(0.0, float(os.getenv("ARES_NOMINAL_TURN_RATE_DPS", "20")))

ENABLE_YOLO = os.getenv("ARES_ENABLE_YOLO", "true").lower() in ("1", "true", "yes")
YOLO_BACKEND = os.getenv("ARES_YOLO_BACKEND", "ultralytics").strip().lower()
if YOLO_BACKEND not in {"ultralytics", "hailo"}:
    raise RuntimeError("ARES_YOLO_BACKEND must be ultralytics or hailo")
CAMERA_BACKEND = os.getenv("ARES_CAMERA_BACKEND", "picamera2").strip().lower()
if CAMERA_BACKEND not in {"picamera2", "opencv"}:
    raise RuntimeError("ARES_CAMERA_BACKEND must be picamera2 or opencv")
CAMERA_DEVICE = os.getenv("ARES_CAMERA_DEVICE", "/dev/video0").strip()
CAMERA_FPS = float(os.getenv("ARES_CAMERA_FPS", "30"))
CAMERA_WIDTH = int(os.getenv("ARES_CAMERA_WIDTH", "640"))
CAMERA_HEIGHT = int(os.getenv("ARES_CAMERA_HEIGHT", "480"))
YOLO_IMAGE_SIZE = int(os.getenv("ARES_YOLO_IMAGE_SIZE", "640" if YOLO_BACKEND == "hailo" else "320"))
YOLO_CONFIDENCE = float(os.getenv("ARES_YOLO_CONFIDENCE", "0.5"))
YOLO_MAX_FPS = float(os.getenv("ARES_YOLO_MAX_FPS", "5"))
JPEG_QUALITY = int(os.getenv("ARES_VIDEO_JPEG_QUALITY", "80"))
if not 160 <= CAMERA_WIDTH <= 3840 or not 120 <= CAMERA_HEIGHT <= 2160:
    raise RuntimeError("카메라 해상도는 너비 160~3840, 높이 120~2160이어야 합니다.")
if not 0 < CAMERA_FPS <= 120:
    raise RuntimeError("ARES_CAMERA_FPS must be greater than 0 and at most 120")
if not 160 <= YOLO_IMAGE_SIZE <= 1280 or YOLO_IMAGE_SIZE % 32:
    raise RuntimeError("ARES_YOLO_IMAGE_SIZE는 160~1280의 32배수여야 합니다.")
if not 0 < YOLO_CONFIDENCE <= 1 or not 0 < YOLO_MAX_FPS <= 30:
    raise RuntimeError("YOLO confidence는 (0, 1], FPS는 (0, 30]이어야 합니다.")
if not 40 <= JPEG_QUALITY <= 95:
    raise RuntimeError("ARES_VIDEO_JPEG_QUALITY는 40~95여야 합니다.")
model = None
yolo_load_error = None


def resolve_yolo_model_path(value):
    path = Path(value)
    if not path.is_absolute():
        path = Path(__file__).resolve().parent / path
    if not path.exists():
        raise FileNotFoundError(f"YOLO 모델 경로가 없습니다: {path}")
    return path


def load_yolo_model():
    default_path = ("/usr/share/hailo-models/yolov8s_h8.hef"
                    if YOLO_BACKEND == "hailo" else "yolov8n.pt")
    model_path = resolve_yolo_model_path(os.getenv("ARES_YOLO_MODEL", default_path))
    if YOLO_BACKEND == "hailo":
        if YOLO_IMAGE_SIZE != 640 or YOLO_CONFIDENCE < 0.2:
            raise ValueError("Hailo YOLO requires ARES_YOLO_IMAGE_SIZE=640 and confidence >= 0.2")
        from hailo_detector import HailoDetector
        loaded_model = HailoDetector(model_path)
    else:
        from ultralytics import YOLO
        loaded_model = YOLO(str(model_path))
    print(f"[Video] YOLO model ready: backend={YOLO_BACKEND} model={model_path}", flush=True)
    return loaded_model


if ENABLE_YOLO:
    try:
        model = load_yolo_model()
    except Exception as exc:
        yolo_load_error = str(exc)[:200]
        print(f"[Video] YOLO 모델 로드 실패, 분석 영상 사용 불가: {exc}")

# MQTT
MQTT_TOPIC_SENSORS = f"hexapod/{ROBOT_ID}/sensors"
MQTT_TOPIC_COMMANDS = f"hexapod/{ROBOT_ID}/command"
MQTT_TOPIC_STATUS = f"hexapod/{ROBOT_ID}/status"
MQTT_TOPIC_ALERT = f"hexapod/{ROBOT_ID}/alert"
MQTT_TOPIC_COMMAND_RESULTS = f"hexapod/{ROBOT_ID}/command-result"
mqtt_client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
mqtt_client.max_queued_messages_set(MQTT_MAX_QUEUED_MESSAGES)
if MQTT_USERNAME:
    mqtt_client.username_pw_set(MQTT_USERNAME, MQTT_PASSWORD)
if MQTT_TLS:
    mqtt_client.tls_set(ca_certs=MQTT_CA_CERT, tls_version=ssl.PROTOCOL_TLS_CLIENT)
mqtt_connected = threading.Event()
mqtt_publish_confirmed = threading.Event()
mqtt_subscription_mid = None
mqtt_transition_lock = threading.RLock()
mqtt_connection_generation = 0
last_command_issued_at = 0


class PubAckTracker:
    """Bounded, non-blocking confirmation tracker for QoS 1 publishes."""

    def __init__(self, capacity=64, timeout_sec=3.0, poll_sec=0.05,
                 auto_start=True):
        self.capacity = max(1, int(capacity))
        self.timeout_sec = max(0.1, float(timeout_sec))
        self.poll_sec = max(0.01, float(poll_sec))
        self.auto_start = bool(auto_start)
        self._condition = threading.Condition()
        self._pending = OrderedDict()
        self._reservations = set()
        self._next_token = 0
        self._worker = None
        self._stopped = False

    def reserve(self):
        """Reserve one slot before Client.publish() so tracking stays bounded."""
        with self._condition:
            if self._stopped \
                    or len(self._reservations) + len(self._pending) >= self.capacity:
                return None
            self._next_token += 1
            reservation = self._next_token
            self._reservations.add(reservation)
            return reservation

    def cancel_reservation(self, reservation):
        with self._condition:
            self._reservations.discard(reservation)
            self._condition.notify_all()

    def track_reserved(self, reservation, info, callback=None, label="publish"):
        """Track a successful Paho submission; completion means confirmed PUBACK."""
        with self._condition:
            if reservation not in self._reservations or self._stopped:
                self._condition.notify_all()
                return False
            self._reservations.remove(reservation)
            self._next_token += 1
            token = self._next_token
            self._pending[token] = {
                "info": info,
                "callback": callback,
                "label": str(label),
                "deadline": time.monotonic() + self.timeout_sec,
                "completionReported": False,
            }
            self._ensure_worker_locked()
            self._condition.notify_all()
            return True

    def _ensure_worker_locked(self):
        if not self.auto_start:
            return
        if self._worker is not None and self._worker.is_alive():
            return
        self._worker = threading.Thread(target=self._run, daemon=True)
        self._worker.start()

    @staticmethod
    def _invoke(entry, confirmed, reason):
        callback = entry["callback"]
        if callback is None:
            return
        try:
            callback(bool(confirmed), reason)
        except Exception as exc:
            print(f"[MQTT] PUBACK completion callback 오류: {exc}")

    def _complete(self, token, confirmed, reason):
        with self._condition:
            entry = self._pending.pop(token, None)
            self._condition.notify_all()
        if entry is not None:
            self._invoke(entry, confirmed, reason)
        return entry is not None

    def _discard_after_report(self, token):
        """Release a timed-out slot after Paho finally settles it."""
        with self._condition:
            removed = self._pending.pop(token, None)
            self._condition.notify_all()
        return removed is not None

    def _report_timeout_without_releasing(self, token, reason):
        """Report failure once while retaining Paho queue accounting."""
        with self._condition:
            entry = self._pending.get(token)
            if entry is None or entry["completionReported"]:
                return False
            entry["completionReported"] = True
        self._invoke(entry, False, reason)
        return True

    def check_pending(self, now=None):
        """Process current confirmations once; exposed for deterministic tests."""
        current = time.monotonic() if now is None else float(now)
        with self._condition:
            snapshot = list(self._pending.items())
        for token, entry in snapshot:
            try:
                confirmed = bool(entry["info"].is_published())
            except Exception as exc:
                if entry["completionReported"]:
                    self._discard_after_report(token)
                else:
                    self._complete(token, False, f"PUBACK_ERROR:{exc}")
                continue
            if confirmed:
                if entry["completionReported"]:
                    # The caller already observed timeout. A late ACK only
                    # releases bounded queue accounting; it is never success.
                    self._discard_after_report(token)
                else:
                    self._complete(token, True, None)
            elif current >= entry["deadline"] and not entry["completionReported"]:
                # Paho has no supported API to cancel one queued QoS publish.
                # Keep this slot occupied until ACK or disconnect so repeated
                # timeout/retry cannot grow Paho's queue past tracker bounds.
                self._report_timeout_without_releasing(token, "PUBACK_TIMEOUT")

    def fail_pending(self, reason):
        """Fail all tracked requests, for example on MQTT disconnect."""
        with self._condition:
            pending = list(self._pending.values())
            self._pending.clear()
            self._reservations.clear()
            self._condition.notify_all()
        for entry in pending:
            if not entry["completionReported"]:
                self._invoke(entry, False, str(reason))

    def _run(self):
        while True:
            self.check_pending()
            with self._condition:
                if self._stopped:
                    return
                self._condition.wait(
                    self.poll_sec if self._pending else None
                )

    @property
    def pending_count(self):
        with self._condition:
            return len(self._pending)


puback_tracker = PubAckTracker(
    capacity=MQTT_PUBACK_MAX_PENDING,
    timeout_sec=MQTT_PUBACK_TIMEOUT_SEC,
)
command_puback_tracker = PubAckTracker(
    capacity=MQTT_COMMAND_PUBACK_MAX_PENDING,
    timeout_sec=MQTT_PUBACK_TIMEOUT_SEC,
)


class CommandResultCache:
    """Bounded idempotency ledger for QoS 1 command redelivery."""

    TERMINAL_STATUSES = frozenset(("APPLIED", "FAILED"))

    def __init__(self, capacity=256, ttl_sec=300.0):
        self.capacity = max(1, int(capacity))
        self.ttl_sec = max(1.0, float(ttl_sec))
        self._entries = OrderedDict()
        self._lock = threading.Lock()

    def _purge_expired(self, now):
        expired = [command_id for command_id, entry in self._entries.items()
                   if now - entry["cachedAt"] > self.ttl_sec]
        for command_id in expired:
            self._entries.pop(command_id, None)

    def remember(self, context, status, reason=None):
        if not context or not context.get("commandId"):
            return
        entry = {
            "commandId": context["commandId"],
            "issuedAt": context["issuedAt"],
            "gait": context["gait"],
            "status": status,
            "reason": reason,
            "cachedAt": time.monotonic(),
        }
        with self._lock:
            self._purge_expired(entry["cachedAt"])
            existing = self._entries.get(entry["commandId"])
            if existing is not None:
                same_identity = (existing["issuedAt"] == entry["issuedAt"]
                                 and existing["gait"] == entry["gait"])
                # A QoS retry or a callback race must never move a terminal
                # result back to RECEIVED, nor replace the first terminal result.
                if not same_identity or existing["status"] in self.TERMINAL_STATUSES:
                    self._entries.move_to_end(entry["commandId"])
                    return dict(existing)
            self._entries[entry["commandId"]] = entry
            self._entries.move_to_end(entry["commandId"])
            while len(self._entries) > self.capacity:
                self._entries.popitem(last=False)
            return dict(entry)

    def get(self, command_id):
        with self._lock:
            self._purge_expired(time.monotonic())
            entry = self._entries.get(command_id)
            return dict(entry) if entry is not None else None

    def clear(self):
        with self._lock:
            self._entries.clear()


command_result_cache = CommandResultCache()


class CommandResultPublishGate:
    """Keep terminal results behind their command's RECEIVED submission."""

    def __init__(self, capacity=256, ttl_sec=300.0):
        self.capacity = max(1, int(capacity))
        self.ttl_sec = max(1.0, float(ttl_sec))
        self._entries = OrderedDict()
        self._lock = threading.Lock()

    @staticmethod
    def key(context):
        return (context["commandId"], context["issuedAt"], context["gait"])

    def _purge_locked(self, now):
        expired = [key for key, entry in self._entries.items()
                   if now - entry["updatedAt"] > self.ttl_sec]
        for key in expired:
            self._entries.pop(key, None)

    def _store_locked(self, key, state, deferred=None):
        self._entries[key] = {
            "state": state,
            "deferred": deferred,
            "updatedAt": time.monotonic(),
        }
        self._entries.move_to_end(key)
        while len(self._entries) > self.capacity:
            self._entries.popitem(last=False)

    def begin_received(self, context):
        key = self.key(context)
        with self._lock:
            self._purge_locked(time.monotonic())
            existing = self._entries.get(key)
            deferred = existing.get("deferred") if existing is not None else None
            self._store_locked(key, "PENDING", deferred)

    def finish_received(self, context, submitted):
        """Return a deferred terminal payload only after RECEIVED was submitted."""
        key = self.key(context)
        with self._lock:
            entry = self._entries.get(key)
            if entry is None or entry["state"] != "PENDING":
                return None
            deferred = entry["deferred"]
            self._store_locked(
                key,
                "TERMINAL" if submitted and deferred is not None
                else ("ADMITTED" if submitted else "DENIED"),
                None if submitted else deferred,
            )
            return deferred if submitted else None

    def stage_terminal(self, context, terminal):
        """Return PUBLISH, DEFERRED or DENIED without blocking a gait callback."""
        key = self.key(context)
        with self._lock:
            self._purge_locked(time.monotonic())
            entry = self._entries.get(key)
            if entry is not None and entry["state"] == "PENDING":
                if entry["deferred"] is None:
                    entry["deferred"] = terminal
                entry["updatedAt"] = time.monotonic()
                return "DEFERRED"
            if entry is not None and entry["state"] == "DENIED":
                if entry["deferred"] is None:
                    entry["deferred"] = terminal
                entry["updatedAt"] = time.monotonic()
                return "DENIED"
            self._store_locked(key, "TERMINAL")
            return "PUBLISH"

    def clear(self):
        with self._lock:
            self._entries.clear()


command_result_publish_gate = CommandResultPublishGate()


class TerminalResultReservationLedger:
    """Own pre-admitted terminal tracker tokens without changing public context."""

    def __init__(self):
        self._tokens = {}
        self._lock = threading.Lock()

    def put(self, context, token):
        with self._lock:
            self._tokens[CommandResultPublishGate.key(context)] = token

    def take(self, context):
        with self._lock:
            return self._tokens.pop(CommandResultPublishGate.key(context), None)

    def cancel(self, context, tracker):
        token = self.take(context)
        if token is not None:
            tracker.cancel_reservation(token)

    def clear(self):
        with self._lock:
            self._tokens.clear()


terminal_result_reservations = TerminalResultReservationLedger()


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
        self.stop_applied_callback = None
        self.command_contexts = []
        self.command_context_version = None
        self.applied_command = None
        self.last_start_error = None

    def set_fault_callback(self, callback):
        self.fault_callback = callback

    def set_result_callback(self, callback):
        self.result_callback = callback

    def set_stop_applied_callback(self, callback):
        self.stop_applied_callback = callback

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
            # Logical heading zero follows the camera-mounted front; planner
            # axis signs are confined to the gait dispatch below.
            direction = 1.0 if self.command == "WALK" else -1.0
            distance = direction * self.nominal_speed_mps * elapsed
            radians = math.radians(self.heading)
            self.pos_x += math.cos(radians) * distance
            self.pos_y += math.sin(radians) * distance
        else:
            vector = parse_vector_command(self.command)
            if vector is not None:
                planner_x, planner_y = vector
                # Camera faces planner -X, so its left is -Y (+Z is up).
                forward = -planner_x
                left = -planner_y
                scale = math.hypot(forward, left)
                radians = math.radians(self.heading)
                distance = self.nominal_speed_mps * scale * elapsed
                self.pos_x += (math.cos(radians) * forward
                               - math.sin(radians) * left) * distance / scale
                self.pos_y += (math.sin(radians) * forward
                               + math.cos(radians) * left) * distance / scale

    def position_snapshot(self):
        with self.condition:
            self._update_position_locked()
            moving = (self.command in {"WALK", "BACKWARD"}
                      or parse_vector_command(self.command) is not None)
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
            self.last_start_error = None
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
                self.last_start_error = str(exc)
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
            attitude_state.reset()
            self.command = "STOP"
            self.applied_command = "STOP"
            self.command_contexts = []
            self.command_context_version = None
            self.command_received_at = time.monotonic()
            self.last_start_error = None
            if not self.enabled:
                print("[Robot] 서기 전용 모드: Arduino standDefault 유지, 보행 명령 비활성화")
            return True

    def disconnect_hardware(self, reason):
        failed_contexts = []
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
            attitude_state.reset()
            with self.condition:
                self.command = "STOP"
                failed_contexts = list(self.command_contexts)
                self.command_contexts = []
                self.command_context_version = None
                self.command_version += 1
                self.condition.notify_all()
        if serial_to_close is not None:
            try:
                serial_to_close.close()
            except Exception as close_exc:
                print(f"[Robot] 시리얼 연결 종료 실패: {close_exc}")
        if self.result_callback is not None:
            for context in failed_contexts:
                self.result_callback(context, "FAILED", "HARDWARE_DISCONNECTED")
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

    def is_motion_state_unconfirmed(self):
        """True unless requested and last-applied states are both known STOP."""
        if not self.is_hardware_ready():
            return False
        with self.condition:
            return not (self.command == "STOP" and self.applied_command == "STOP")

    def _mark_command_applied(self, command, version):
        """Report the current command after hardware application is confirmed."""
        with self.condition:
            if self.command_version != version:
                return
            self.applied_command = command
            completed_contexts = list(self.command_contexts) \
                if self.command_context_version == version else []
            self.command_contexts = []
        if self.result_callback is not None:
            for context in completed_contexts:
                self.result_callback(context, "APPLIED")
        if command == "STOP" and self.stop_applied_callback is not None:
            self.stop_applied_callback()

    def _run(self, generation):
        last_stopped = False
        while self.running and generation == self.worker_generation:
            with self.condition:
                command = self.command
                version = self.command_version
                if command == "STOP" and last_stopped:
                    # With compensation disabled, preserve the legacy idle path
                    # exactly: no periodic serial frames while stopped. When it
                    # is enabled, the worker must keep evaluating fresh/stale
                    # attitude so a stale correction is physically slewed back
                    # to neutral instead of remaining latched in the servos.
                    if not self.gait.posture_enabled:
                        self.condition.wait()
                        continue

            try:
                cancelled = lambda: self._command_changed(version)
                # A movement is applied at its first acknowledged gait frame,
                # after any neutral transition. STOP still requires the entire
                # landing/alignment sequence to finish before it is confirmed.
                self.gait.motion_applied_callback = (
                    lambda action=command, epoch=version:
                    self._mark_command_applied(action, epoch)
                ) if command != "STOP" else None
                completed = False
                if command == "STOP":
                    completed = (
                        self.gait.level_stand_once(stop_requested=cancelled)
                        if last_stopped and self.gait.posture_enabled
                        else self.gait.stand(cancelled)
                    )
                    last_stopped = completed
                elif command == "WALK":
                    completed = self.gait.step(
                        direction=CAMERA_FORWARD_DIRECTION,
                        stop_requested=cancelled,
                    )
                    last_stopped = False
                elif command == "BACKWARD":
                    completed = self.gait.step(
                        direction=CAMERA_BACKWARD_DIRECTION,
                        stop_requested=cancelled,
                    )
                    last_stopped = False
                elif command == "TURN_LEFT":
                    completed = self.gait.turn(clockwise=False, stop_requested=cancelled)
                    last_stopped = False
                elif command == "TURN_RIGHT":
                    completed = self.gait.turn(clockwise=True, stop_requested=cancelled)
                    last_stopped = False
                else:
                    vector = parse_vector_command(command)
                    if vector is not None:
                        completed = self.gait.move_vector(
                            vector[0], vector[1], stop_requested=cancelled)
                        last_stopped = False
                if completed:
                    self._mark_command_applied(command, version)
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
        "STRAFE_LEFT": canonical_vector_command(0.0, -1.0),
        "STRAFE_RIGHT": canonical_vector_command(0.0, 1.0),
        "IDLE": "STOP",
        "EMERGENCY_STOP": "STOP",
    }
    value = aliases.get(value, value)
    if value in {"WALK", "BACKWARD", "TURN_LEFT", "TURN_RIGHT", "STOP"}:
        return value
    vector = parse_vector_command(value)
    return canonical_vector_command(*vector) if vector is not None else None


frame_ack_tracker = FrameAckTracker()
robot_motion = RobotMotionController(
    frame_ack_tracker,
    enabled=ENABLE_GAIT,
    command_timeout_sec=COMMAND_TIMEOUT_SEC,
    nominal_speed_mps=NOMINAL_SPEED_MPS,
    nominal_turn_rate_dps=NOMINAL_TURN_RATE_DPS,
)


class SerialLineAccumulator:
    """Turn arbitrary serial chunks into bounded, newline-delimited records."""

    def __init__(self, max_line_bytes=1024):
        self.max_line_bytes = max_line_bytes
        self.buffer = bytearray()
        self.discard_until_newline = False

    def feed(self, chunk):
        lines = []
        for value in chunk:
            if value == ord("\n"):
                if not self.discard_until_newline and self.buffer:
                    lines.append(
                        bytes(self.buffer).rstrip(b"\r").decode(
                            "ascii", errors="replace"
                        )
                    )
                self.buffer.clear()
                self.discard_until_newline = False
                continue
            if self.discard_until_newline:
                continue
            if len(self.buffer) >= self.max_line_bytes:
                self.buffer.clear()
                self.discard_until_newline = True
                continue
            self.buffer.append(value)
        return lines


class ArduinoSensorReceiver:
    def __init__(self, ser, ack_tracker, connection_generation,
                 fault_callback=None):
        self.serial = ser
        self.ack_tracker = ack_tracker
        self.connection_generation = connection_generation
        self.fault_callback = fault_callback
        self.running = False
        self.last_receive_at = time.monotonic()
        self.line_accumulator = SerialLineAccumulator()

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
                if self._protocol_watchdog_expired():
                    return
                continue

            valid_record_received = False
            for line in self.line_accumulator.feed(raw):
                if self._handle_line(line):
                    valid_record_received = True
                if not self.running:
                    # A latched hardware fault may share a serial read with
                    # later records.  Do not dispatch anything after it.
                    break
            if valid_record_received:
                # Raw bytes alone are not proof that the Arduino protocol is
                # alive.  Only a complete ACK/IMU/SENSOR record may feed the
                # reconnect watchdog, otherwise continuous line noise can
                # mask a dead or desynchronised controller indefinitely.
                self.last_receive_at = time.monotonic()
            elif self._protocol_watchdog_expired():
                return

    def _protocol_watchdog_expired(self):
        if time.monotonic() - self.last_receive_at < 5:
            return False
        print(
            f"[Sensor] 5초 동안 유효한 protocol record 없음 | "
            f"port={self.serial.port} "
            f"open={self.serial.is_open} "
            f"waiting={self.serial.in_waiting}",
            flush=True,
        )
        self.running = False
        if self.fault_callback is not None:
            self.fault_callback("5초 동안 Arduino 데이터와 ACK를 수신하지 못함")
        return True

    def _handle_line(self, line):
        if self.ack_tracker.feed_line(line, self.connection_generation):
            return True

        if line in {
                "STATUS:SERIAL_TIMEOUT:MOTION_HOLD_LATCHED",
                "STATUS:SERIAL_TIMEOUT:MOTION_HOLD_LATCH_PERSIST_FAILED",
        }:
            self.running = False
            if self.fault_callback is not None:
                reason = "Arduino SERIAL_TIMEOUT_LATCHED 감지"
                if line.endswith("PERSIST_FAILED"):
                    reason = "Arduino SERIAL_TIMEOUT_LATCH 저장 실패 감지"
                self.fault_callback(reason)
            return False

        if line.startswith("IMU:"):
            payload = line[len("IMU:"):]
            try:
                data = json.loads(payload)
            except json.JSONDecodeError as exc:
                print(f"[IMU] JSON 파싱 실패: {exc} payload={payload!r}")
                return False
            if not isinstance(data, dict):
                print(f"[IMU] 자세 payload 형식/순서 오류, 폐기: {payload!r}")
                return False
            bus_fault = data.get("busFault", False)
            if not isinstance(bus_fault, bool):
                print(f"[IMU] busFault 형식 오류, 폐기: {payload!r}")
                return False
            if bus_fault:
                self._notify_i2c_fault(data.get("busFaultSource"))
                return False
            accepted = attitude_state.update(data)
            if not accepted and attitude_state.accepts_invalid_duplicate(data):
                return True
            if not accepted:
                print(f"[IMU] 자세 payload 형식/순서 오류, 폐기: {payload!r}")
            return accepted

        print(f"[Serial RX] {line}", flush=True)
        if line.startswith("SENSOR:"):
            return self._publish_sensor_line(line[len("SENSOR:"):])
        return False

    def _publish_sensor_line(self, payload):
        try:
            data = json.loads(payload)
        except json.JSONDecodeError as exc:
            print(f"[Sensor] JSON 파싱 실패: {exc} payload={payload!r}")
            return False

        if not isinstance(data, dict):
            print(f"[Sensor] sensor payload는 JSON 객체여야 함: {payload!r}")
            return False
        posture = data.get("posture")
        if posture is not None:
            if not isinstance(posture, dict):
                print(f"[Sensor] posture payload 형식 오류, 폐기: {payload!r}")
                return False
            bus_fault = posture.get("busFault", False)
            if not isinstance(bus_fault, bool):
                print(f"[Sensor] posture.busFault 형식 오류, 폐기: {payload!r}")
                return False
            if bus_fault:
                self._notify_i2c_fault(posture.get("busFaultSource"))
                return False

        try:
            sensor_data = normalize_sensor_payload(data)
        except (TypeError, ValueError) as exc:
            print(f"[Sensor] 센서 payload 형식 오류, 폐기: {exc} payload={payload!r}")
            return False
        publish_sensor_data(sensor_data)
        return True

    def _notify_i2c_fault(self, source=None):
        # Stop accepting this generation immediately.  The manager closes the
        # serial link and reconnects, but the Arduino's latch deliberately
        # refuses HELLO until the shared I2C hardware has been rebooted.
        self.running = False
        if self.fault_callback is not None:
            known_sources = {"PCA_0X40", "PCA_0X41", "PCA_BOTH", "OTHER"}
            suffix = f": {source}" if source in known_sources else ""
            self.fault_callback(f"Arduino I2C timeout latch 감지{suffix}")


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
    HARDWARE_LOCKOUT_MARKERS = (
        "Arduino I2C timeout latch 감지",
        "Arduino HELLO 거부: I2C_TIMEOUT",
        "SERIAL_TIMEOUT_LATCHED",
        "SERIAL_TIMEOUT_LATCH 저장 실패",
        "motion state unconfirmed",
    )
    PROTOCOL_LOSS_MARKERS = (
        "5초 동안 Arduino 데이터와 ACK를 수신하지 못함",
        "시리얼 읽기 실패",
    )

    def __init__(self, motion_controller, ack_tracker, lockout_path=None):
        self.motion_controller = motion_controller
        self.ack_tracker = ack_tracker
        self.running = False
        self.wake_event = threading.Event()
        self.receiver = None
        self._lockout_path = Path(lockout_path) if lockout_path else None
        self._hardware_lockout_reason = self._load_persistent_lockout()
        self._motion_guard_active = False
        self._lockout_lock = threading.Lock()
        self.motion_controller.set_fault_callback(self.report_failure)

    @property
    def hardware_lockout_reason(self):
        with self._lockout_lock:
            return self._hardware_lockout_reason

    @classmethod
    def _is_hardware_lockout_reason(cls, reason):
        text = str(reason)
        return any(marker in text for marker in cls.HARDWARE_LOCKOUT_MARKERS)

    def _load_persistent_lockout(self):
        if self._lockout_path is None:
            return None
        try:
            reason = self._lockout_path.read_text(encoding="utf-8").strip()
            return reason[:200] if reason else None
        except FileNotFoundError:
            try:
                self._lockout_path.parent.mkdir(parents=True, exist_ok=True)
                probe = self._lockout_path.with_name(
                    f".{self._lockout_path.name}.probe-{os.getpid()}"
                )
                probe.write_text("probe\n", encoding="utf-8")
                probe.unlink()
                return None
            except OSError as exc:
                return f"hardware lockout storage unavailable: {exc}"[:200]
        except OSError as exc:
            return f"hardware lockout record unreadable: {exc}"[:200]

    def _persist_lockout(self, reason):
        if self._lockout_path is None:
            return False
        try:
            self._lockout_path.parent.mkdir(parents=True, exist_ok=True)
            temporary = self._lockout_path.with_suffix(".tmp")
            with temporary.open("w", encoding="utf-8") as handle:
                handle.write(str(reason)[:200] + "\n")
                handle.flush()
                os.fsync(handle.fileno())
            temporary.replace(self._lockout_path)
            directory_fd = os.open(self._lockout_path.parent, os.O_RDONLY)
            try:
                os.fsync(directory_fd)
            finally:
                os.close(directory_fd)
            return self._lockout_path.read_text(encoding="utf-8").strip() \
                == str(reason)[:200]
        except OSError as exc:
            print(f"[Robot] hardware lockout 영속화 실패: {exc}")
            return False

    def arm_motion_guard(self, context):
        """Durably record uncertainty before any non-STOP motion can start."""
        with self._lockout_lock:
            if self._hardware_lockout_reason is not None:
                return False
            if self._motion_guard_active:
                return True
            reason = f"MOTION_GUARD:{context['commandId']}"
            self._motion_guard_active = self._persist_lockout(reason)
            return self._motion_guard_active

    def clear_motion_guard(self):
        """Clear only after a physical STOP has been confirmed applied."""
        with self._lockout_lock:
            if self._hardware_lockout_reason is not None or self._lockout_path is None:
                return False
            try:
                self._lockout_path.unlink(missing_ok=True)
                directory_fd = os.open(self._lockout_path.parent, os.O_RDONLY)
                try:
                    os.fsync(directory_fd)
                finally:
                    os.close(directory_fd)
                cleared = not self._lockout_path.exists()
                if cleared:
                    self._motion_guard_active = False
                return cleared
            except OSError as exc:
                print(f"[Robot] motion guard 해제 실패: {exc}")
                return False

    def clear_motion_guard_if_stopped(self):
        """Do not let an old STOP completion erase a newer motion admission."""
        with mqtt_transition_lock:
            if not self.motion_controller.is_hardware_ready() \
                    or self.motion_controller.is_motion_state_unconfirmed():
                return False
            return self.clear_motion_guard()

    def _latch_hardware_lockout(self, reason):
        with self._lockout_lock:
            if self._hardware_lockout_reason is None:
                self._hardware_lockout_reason = str(reason)
                if self._lockout_path is not None \
                        and not self._persist_lockout(self._hardware_lockout_reason):
                    print("[Robot] 기존 motion guard를 유지하고 재연결을 금지합니다.")
            return self._hardware_lockout_reason

    def start(self):
        if self.running:
            return
        self.running = True
        threading.Thread(target=self._run, daemon=True).start()
        print("[Robot] Arduino 연결 감시 worker 시작")
        lockout_reason = self.hardware_lockout_reason
        if lockout_reason is not None:
            print(
                "[Robot] 영속 하드웨어 lockout으로 시리얼 연결 차단: "
                f"{lockout_reason}"
            )

    def report_failure(self, reason, source_serial=None):
        if source_serial is not None and source_serial is not self.motion_controller.serial:
            print(f"[Robot] 이미 교체된 시리얼 연결의 오류 무시: {reason}")
            return
        if self.motion_controller.is_motion_state_unconfirmed() \
                and not self._is_hardware_lockout_reason(reason):
            reason = (
                "Arduino transport/control failure while motion state unconfirmed: "
                f"{reason}"
            )[:200]
        if self._is_hardware_lockout_reason(reason):
            reason = self._latch_hardware_lockout(reason)
        self.motion_controller.disconnect_hardware(reason)
        publish_robot_status("ERROR", reason)
        self.wake_event.set()

    def _run(self):
        while self.running:
            try:
                if not self.motion_controller.is_hardware_ready():
                    lockout_reason = self.hardware_lockout_reason
                    if lockout_reason is not None:
                        # Opening a Mega serial port can toggle DTR and reboot it.
                        # Never let an in-process retry clear a hardware safety latch.
                        pass
                    elif self.motion_controller.start():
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
                        start_error = getattr(
                            self.motion_controller, "last_start_error", None
                        )
                        if self._is_hardware_lockout_reason(start_error):
                            start_error = self._latch_hardware_lockout(start_error)
                            publish_robot_status("ERROR", start_error)
                        else:
                            # Setup failures such as missing calibration need an
                            # actionable reason in the dashboard, not a generic
                            # connection error. They never imply hardware readiness.
                            publish_robot_status("ERROR", str(start_error or "Arduino 연결 실패")[:200])
            except Exception as exc:
                reason = f"Arduino 연결 감시 오류: {exc}"
                self.motion_controller.disconnect_hardware(reason)
                publish_robot_status("ERROR", reason)

            self.wake_event.wait(self.RETRY_INTERVAL_SEC)
            self.wake_event.clear()


hardware_supervisor = HardwareSupervisor(
    robot_motion, frame_ack_tracker, HARDWARE_LOCKOUT_FILE
)
robot_motion.set_stop_applied_callback(hardware_supervisor.clear_motion_guard_if_stopped)


COMPENSATION_STATES = frozenset(
    ("DISABLED", "ACTIVE", "STALE", "INVALID", "DEGRADED")
)


def compensation_diagnostic_payload():
    """Return a fail-closed, JSON-safe view of the correction actually used."""
    invalid = {
        # A malformed/unavailable diagnostic is an enabled control path whose
        # state cannot be proven, not a user-requested DISABLED snapshot.
        "compensationEnabled": True,
        "compensationState": "INVALID",
        "compensationScale": 0.0,
        "appliedRoll": 0.0,
        "appliedPitch": 0.0,
    }
    try:
        snapshot = posture_diagnostics.snapshot()
        enabled = snapshot.enabled
        state = snapshot.state
        numeric = (snapshot.scale, snapshot.roll_deg, snapshot.pitch_deg)
        if (not isinstance(enabled, bool) or state not in COMPENSATION_STATES
                or any(isinstance(value, bool)
                       or not isinstance(value, (int, float))
                       or not math.isfinite(float(value)) for value in numeric)):
            return invalid
        scale, roll, pitch = (float(value) for value in numeric)
        if not 0.0 <= scale <= 1.0:
            return invalid
        if (not enabled and (state != "DISABLED" or scale != 0.0
                             or roll != 0.0 or pitch != 0.0)) \
                or (enabled and state == "DISABLED"):
            return invalid
        return {
            "compensationEnabled": enabled,
            "compensationState": state,
            "compensationScale": scale,
            "appliedRoll": roll,
            "appliedPitch": pitch,
        }
    except (AttributeError, TypeError, ValueError):
        return invalid


def normalize_sensor_payload(data):
    position = robot_motion.position_snapshot()
    sensor_data = build_sensor_payload(
        data,
        ROBOT_ID,
        int(time.time() * 1000),
        position,
    )
    raw_posture = sensor_data.get("posture")
    posture = dict(raw_posture) if isinstance(raw_posture, dict) else {}
    posture.update(compensation_diagnostic_payload())
    sensor_data["posture"] = posture
    return sensor_data


def _publish_qos1(topic, payload, *, retain=False, label="publish",
                  completion=None, tracker=None, reservation=None):
    """Submit without blocking; completion is called only after tracking ends."""
    ack_tracker = puback_tracker if tracker is None else tracker
    if not mqtt_connected.is_set():
        if reservation is not None:
            ack_tracker.cancel_reservation(reservation)
        mqtt_publish_confirmed.clear()
        print(f"[MQTT] {label} 제출 실패: 브로커 연결 안 됨")
        return False
    if reservation is None:
        reservation = ack_tracker.reserve()
    if reservation is None:
        mqtt_publish_confirmed.clear()
        print(f"[MQTT] {label} 제출 실패: PUBACK 추적 용량 초과")
        return False
    if not mqtt_connected.is_set():
        ack_tracker.cancel_reservation(reservation)
        mqtt_publish_confirmed.clear()
        print(f"[MQTT] {label} 제출 실패: 발행 직전 연결 끊김")
        return False
    try:
        result = mqtt_client.publish(
            topic,
            payload,
            qos=1,
            retain=retain,
        )
    except Exception as exc:
        ack_tracker.cancel_reservation(reservation)
        mqtt_publish_confirmed.clear()
        print(f"[MQTT] {label} 제출 예외: {exc}")
        return False
    if result.rc != mqtt.MQTT_ERR_SUCCESS:
        ack_tracker.cancel_reservation(reservation)
        mqtt_publish_confirmed.clear()
        print(f"[MQTT] {label} 제출 실패: rc={result.rc}, topic={topic}")
        return False

    def tracked_completion(confirmed, reason):
        if confirmed:
            mqtt_publish_confirmed.set()
            print(f"[MQTT] {label} PUBACK 확인: topic={topic}")
        else:
            mqtt_publish_confirmed.clear()
            print(f"[MQTT] {label} PUBACK 미확인: topic={topic} reason={reason}")
        if completion is not None:
            completion(confirmed, reason)

    if not ack_tracker.track_reserved(
            reservation, result, tracked_completion, label):
        mqtt_publish_confirmed.clear()
        print(f"[MQTT] {label} 제출 상태 추적 실패: tracker 종료됨")
        return False
    # True means accepted by Paho and registered for asynchronous PUBACK
    # tracking. It deliberately does not mean that the broker acknowledged it.
    print(f"[MQTT] {label} 제출: topic={topic} mid={getattr(result, 'mid', None)}")
    return True


def publish_sensor_data(sensor_data):
    return _publish_qos1(
        MQTT_TOPIC_SENSORS,
        json.dumps(sensor_data, separators=(",", ":")),
        label="센서",
    )


def publish_person_alert(detection_confidence, completion=None, *, detection=None):
    detection = detection or {}
    position = detection.get("position") or robot_motion.position_snapshot()
    timestamp = detection.get("timestamp", int(time.time() * 1000))
    payload = {
        "robotId": ROBOT_ID,
        "timestamp": timestamp,
        "detectedAt": datetime.fromtimestamp(
            timestamp / 1000, timezone.utc).isoformat(timespec="milliseconds"),
        "eventId": detection.get("eventId") or f"{ROBOT_ID}:{uuid.uuid4().hex}",
        "objectType": "person",
        "detectionConfidence": round(float(detection_confidence), 4),
        "posX": position["posX"],
        "posY": position["posY"],
        "heading": position["heading"],
        "estimated": True,
        "positionEstimated": True,
        "locationSource": "DEAD_RECKONING",
        "positionSource": "DEAD_RECKONING",
    }
    for field in ("frameWidth", "frameHeight", "boundingBox"):
        if field in detection:
            payload[field] = detection[field]
    return _publish_qos1(
        MQTT_TOPIC_ALERT,
        json.dumps(payload, separators=(",", ":")),
        label="사람 탐지 alert",
        completion=completion,
    )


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
    return _publish_qos1(
        MQTT_TOPIC_STATUS,
        json.dumps(payload, separators=(",", ":")),
        retain=True,
        label=f"로봇 상태 {status}",
    )


def publish_command_result(context, status, reason=None, cache=True):
    terminal_reservation = None
    if context and status in CommandResultCache.TERMINAL_STATUSES:
        terminal_reservation = terminal_result_reservations.take(context)
    # RECEIVED becomes replayable only after Paho accepted it and the bounded
    # PUBACK tracker owns the submission. Caching it first would let a QoS
    # duplicate resurrect a command that never reached set_command().
    if cache and status != "RECEIVED":
        cached = command_result_cache.remember(context, status, reason)
        if cached is not None:
            context = cached
            status = cached["status"]
            reason = cached["reason"]
    if not mqtt_connected.is_set() or not context:
        if terminal_reservation is not None:
            command_puback_tracker.cancel_reservation(terminal_reservation)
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
    terminal = (payload, status, terminal_reservation)
    if status == "RECEIVED":
        command_result_publish_gate.begin_received(context)
        submitted = _submit_command_result_payload(payload, status)
        if submitted and cache:
            command_result_cache.remember(context, status, reason)
        deferred = command_result_publish_gate.finish_received(context, submitted)
        if deferred is not None:
            _submit_command_result_payload(*deferred)
        return submitted

    if status in CommandResultCache.TERMINAL_STATUSES:
        decision = command_result_publish_gate.stage_terminal(context, terminal)
        if decision == "DEFERRED":
            return True
        if decision == "DENIED":
            print(
                f"[MQTT] 명령 terminal 제출 보류: RECEIVED 미제출 "
                f"commandId={context['commandId']} status={status}"
            )
            return False
    return _submit_command_result_payload(*terminal)


def _submit_command_result_payload(payload, status, reservation=None):
    return _publish_qos1(
        MQTT_TOPIC_COMMAND_RESULTS,
        json.dumps(payload, separators=(",", ":")),
        label=f"명령 결과 {status}",
        tracker=command_puback_tracker,
        reservation=reservation,
    )


robot_motion.set_result_callback(publish_command_result)


def on_connect(client, userdata, flags, rc, properties=None):
    global mqtt_subscription_mid, mqtt_connection_generation
    with mqtt_transition_lock:
        if hardware_supervisor.motion_controller.is_motion_state_unconfirmed():
            hardware_supervisor._latch_hardware_lockout(
                "MQTT disconnect while motion state unconfirmed"
            )
        mqtt_connected.clear()
        mqtt_publish_confirmed.clear()
        mqtt_subscription_mid = None
        mqtt_connection_generation += 1
    if rc == 0:
        print(f"[MQTT] 브로커 연결 성공: {MQTT_BROKER}:{MQTT_PORT}")
        try:
            result = client.subscribe(MQTT_TOPIC_COMMANDS, qos=1)
            result_code = result[0] if isinstance(result, tuple) else result
            mid = result[1] if isinstance(result, tuple) and len(result) > 1 else None
        except Exception as exc:
            robot_motion.set_command("STOP")
            print(f"[MQTT] command 구독 요청 실패: {exc}")
            return
        if result_code != mqtt.MQTT_ERR_SUCCESS or mid is None:
            robot_motion.set_command("STOP")
            print(f"[MQTT] command 구독 요청 거부: rc={result_code}")
            return
        mqtt_subscription_mid = mid
        print(f"[MQTT] Command SUBACK 대기: {MQTT_TOPIC_COMMANDS} mid={mid}")
    else:
        robot_motion.set_command("STOP")
        print(f"[MQTT] 브로커 연결 실패: rc={rc}, broker={MQTT_BROKER}:{MQTT_PORT}")


def _suback_failed(granted_qos):
    if not granted_qos:
        return True
    for reason in granted_qos:
        try:
            if int(reason) >= 128:
                return True
        except (TypeError, ValueError):
            if bool(getattr(reason, "is_failure", True)):
                return True
    return False


def on_subscribe(client, userdata, mid, granted_qos, *extra):
    global mqtt_subscription_mid, mqtt_connection_generation
    if mqtt_subscription_mid is None or mid != mqtt_subscription_mid:
        print(f"[MQTT] 예상하지 않은 SUBACK 무시: mid={mid}")
        return
    mqtt_subscription_mid = None
    if _suback_failed(granted_qos):
        mqtt_connected.clear()
        robot_motion.set_command("STOP")
        print(f"[MQTT] command SUBACK 거부: qos={granted_qos}")
        return

    with mqtt_transition_lock:
        mqtt_connected.set()
        mqtt_connection_generation += 1
    print(f"[MQTT] Command subscribe 승인: {MQTT_TOPIC_COMMANDS}")
    lockout_reason = hardware_supervisor.hardware_lockout_reason
    if lockout_reason is not None:
        publish_robot_status("ERROR", lockout_reason)
    elif robot_motion.is_hardware_ready():
        publish_robot_status("ONLINE")
    else:
        publish_robot_status("ERROR", "Arduino 연결 대기 중")


def on_disconnect(client, userdata, disconnect_flags, rc=None, properties=None):
    global mqtt_subscription_mid, mqtt_connection_generation
    if rc is None:  # Backward-compatible direct calls in operational tooling.
        rc = disconnect_flags
    with mqtt_transition_lock:
        mqtt_connected.clear()
        mqtt_publish_confirmed.clear()
        mqtt_subscription_mid = None
        mqtt_connection_generation += 1
        puback_tracker.fail_pending("MQTT_DISCONNECTED")
        command_puback_tracker.fail_pending("MQTT_DISCONNECTED")
        terminal_result_reservations.clear()
        robot_motion.set_command("STOP")
    print(f"[MQTT] 브로커 연결 끊김: rc={rc}")


def on_mqtt_log(client, userdata, level, message):
    if level in (mqtt.MQTT_LOG_ERR, mqtt.MQTT_LOG_WARNING):
        print(f"[MQTT] Paho transport 오류: {message}", flush=True)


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
        # A retained delivery is a broker snapshot from an earlier publisher,
        # never a live operator heartbeat, even when its timestamp is recent.
        if getattr(msg, "retain", False):
            publish_command_result(
                rejection_context, "FAILED", "RETAINED_COMMAND", cache=False
            )
            print("[MQTT] retained 제어 명령 거부")
            return
        cached = command_result_cache.get(command_id) if command_id else None
        if cached is not None:
            cached_context = {
                "commandId": cached["commandId"],
                "issuedAt": cached["issuedAt"],
                "gait": cached["gait"],
            }
            if (cached_context["issuedAt"] == issued_at
                    and cached_context["gait"] == normalized_command):
                print(f"[MQTT] QoS 중복 명령 결과 재전송: {command_id}")
                publish_command_result(
                    cached_context, cached["status"], cached["reason"], cache=False
                )
            else:
                print(f"[MQTT] commandId 충돌 거부: {command_id}")
                publish_command_result(
                    rejection_context,
                    "FAILED",
                    "COMMAND_ID_CONFLICT",
                    cache=False,
                )
            return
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
        context = {
            "commandId": envelope["commandId"] or f"legacy-{issued_at}",
            "issuedAt": issued_at,
            "gait": normalized_command,
        }
        # A non-STOP command may move only after its RECEIVED publish and one
        # terminal-result tracking slot are both admitted. This prevents a
        # live heartbeat from outlasting command-result backpressure.
        if normalized_command != "STOP":
            with mqtt_transition_lock:
                admitted_generation = mqtt_connection_generation
                if not mqtt_connected.is_set():
                    robot_motion.set_command("STOP")
                    return
                terminal_reservation = command_puback_tracker.reserve()
                if terminal_reservation is None:
                    robot_motion.set_command("STOP")
                    print("[MQTT] command-result 용량 부족: 이동 명령 fail-closed 거부")
                    return
                terminal_result_reservations.put(context, terminal_reservation)
                if not hardware_supervisor.arm_motion_guard(context):
                    terminal_result_reservations.cancel(
                        context, command_puback_tracker
                    )
                    robot_motion.set_command("STOP")
                    print("[MQTT] host motion guard 영속화 실패: 이동 명령 거부")
                    return
                if not publish_command_result(context, "RECEIVED", None):
                    terminal_result_reservations.cancel(
                        context, command_puback_tracker
                    )
                    robot_motion.set_command("STOP")
                    # set_command(STOP) is asynchronous while a gait is active.
                    # Keep the durable guard until the STOP frame callback proves
                    # the physical state, unless STOP was already applied.
                    if not robot_motion.is_motion_state_unconfirmed():
                        hardware_supervisor.clear_motion_guard_if_stopped()
                    print("[MQTT] RECEIVED 제출 실패: 이동 명령 fail-closed 거부")
                    return
                if not mqtt_connected.is_set() \
                        or mqtt_connection_generation != admitted_generation:
                    publish_command_result(
                        context, "FAILED", "MQTT_CONNECTION_EPOCH_CHANGED"
                    )
                    print("[MQTT] RECEIVED 뒤 연결 epoch 변경: 이동 명령 거부")
                    return
                last_command_issued_at = issued_at
                accepted = robot_motion.set_command(normalized_command, context)
            if not accepted:
                publish_command_result(context, "FAILED", "ARDUINO_NOT_READY")
            elif robot_motion.is_command_applied(normalized_command):
                publish_command_result(context, "APPLIED")
            return

        # STOP remains physical-priority even when result reporting is under
        # pressure; the backend independently remains inhibited on timeout.
        # Register the ordering barrier before waking the gait worker: an
        # already-near-neutral STOP can finish before set_command returns.
        command_result_publish_gate.begin_received(context)
        with mqtt_transition_lock:
            last_command_issued_at = issued_at
            accepted = robot_motion.set_command(normalized_command, context)
        if not accepted:
            # Rejection has no RECEIVED stage; allow its standalone FAILED.
            command_result_publish_gate.finish_received(context, True)
        publish_command_result(
            context,
            "RECEIVED" if accepted else "FAILED",
            None if accepted else "ARDUINO_NOT_READY",
        )
        if accepted and robot_motion.is_command_applied(normalized_command):
            hardware_supervisor.clear_motion_guard_if_stopped()
            publish_command_result(context, "APPLIED")

mqtt_client.will_set(
    MQTT_TOPIC_STATUS,
    payload='{"status":"OFFLINE"}',
    qos=1,
    retain=True,
)
mqtt_client.reconnect_delay_set(min_delay=1, max_delay=30)
mqtt_client.on_connect = on_connect
mqtt_client.on_subscribe = on_subscribe
mqtt_client.on_disconnect = on_disconnect
mqtt_client.on_message = on_message
mqtt_client.on_log = on_mqtt_log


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
        self.yolo_error = yolo_load_error
        self.yolo_inference_ms = None
        self.inference_reported = False
        self.last_frame_at = None
        self.person_present = False
        self.person_missing_frames = 0
        self.person_event = None
        self.last_alert_attempt_at = float("-inf")
        self.last_alert_success_at = float("-inf")
        self.alert_pending = False
        self.alert_attempt_token = 0
        self.alert_state_lock = threading.Lock()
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
        if CAMERA_BACKEND == "opencv":
            camera = cv2.VideoCapture(CAMERA_DEVICE, cv2.CAP_V4L2)
            if not camera.isOpened():
                camera.release()
                raise RuntimeError(f"Unable to open USB camera: {CAMERA_DEVICE}")
            camera.set(
                cv2.CAP_PROP_FOURCC,
                cv2.VideoWriter_fourcc(*"MJPG"),
            )
            camera.set(cv2.CAP_PROP_FRAME_WIDTH, CAMERA_WIDTH)
            camera.set(cv2.CAP_PROP_FRAME_HEIGHT, CAMERA_HEIGHT)
            camera.set(cv2.CAP_PROP_FPS, CAMERA_FPS)
            camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        else:
            camera_class = Picamera2
            if camera_class is None:
                from picamera2 import Picamera2 as camera_class

            camera = camera_class()
            # Picamera2 RGB888 arrays are BGR byte order for OpenCV/Ultralytics.
            config = camera.create_video_configuration(main={
                "size": (CAMERA_WIDTH, CAMERA_HEIGHT),
                "format": "RGB888",
            })
            camera.configure(config)
            camera.start()
        self.camera = camera
        self.camera_ready = True
        device = CAMERA_DEVICE if CAMERA_BACKEND == "opencv" else "libcamera"
        print(f"[Video] camera ready: backend={CAMERA_BACKEND} device={device}")

    def _close_camera(self):
        camera = self.camera
        self.camera = None
        self.camera_ready = False
        if camera is not None:
            try:
                if CAMERA_BACKEND == "opencv":
                    camera.release()
                else:
                    camera.stop()
            except Exception as exc:
                print(f"[Video] camera stop failed: {exc}")
            if CAMERA_BACKEND != "opencv":
                try:
                    camera.close()
                except Exception as exc:
                    print(f"[Video] camera close failed: {exc}")

    def _capture_loop(self):
        try:
            self._capture_frames()
        finally:
            self._close_camera()
            if YOLO_BACKEND == "hailo" and model is not None:
                model.close()

    def _infer_people(self, frame):
        if YOLO_BACKEND == "hailo":
            return model.infer(frame, confidence=YOLO_CONFIDENCE)
        result = model(frame, imgsz=YOLO_IMAGE_SIZE, conf=YOLO_CONFIDENCE,
                       classes=[0], device="cpu", verbose=False)[0]
        confidences = result.boxes.conf.tolist()
        classes = result.boxes.cls.tolist()
        boxes = result.boxes.xyxy.tolist()
        people = [(*boxes[i], confidences[i]) for i, class_id in enumerate(classes)
                  if int(class_id) == 0]
        return result.plot(), people

    def _capture_frames(self):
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
                started_at = time.monotonic()
                if CAMERA_BACKEND == "opencv":
                    captured, frame = self.camera.read()
                    if not captured or frame is None:
                        raise RuntimeError(
                            f"Unable to read USB camera frame: {CAMERA_DEVICE}"
                        )
                else:
                    frame = self.camera.capture_array()
                captured_at = int(time.time() * 1000)
                capture_position = (
                    robot_motion.position_snapshot() if self.yolo_enabled else None)
                if frame.ndim != 3 or frame.shape[2] != 3:
                    raise RuntimeError(f"예상하지 않은 카메라 프레임 형식: {frame.shape}")
                annotated_frame = frame
                detection = None
                inference_ms = None
                if self.yolo_enabled:
                    infer_started = time.monotonic()
                    annotated_frame, people = self._infer_people(frame)
                    inference_ms = (time.monotonic() - infer_started) * 1000
                    if people:
                        x1, y1, x2, y2, confidence = max(people, key=lambda box: box[4])
                        height, width = frame.shape[:2]
                        x1 = max(0.0, min(float(x1), float(width)))
                        y1 = max(0.0, min(float(y1), float(height)))
                        x2 = max(x1, min(float(x2), float(width)))
                        y2 = max(y1, min(float(y2), float(height)))
                        detection = {
                            "timestamp": captured_at,
                            "position": capture_position,
                            "frameWidth": width,
                            "frameHeight": height,
                            "boundingBox": {
                                "x": x1, "y": y1,
                                "width": x2 - x1, "height": y2 - y1,
                            },
                            "confidence": confidence,
                        }
                encoded, buffer = cv2.imencode(
                    '.jpg', annotated_frame,
                    [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY],
                )
                if not encoded:
                    raise RuntimeError("JPEG 인코딩 실패")
                with self.condition:
                    self.latest_frame = buffer.tobytes()
                    self.last_frame_at = time.monotonic()
                    self.yolo_error = None
                    self.yolo_inference_ms = inference_ms
                    self.frame_id += 1
                    self.condition.notify_all()
                if self.yolo_enabled:
                    if not self.inference_reported:
                        print(f"[Video] YOLO first frame: backend={YOLO_BACKEND} "
                              f"processing_ms={inference_ms:.1f} persons={len(people)}", flush=True)
                        self.inference_reported = True
                    # Inference on an old capture must not create a fresh alert.
                    if detection and time.time() * 1000 - captured_at > 5000:
                        detection = None
                    self._update_person_detection(
                        detection["confidence"] if detection else None,
                        detection=detection,
                    )
                remaining = 1 / YOLO_MAX_FPS - (time.monotonic() - started_at)
                if remaining > 0:
                    time.sleep(remaining)
            except Exception as exc:
                with self.condition:
                    self.latest_frame = None
                    self.last_frame_at = None
                    self.yolo_error = str(exc)[:200]
                    self.yolo_inference_ms = None
                    self.condition.notify_all()
                self._close_camera()
                print(f"[Video] 프레임/YOLO 처리 실패, 카메라 재연결 예정: {exc}")
                time.sleep(1.0)

    def _update_person_detection(self, confidence, detection=None):
        if confidence is not None:
            now = time.monotonic()
            with self.alert_state_lock:
                self.person_missing_frames = 0
                if self.person_present or self.alert_pending:
                    return
                if not should_attempt_person_alert(
                        now,
                        self.last_alert_success_at,
                        self.last_alert_attempt_at,
                        PERSON_ALERT_COOLDOWN_SEC,
                        PERSON_ALERT_RETRY_SEC):
                    return
                if self.person_event is None:
                    self.person_event = dict(detection or {})
                    self.person_event["eventId"] = (
                        self.person_event.get("eventId")
                        or f"{ROBOT_ID}:{uuid.uuid4().hex}"
                    )
                event = self.person_event
                self.last_alert_attempt_at = now
                self.alert_attempt_token += 1
                attempt_token = self.alert_attempt_token
                self.alert_pending = True

            callback = lambda confirmed, reason, token=attempt_token: (
                self._complete_person_alert(token, confirmed, reason))
            submitted = publish_person_alert(
                confidence, callback, detection=event)
            if not submitted:
                self._complete_person_alert(
                    attempt_token, False, "PUBLISH_SUBMISSION_FAILED"
                )
            return

        with self.alert_state_lock:
            if self.person_event is not None and not self.alert_pending:
                self.person_missing_frames += 1
                if self.person_missing_frames >= 15:
                    self.person_present = False
                    self.person_event = None
                    self.person_missing_frames = 0

    def _complete_person_alert(self, attempt_token, confirmed, reason=None):
        with self.alert_state_lock:
            if attempt_token != self.alert_attempt_token or not self.alert_pending:
                return
            self.alert_pending = False
            if confirmed:
                self.last_alert_success_at = time.monotonic()
                self.person_present = True
        if not confirmed:
            print(f"[Video] 사람 탐지 alert 확인 실패, 재시도 예정: {reason}")

    def generate(self):
        last_frame_id = -1
        try:
            while True:
                with self.condition:
                    if not self.condition.wait_for(
                        lambda: self.latest_frame is not None
                        and self.frame_id != last_frame_id,
                        timeout=5.0,
                    ):
                        return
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
    if ENABLE_YOLO and model is None:
        abort(503)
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
    camera_ready = bool(video_stream.camera_ready)
    video_worker = bool(video_stream.running)
    arduino_ready = bool(robot_motion.is_hardware_ready())
    mqtt_ready = mqtt_connected.is_set()
    mqtt_publish_ready = mqtt_publish_confirmed.is_set()
    video_fresh = (video_stream.last_frame_at is not None
                   and time.monotonic() - video_stream.last_frame_at <= 5.0)
    healthy = (camera_ready and video_worker and video_fresh and arduino_ready
               and mqtt_ready and mqtt_publish_ready
               and (not ENABLE_YOLO or (
                   video_stream.yolo_enabled and video_stream.yolo_error is None)))
    return {
        "status": "ok" if healthy else "degraded",
        "camera": camera_ready,
        "cameraBackend": CAMERA_BACKEND,
        "arduino": arduino_ready,
        "mqtt": mqtt_ready,
        "mqttPublishConfirmed": mqtt_publish_ready,
        "videoWorker": video_worker,
        "videoFresh": video_fresh,
        "yolo": video_stream.yolo_enabled,
        "yoloBackend": YOLO_BACKEND if ENABLE_YOLO else "disabled",
        "yoloInferenceMs": video_stream.yolo_inference_ms,
        "yoloError": video_stream.yolo_error,
    }


if __name__ == "__main__":
    if not ENABLE_YOLO or model is not None:
        video_stream.start()
    hardware_supervisor.start()
    start_mqtt_client()
    print("Flask 서버 실행 중...")
    app.run(host='0.0.0.0', port=5000, threaded=True)
