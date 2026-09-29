"""
gait.py - Tripod/Ripple/Wave 보행 + 벡터 이동 + Arduino 시리얼
===================================================================

Tripod Gait 구조
─────────────────
한 번에 3개의 다리가 지면을 지지(Stance)하고,
나머지 3개가 공중에서 이동(Swing)한다.

  Group A (홀수 틱): LF(0), RM(4), LR(2) → Swing
  Group B (짝수 틱): RF(3), LM(1), RR(5) → Swing

  ┌─────┬──────────┬──────────┐
  │ 위상 │  Group A  │  Group B  │
  ├─────┼──────────┼──────────┤
  │  1  │  SWING   │  STANCE  │
  │  2  │  STANCE  │  SWING   │
  └─────┴──────────┴──────────┘

Ripple은 2개씩, Wave는 1개씩 들어 각각 4개/5개 지지다리를 유지한다.
`MOVE_VECTOR:x,y`는 같은 위상 계산에 X/Y 발끝 목표를 적용한다.

시리얼 통신 포맷 (라즈베리파이 → 아두이노)
───────────────────────────────────────────
  한 프레임 = JSON 한 줄
  {"seq":1,"L":[[c,f,t],[c,f,t],[c,f,t]],"R":[[c,f,t],[c,f,t],[c,f,t]]}\n

  L 인덱스: LF, LM, LR / R 인덱스: RF, RM, RR
  각 다리: coxa, femur, tibia 순
  각도 단위: 도(°), 소수점 1자리
  coxa는 다리별 기본 방향각 대비 상대각으로 전송

다리 번호(기존 배선 식별자이며 카메라 기준으로 재명명하지 않음):
  0: LF (Left Front)    3: RF (Right Front)
  1: LM (Left Middle)   4: RM (Right Middle)
  2: LR (Left Rear)     5: RR (Right Rear)
"""

from __future__ import annotations

import argparse
import time
import math
import json
import os
import re
import threading
from glob import glob

try:
    import serial
except ImportError:
    serial = None

if __package__:
    # pylint: disable-next=relative-beyond-top-level
    from .IK import solve_all
    from .posture import (
        PostureCompensator,
        PostureCorrection,
        PostureDiagnosticSnapshot,
        PostureDiagnostics,
        posture_diagnostics,
    )
else:
    from IK import solve_all
    from posture import (
        PostureCompensator,
        PostureCorrection,
        PostureDiagnosticSnapshot,
        PostureDiagnostics,
        posture_diagnostics,
    )

# ─── 시리얼 설정 ──────────────────────────────────────────────────────────────
SERIAL_BAUD  = 115200
SERIAL_TIMEOUT = 1.0
SERIAL_WRITE_TIMEOUT = 0.25
HANDSHAKE_MAX_LINE_BYTES = 128


def _strict_env_bool(name: str, default: bool) -> bool:
    value = os.getenv(name)
    if value is None:
        return default
    normalized = value.strip().lower()
    if normalized in ("1", "true", "yes", "on"):
        return True
    if normalized in ("0", "false", "no", "off"):
        return False
    raise ValueError(f"{name} must be true or false")


def _bounded_env_float(name: str, default: float,
                       minimum: float, maximum: float) -> float:
    raw = os.getenv(name)
    try:
        value = default if raw is None else float(raw)
    except ValueError as exc:
        raise ValueError(f"{name} must be a number") from exc
    if not math.isfinite(value) or not minimum <= value <= maximum:
        raise ValueError(f"{name} must be between {minimum} and {maximum}")
    return value


def validate_imu_posture_configuration(
        imu_enabled: bool, posture_enabled: bool) -> None:
    if posture_enabled and not imu_enabled:
        raise ValueError(
            "ARES_POSTURE_ENABLED=true requires ARES_ENABLE_IMU=true"
        )


ENABLE_IMU = _strict_env_bool("ARES_ENABLE_IMU", True)
POSTURE_ENABLED = _strict_env_bool("ARES_POSTURE_ENABLED", True)
validate_imu_posture_configuration(ENABLE_IMU, POSTURE_ENABLED)

# ─── 보행 파라미터 ────────────────────────────────────────────────────────────
STEP_LENGTH  = 40.0    # Antdroid 기본 step=20의 rear↔front 전체 거리 (mm)
STEP_HEIGHT  = 25.0    # 저속 실물 보행용 발 들기 높이(mm): 부하·본체 흔들림 완화
BODY_HEIGHT  = 110.0   # Antdroid Configuration.h의 FootHeight 절댓값 (mm)
FOOT_DISTANCE = 120.0  # Antdroid Configuration.h의 FootDistance (mm)
# 실제 ARES는 카메라 장착면이 기존 Antdroid 플래너의 -X 방향에 있다.
# 다리/채널 이름은 배선 호환성을 위해 유지하되 사용자 명령의 전방은 항상 카메라 쪽이다.
CAMERA_FORWARD_DIRECTION = -1.0
CAMERA_BACKWARD_DIRECTION = 1.0
# SAFE preserves the physical-test timing shared with ARES.ino. NORMAL is an
# opt-in field profile that remains below main.ino's 240 deg/s hard limit; it
# must be accepted on a body support before loaded operation.
GAIT_PROFILE = os.getenv("ARES_GAIT_PROFILE", "SAFE").strip().upper()
GAIT_PROFILE_SETTINGS = {
    "SAFE": (18, 0.080),
    "NORMAL": (12, 0.060),
}
if GAIT_PROFILE not in GAIT_PROFILE_SETTINGS:
    raise ValueError("ARES_GAIT_PROFILE must be SAFE or NORMAL")
STEPS, FRAME_HOLD_AFTER_ACK_SEC = GAIT_PROFILE_SETTINGS[GAIT_PROFILE]
# Backward-compatible name used by the Webots controller as its frame period.
GAIT_SPEED   = FRAME_HOLD_AFTER_ACK_SEC
STAND_STEPS  = 18      # 현재 자세에서 중립 자세까지의 보간 프레임 수
TURN_ANGLE_DEG = 10.0  # 한 회전 사이클의 발끝 목표 각도
MAX_JOINT_SPEED_DEG_S = 240.0
# Pi 4B camera/MQTT scheduling and an in-progress UART telemetry record can
# delay delivery of an otherwise valid ACK. Keep the limit below the Mega's
# 1 s motion watchdog so a missing ACK still fails closed before its lease.
FRAME_ACK_TIMEOUT = _bounded_env_float(
    "ARES_FRAME_ACK_TIMEOUT_SEC", 0.75, 0.25, 0.90
)
# A retry must finish before main.ino's 1 s motion watchdog can latch.  The
# deadline is measured from the first host write, so USB/UART transmission and
# Arduino parsing time are included conservatively.
FRAME_RETRY_DEADLINE_SEC = 0.95
FRAME_ACK_ATTEMPT_TIMEOUT_SEC = min(0.20, FRAME_ACK_TIMEOUT)
FRAME_MAX_RETRIES = 4
FRAME_RETRYABLE_REASONS = frozenset({
    "ACK_TIMEOUT", "BAD_SHAPE", "ANGLE_RANGE", "CHECKSUM",
})

COXA_CMD_MIN, COXA_CMD_MAX = -45.0, 45.0
LEFT_FEMUR_CMD_MIN, LEFT_FEMUR_CMD_MAX = -100.0, 10.0
RIGHT_FEMUR_CMD_MIN, RIGHT_FEMUR_CMD_MAX = -10.0, 100.0
TIBIA_CMD_MIN, TIBIA_CMD_MAX = -85.0, 85.0

# ─── 다리 그룹 (Tripod Gait) ─────────────────────────────────────────────────
GROUP_A = [0, 4, 2]   # LF, RM, LR
GROUP_B = [3, 1, 5]   # RF, LM, RR
RIPPLE_GROUPS = ((0, 5), (1, 3), (2, 4))
WAVE_GROUPS = ((0,), (5,), (1,), (3,), (2,), (4,))
GAIT_PHASE_GROUPS = {
    "TRIPOD": (tuple(GROUP_A), tuple(GROUP_B)),
    "RIPPLE": RIPPLE_GROUPS,
    "WAVE": WAVE_GROUPS,
}
DEFAULT_GAIT_MODE = os.getenv("ARES_GAIT_MODE", "TRIPOD").strip().upper()
if DEFAULT_GAIT_MODE not in GAIT_PHASE_GROUPS:
    raise ValueError("ARES_GAIT_MODE must be TRIPOD, RIPPLE, or WAVE")

MOVE_VECTOR_PATTERN = re.compile(
    r"^MOVE_VECTOR:([+-]?(?:\d+(?:\.\d*)?|\.\d+)),"
    r"([+-]?(?:\d+(?:\.\d*)?|\.\d+))$"
)

# ─── 각 다리 Coxa 관절의 몸체 부착 위치 & 기본 방향각 (도) ──────────────────
# (body_x, body_y): 몸체 중심 기준 Coxa 위치 (mm)
# default_angle   : 기존 플래너 +X 기준 방향(0°=카메라 반대쪽, 180°=카메라 쪽)
LEG_CONFIG = [
    # idx  이름   body_x   body_y  default_angle
    (  0,  "LF",   78.0,   55.0,    45.0  ),
    (  1,  "LM",    0.0,   78.0,    90.0  ),
    (  2,  "LR",  -78.0,   55.0,   135.0  ),
    (  3,  "RF",   78.0,  -55.0,   -45.0  ),
    (  4,  "RM",    0.0,  -78.0,   -90.0  ),
    (  5,  "RR",  -78.0,  -55.0,  -135.0  ),
]

# ─── 유틸: 중립 발끝 좌표 계산 ───────────────────────────────────────────────

def neutral_foot(leg_idx: int) -> tuple[float, float, float]:
    """다리별 중립 발끝 위치 (Coxa 관절 기준 좌표)"""
    _, _, _, _, angle_deg = LEG_CONFIG[leg_idx]
    angle_rad = math.radians(angle_deg)
    reach = FOOT_DISTANCE
    x = reach * math.cos(angle_rad)
    y = reach * math.sin(angle_rad)
    z = -BODY_HEIGHT
    return x, y, z


# ─── Swing 궤적: 들어올림 → 전진 → 내려놓기 ─────────────────────────────────

def minimum_jerk_progress(t: float) -> float:
    """위치·속도·가속도가 구간 경계에서 연속인 최소-jer크 보간."""
    t = max(0.0, min(1.0, t))
    return t * t * t * (10.0 + t * (-15.0 + 6.0 * t))


def smooth_progress(t: float) -> float:
    """기존 공개 함수명으로 최소-jer크 보간을 제공한다."""
    return minimum_jerk_progress(t)

def swing_trajectory(start: tuple, end: tuple, t: float) \
        -> tuple[float, float, float]:
    """
    수평 최소-jer크 이동과 C2 연속 수직 아치를 한 구간에서 함께 계산한다.

    기존 두 구간 transfer 궤적은 발이 꼭대기에서 속도 0으로 멈춘 뒤 다시
    출발해 실물에서 계단식으로 보였다. 64*t^3*(1-t)^3 아치는 시작·착지의
    속도와 가속도가 모두 0이면서 꼭대기에서도 수평 이동을 계속한다.
    """
    t = max(0.0, min(1.0, t))
    progress = smooth_progress(t)
    clearance_z = max(start[2], end[2], -BODY_HEIGHT + STEP_HEIGHT)
    base_z = start[2] + (end[2] - start[2]) * progress
    midpoint_z = (start[2] + end[2]) * 0.5
    lift_height = max(0.0, clearance_z - midpoint_z)
    lift = lift_height * 64.0 * t ** 3 * (1.0 - t) ** 3
    return (
        start[0] + (end[0] - start[0]) * progress,
        start[1] + (end[1] - start[1]) * progress,
        base_z + lift,
    )


# ─── Stance 궤적: 지면 밀기 ─────────────────────────────────────────────────

def stance_trajectory(start: tuple, end: tuple, t: float) \
        -> tuple[float, float, float]:
    """
    t ∈ [0, 1]: 발이 지면에 닿은 상태로 시작점에서 끝점까지 이동
    """
    progress = smooth_progress(t)
    x = start[0] + (end[0] - start[0]) * progress
    y = start[1] + (end[1] - start[1]) * progress
    z = start[2] + (end[2] - start[2]) * progress
    return x, y, z


def support_trajectory(start: tuple, end: tuple, t: float) \
        -> tuple[float, float, float]:
    """전체 반주기 동안 지지발이 일정한 최소-jer크 진행률로 바닥을 민다."""
    return stance_trajectory(start, end, t)


def forward_swing_target(leg_idx: int, direction: float) -> tuple[float, float, float]:
    """플래너 X축 swing 목표. 실제 카메라 전진은 음의 direction이다."""
    nx, ny, nz = neutral_foot(leg_idx)
    return nx + direction * STEP_LENGTH * 0.5, ny, nz


def forward_stance_target(leg_idx: int, direction: float) -> tuple[float, float, float]:
    """플래너 X축 stance 목표. 지면을 밀기 위해 swing과 반대로 이동."""
    nx, ny, nz = neutral_foot(leg_idx)
    return nx - direction * STEP_LENGTH * 0.5, ny, nz


def validate_motion_vector(x: float, y: float) -> tuple[float, float]:
    """Validate a normalized planner vector without silently changing intent."""
    x = float(x)
    y = float(y)
    magnitude = math.hypot(x, y)
    if not math.isfinite(magnitude) or magnitude < 0.05 or magnitude > 1.000001:
        raise ValueError("motion vector magnitude must be in [0.05, 1.0]")
    return x, y


def canonical_vector_command(x: float, y: float) -> str:
    x, y = validate_motion_vector(x, y)
    # Keep the three-decimal wire vector inside the same bounds as its source.
    # Independent rounding can otherwise cross either circular boundary.
    milli = [int(math.copysign(math.floor(abs(value) * 1000 + 0.5), value))
             for value in (x, y)]
    squared = sum(value * value for value in milli)
    while squared < 2500 or squared > 1_000_000:
        axis = 0 if abs(milli[0]) >= abs(milli[1]) else 1
        direction = 1 if milli[axis] >= 0 else -1
        milli[axis] += direction if squared < 2500 else -direction
        squared = sum(value * value for value in milli)
    return f"MOVE_VECTOR:{milli[0] / 1000:.3f},{milli[1] / 1000:.3f}"


def parse_vector_command(command: str) -> tuple[float, float] | None:
    match = MOVE_VECTOR_PATTERN.fullmatch(str(command).strip().upper())
    if match is None:
        return None
    try:
        return validate_motion_vector(float(match.group(1)), float(match.group(2)))
    except ValueError:
        return None


def rotated_foot_target(leg_idx: int, angle_deg: float) \
        -> tuple[float, float, float]:
    """몸 중심 기준 회전 행렬로 다리의 발끝 목표를 계산한다."""
    _, _, body_x, body_y, _ = LEG_CONFIG[leg_idx]
    foot_x, foot_y, foot_z = neutral_foot(leg_idx)
    absolute_x = body_x + foot_x
    absolute_y = body_y + foot_y
    angle = math.radians(angle_deg)
    rotated_x = math.cos(angle) * absolute_x - math.sin(angle) * absolute_y
    rotated_y = math.sin(angle) * absolute_x + math.cos(angle) * absolute_y
    return rotated_x - body_x, rotated_y - body_y, foot_z


# ─── 시리얼 연결 ─────────────────────────────────────────────────────────────

def find_serial_port() -> str:
    configured_port = os.getenv("ARES_SERIAL_PORT")
    if configured_port:
        if not os.path.exists(configured_port):
            raise RuntimeError(f"설정된 시리얼 포트가 없습니다: {configured_port}")
        return configured_port

    candidates = sorted(
        glob("/dev/serial/by-id/*")
        + glob("/dev/ttyACM*")
        + glob("/dev/ttyUSB*")
    )
    if not candidates:
        raise RuntimeError(
            "Arduino 시리얼 포트를 찾지 못했습니다. "
            "USB 연결과 /dev/ttyACM* 또는 /dev/ttyUSB*를 확인하세요."
        )
    return candidates[0]


def connect_serial(enable_imu: bool = ENABLE_IMU) -> serial.Serial:
    validate_imu_posture_configuration(enable_imu, POSTURE_ENABLED)
    if serial is None:
        raise RuntimeError("pyserial이 설치되어 있지 않습니다. `pip install pyserial` 후 다시 실행하세요.")

    serial_port = find_serial_port()
    print(f"[Serial] 포트 {serial_port} 연결 중...")
    try:
        ser = serial.Serial(
            serial_port,
            SERIAL_BAUD,
            timeout=SERIAL_TIMEOUT,
            write_timeout=SERIAL_WRITE_TIMEOUT,
            exclusive=True,
        )
    except PermissionError as exc:
        raise RuntimeError(
            f"시리얼 포트 권한이 없습니다: {serial_port}. "
            "사용자를 dialout 그룹에 추가해야 합니다."
        ) from exc
    except serial.SerialException as exc:
        raise RuntimeError(
            f"시리얼 포트를 열 수 없습니다: {serial_port}. "
            "Arduino IDE 시리얼 모니터 등 다른 프로그램의 점유를 확인하세요."
        ) from exc
    try:
        time.sleep(2.0)   # 포트를 열 때 발생하는 Arduino 리셋 대기
        perform_handshake(ser, enable_imu=enable_imu)
        print("[Serial] 연결 완료, 센서 스트림 대기")
        return ser
    except Exception:
        ser.close()
        raise


def perform_handshake(
        ser: serial.Serial, timeout: float = 5.0,
        enable_imu: bool = ENABLE_IMU) -> None:
    """Arduino/main/main.ino의 HELLO 핸드셰이크를 완료한다."""
    # NTP 보정처럼 시스템 벽시계가 바뀌어도 타임아웃은 일정해야 한다.
    deadline = time.monotonic() + timeout
    request = b"HELLO\n" if enable_imu else b"HELLO:IMU_OFF\n"
    expected_ack = "ACK:HELLO" if enable_imu else "ACK:HELLO:IMU_OFF"
    partial_line = bytearray()
    discard_until_newline = False
    imu_warmup_reported = False
    if hasattr(ser, "reset_input_buffer"):
        ser.reset_input_buffer()

    while time.monotonic() < deadline:
        ser.write(request)
        ser.flush()

        read_until = min(deadline, time.monotonic() + 0.5)
        while time.monotonic() < read_until:
            raw = ser.readline()
            if not raw:
                continue

            complete_lines = []
            for byte in raw:
                if byte == ord("\n"):
                    if discard_until_newline:
                        discard_until_newline = False
                        partial_line.clear()
                        continue
                    complete_lines.append(
                        partial_line.decode("utf-8", errors="ignore").strip()
                    )
                    partial_line.clear()
                elif byte == ord("\r"):
                    continue
                elif not discard_until_newline:
                    if len(partial_line) >= HANDSHAKE_MAX_LINE_BYTES:
                        partial_line.clear()
                        discard_until_newline = True
                    else:
                        partial_line.append(byte)

            for line in complete_lines:
                if line == expected_ack:
                    return
                if line.startswith("ACK:HELLO"):
                    raise RuntimeError(
                        "Arduino HELLO 응답 모드 불일치: "
                        f"expected={expected_ack}, received={line}"
                    )
                if line.startswith("NACK:HELLO:"):
                    reason = line[len("NACK:HELLO:"):] or "UNKNOWN"
                    if enable_imu and reason == "IMU_WARMING_UP":
                        if not imu_warmup_reported:
                            print("[Serial] IMU 초기 안정화 중, PCA 재검증 후 재시도")
                            imu_warmup_reported = True
                        continue
                    if reason == "CALIBRATION_REQUIRED":
                        raise RuntimeError(
                            "Arduino HELLO 거부: CALIBRATION_REQUIRED — "
                            "받침대에서 ARES 보정값을 저장한 뒤 다시 시작하세요."
                        )
                    raise RuntimeError(f"Arduino HELLO 거부: {reason}")
                if not enable_imu and line.startswith("NACK:"):
                    reason = line[len("NACK:"):] or "UNKNOWN"
                    raise RuntimeError(
                        f"Arduino IMU_OFF 핸드셰이크 거부: {reason}"
                    )

    raise RuntimeError("Arduino HELLO 핸드셰이크 실패")


class FrameAckTracker:
    """Arduino의 ACK/NACK를 프레임 sequence와 연결한다."""

    def __init__(self) -> None:
        self._condition = threading.Condition()
        self._results: dict[int, tuple[bool, str | None]] = {}
        self._enabled = False
        self._generation = 0

    def enable(self) -> int:
        with self._condition:
            # Arduino가 리셋되면 sequence가 1로 돌아가므로 수신기와
            # 대기자 모두가 같은 연결 세대를 제시해야 한다.
            self._generation += 1
            self._results.clear()
            self._enabled = True
            self._condition.notify_all()
            return self._generation

    def disable(self, generation: int | None = None) -> None:
        with self._condition:
            if generation is not None and generation != self._generation:
                return
            self._enabled = False
            self._generation += 1
            self._results.clear()
            self._condition.notify_all()

    def feed_line(self, line: str, generation: int | None = None) -> bool:
        parts = line.strip().split(":", 3)
        if len(parts) < 3 or parts[0] not in ("ACK", "NACK") \
                or parts[1] != "FRAME":
            return False
        try:
            sequence = int(parts[2])
        except ValueError:
            return False

        success = parts[0] == "ACK"
        reason = parts[3] if len(parts) == 4 else None
        with self._condition:
            if not self._enabled or (generation is not None
                                     and generation != self._generation):
                # 닫힌 연결의 수신 thread가 느리게 종료되며 넘긴
                # ACK를 다음 연결에 저장하지 않는다.
                return True
            self._results[sequence] = (success, reason)
            # 오래된 응답이 무한히 쌓이지 않도록 제한한다.
            while len(self._results) > 32:
                self._results.pop(next(iter(self._results)))
            self._condition.notify_all()
        return True

    def wait(self, sequence: int, timeout: float = FRAME_ACK_TIMEOUT) \
            -> tuple[bool, str | None]:
        return self.wait_for_generation(sequence, timeout, None)

    def wait_for_generation(
            self, sequence: int, timeout: float = FRAME_ACK_TIMEOUT,
            generation: int | None = None) -> tuple[bool, str | None]:
        deadline = time.monotonic() + timeout
        with self._condition:
            expected_generation = (
                self._generation if generation is None else generation
            )
            if not self._enabled:
                return False, "ACK_TRACKER_DISABLED"
            if expected_generation != self._generation:
                return False, "ACK_TRACKER_STALE_CONNECTION"
            while sequence not in self._results:
                if not self._enabled:
                    return False, "ACK_TRACKER_DISABLED"
                if expected_generation != self._generation:
                    return False, "ACK_TRACKER_STALE_CONNECTION"
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return False, "ACK_TIMEOUT"
                self._condition.wait(remaining)
            return self._results.pop(sequence)

    def waiter(self, generation: int):
        """Return an ACK waiter that cannot cross a serial reconnect."""
        return lambda sequence, timeout=FRAME_ACK_TIMEOUT: \
            self.wait_for_generation(sequence, timeout, generation)


class SerialLineReceiver:
    """단독 gait.py 실행 시 ACK와 상태 행을 읽는 백그라운드 수신기."""

    def __init__(self, ser: serial.Serial, ack_tracker: FrameAckTracker):
        self.ser = ser
        self.ack_tracker = ack_tracker
        self.running = False
        self.generation: int | None = None

    def start(self) -> int:
        self.running = True
        generation = self.ack_tracker.enable()
        self.generation = generation
        threading.Thread(target=self._run, daemon=True).start()
        return generation

    def stop(self) -> None:
        self.running = False
        self.ack_tracker.disable(self.generation)

    def _run(self) -> None:
        while self.running:
            raw = self.ser.readline()
            if not raw:
                continue
            line = raw.decode("ascii", errors="replace").strip()
            if line and not self.ack_tracker.feed_line(line, self.generation):
                print(f"[Serial RX] {line}")


def send_angles(ser: serial.Serial,
                angles: list[tuple[float, float, float] | None],
                sequence: int = 0) -> bool:
    """
    Arduino/main/main.ino가 파싱하는 JSON 형식으로 18개 각도를 전송한다.
    도달 불가 또는 안전 범위 밖인 프레임은 전송하지 않는다.
    """
    frame = build_angle_frame(angles, sequence)
    if frame is None:
        print("[Gait] IK 결과가 안전 범위를 벗어나 프레임 전송을 건너뜀")
        return False

    encoded = frame.encode("ascii")
    written = ser.write(encoded)
    if written is not None and written != len(encoded):
        raise RuntimeError(
            f"보행 프레임 시리얼 쓰기 불완전: {written}/{len(encoded)} bytes"
        )
    if os.getenv("ARES_SERIAL_DEBUG", "false").lower() in ("1", "true", "yes"):
        print(f"[Serial TX] {frame.rstrip()}")
    return True


def build_angle_frame(
        angles: list[tuple[float, float, float] | None],
        sequence: int = 0) -> str | None:
    """main.ino가 받는 18관절 JSON 한 줄을 만든다."""
    command_angles = to_servo_commands(angles)
    if command_angles is None:
        return None

    payload = json.dumps({
        "seq": sequence,
        "L": [command_angles[0], command_angles[1], command_angles[2]],
        "R": [command_angles[3], command_angles[4], command_angles[5]],
    }, separators=(",", ":"))
    checksum_input = payload[:-1]
    checksum = 2166136261
    for value in checksum_input.encode("ascii"):
        checksum ^= value
        checksum = (checksum * 16777619) & 0xFFFFFFFF
    return f'{checksum_input},"crc":{checksum}}}\n'


def to_servo_commands(angles: list[tuple[float, float, float] | None]) \
        -> list[list[float]] | None:
    if len(angles) != 6:
        return None

    command_angles = []
    for leg_idx, a in enumerate(angles):
        if a is None:
            return None

        coxa_abs, femur_geometry, tibia_geometry = a
        _, _, _, _, default_angle = LEG_CONFIG[leg_idx]
        # Antdroid antfirm/leg.cpp와 동일한 관절 부호 규칙이다.
        coxa = -normalize_degrees(coxa_abs - default_angle)
        if leg_idx < 3:  # LF, LM, LR
            femur = femur_geometry
            tibia = -(tibia_geometry + 90.0)
            femur_min, femur_max = LEFT_FEMUR_CMD_MIN, LEFT_FEMUR_CMD_MAX
        else:  # RF, RM, RR
            femur = -femur_geometry
            tibia = tibia_geometry + 90.0
            femur_min, femur_max = RIGHT_FEMUR_CMD_MIN, RIGHT_FEMUR_CMD_MAX

        if not (COXA_CMD_MIN <= coxa <= COXA_CMD_MAX):
            return None
        if not (femur_min <= femur <= femur_max):
            return None
        if not (TIBIA_CMD_MIN <= tibia <= TIBIA_CMD_MAX):
            return None

        command_angles.append([round(coxa, 1), round(femur, 1), round(tibia, 1)])

    return command_angles


def normalize_degrees(angle: float) -> float:
    if not math.isfinite(angle):
        return math.nan
    angle = math.fmod(angle, 360.0)
    if angle > 180.0:
        angle -= 360.0
    elif angle < -180.0:
        angle += 360.0
    return angle


# ─── Tripod Gait 메인 루프 ────────────────────────────────────────────────────

class TripodGait:
    def __init__(self, ser: serial.Serial, ack_waiter=None,
                 gait_mode: str = DEFAULT_GAIT_MODE):
        self.ser = ser
        self.ack_waiter = ack_waiter
        self.motion_applied_callback = None
        self.planner = TripodGaitPlanner(gait_mode=gait_mode)
        self.sequence = 1
        neutral_angles = solve_all([neutral_foot(i) for i in range(6)])
        self.last_commands = to_servo_commands(neutral_angles)
        self.active_action = "STOP"

    @property
    def foot_pos(self) -> list[tuple[float, float, float]]:
        return self.planner.foot_pos

    @foot_pos.setter
    def foot_pos(self, value: list[tuple[float, float, float]]) -> None:
        self.planner.foot_pos = value

    @property
    def posture_enabled(self) -> bool:
        return self.planner.posture_compensator.enabled

    def _send_frame(self, angles, stop_requested=None) -> bool:
        commands = to_servo_commands(angles)
        if commands is None:
            self.planner.invalidate_posture()
            raise RuntimeError("IK 프레임이 안전 범위를 벗어났습니다.")

        sequence = self.sequence
        self.sequence = (self.sequence + 1) & 0x7FFFFFFF
        first_write_at = time.monotonic()
        try:
            if not send_angles(self.ser, angles, sequence):
                raise RuntimeError("보행 프레임 직렬화에 실패했습니다.")
        except Exception:
            self.planner.invalidate_posture()
            raise

        if self.ack_waiter is not None:
            accepted = False
            reason = "ACK_TIMEOUT"
            retry_count = 0
            deadline = first_write_at + FRAME_RETRY_DEADLINE_SEC
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    reason = "ACK_TIMEOUT"
                    break
                try:
                    accepted, reason = self.ack_waiter(
                        sequence,
                        min(FRAME_ACK_ATTEMPT_TIMEOUT_SEC, remaining),
                    )
                except Exception:
                    self.planner.invalidate_posture()
                    raise
                if accepted or reason not in FRAME_RETRYABLE_REASONS \
                        or retry_count >= FRAME_MAX_RETRIES:
                    break
                if time.monotonic() >= deadline:
                    reason = "ACK_TIMEOUT"
                    break
                retry_count += 1
                print(
                    f"[Gait] 직렬 프레임 손상/ACK 유실 복구, "
                    f"동일 프레임 재전송: seq={sequence}, reason={reason}, "
                    f"retry={retry_count}/{FRAME_MAX_RETRIES}",
                    flush=True,
                )
                try:
                    if not send_angles(self.ser, angles, sequence):
                        raise RuntimeError("보행 프레임 재직렬화에 실패했습니다.")
                except Exception:
                    self.planner.invalidate_posture()
                    raise
            if not accepted:
                self.planner.invalidate_posture()
                raise RuntimeError(
                    f"Arduino 프레임 거부/응답 지연: seq={sequence}, reason={reason}"
                )
            # Only an Arduino ACK proves that all 18 validated targets reached
            # the hardware. Planning and serial write alone remain pending.
            self.planner.commit_posture()
        else:
            self.planner.invalidate_posture()

        # ACK means main.ino has validated and applied all 18 joints. A direct
        # serial path without an ACK waiter cannot prove hardware application,
        # so its diagnostic intentionally remains INVALID.
        hold_started_at = time.monotonic()

        max_delta = 0.0
        if self.last_commands is not None:
            max_delta = max(
                abs(commands[leg][joint] - self.last_commands[leg][joint])
                for leg in range(6)
                for joint in range(3)
            )
        frame_period = max(GAIT_SPEED, max_delta / MAX_JOINT_SPEED_DEG_S)
        self.last_commands = commands

        cancelled = False
        while time.monotonic() - hold_started_at < frame_period:
            if not cancelled and stop_requested is not None and stop_requested():
                # The current frame is already applied. Preserve its ACK hold
                # before allowing STOP/direction-change frames onto the wire;
                # cancelling the action must not accelerate serial/PWM pacing.
                cancelled = True
            time.sleep(0.002)
        return not cancelled

    def _run_frames(self, frame_factory, frame_count: int,
                    stop_requested=None) -> bool:
        for frame_index in range(frame_count):
            if stop_requested is not None and stop_requested():
                self.planner.abort_phase()
                return False
            _, angles = frame_factory()
            if not self._send_frame(angles, stop_requested):
                self.planner.abort_phase()
                return False
            # A movement command starts applying with its first acknowledged
            # motion frame. Neutral preparation uses _stand_frames instead,
            # so it cannot incorrectly acknowledge a new walking direction.
            if frame_index == 0 and self.ack_waiter is not None \
                    and callable(self.motion_applied_callback):
                self.motion_applied_callback()
        return True

    def step(self, direction: float = CAMERA_FORWARD_DIRECTION,
             stop_requested=None) -> bool:
        """
        한 Tripod 사이클 실행
        direction: -1.0=카메라 방향 전진, 1.0=후진
        """
        action = "WALK" if direction < 0.0 else "BACKWARD"
        if not self._prepare_action(action, stop_requested):
            return False
        self.active_action = action
        completed = self._run_frames(
            lambda: self.planner.next_frame(direction),
            self.planner.cycle_frame_count,
            stop_requested,
        )
        if completed:
            self.active_action = action
        return completed

    def move_vector(self, x: float, y: float, stop_requested=None) -> bool:
        """Move along an arbitrary normalized planner X/Y vector."""
        x, y = validate_motion_vector(x, y)
        action = canonical_vector_command(x, y)
        if not self._prepare_action(action, stop_requested):
            return False
        self.active_action = action
        completed = self._run_frames(
            lambda: self.planner.next_vector_frame(x, y),
            self.planner.cycle_frame_count,
            stop_requested,
        )
        if completed:
            self.active_action = action
        return completed

    def _prepare_action(self, action: str, stop_requested=None) -> bool:
        """반대 방향/회전 전환 전에 여섯 발을 안전한 기립 자세로 모은다."""
        if self.active_action in ("STOP", action):
            return True
        return self._stand_frames(stop_requested)

    def _stand_frames(self, stop_requested=None) -> bool:
        frames = iter(self.planner.stand_frames())
        while True:
            if stop_requested is not None and stop_requested():
                return False
            try:
                _, angles = next(frames)
            except StopIteration:
                break
            if not self._send_frame(angles, stop_requested):
                self.planner.abort_phase()
                return False
        self.active_action = "STOP"
        print("[Gait] 기립 자세 완료")
        return True

    def stand(self, stop_requested=None) -> bool:
        """들린 발을 먼저 착지시킨 뒤 여섯 발을 최소-jer크로 중립 정렬한다."""
        return self._stand_frames(stop_requested)

    def level_stand_once(self, stop_requested=None) -> bool:
        """Refresh one compensated neutral-stand frame while STOP is active."""
        if not self.posture_enabled:
            return False
        _, angles = self.planner.level_stand_frame()
        return self._send_frame(angles, stop_requested)

    def turn(self, clockwise: bool = True, stop_requested=None) -> bool:
        """몸 중심 회전 행렬을 사용하는 tripod 제자리 회전."""
        action = "TURN_RIGHT" if clockwise else "TURN_LEFT"
        if not self._prepare_action(action, stop_requested):
            return False
        self.active_action = action
        completed = self._run_frames(
            lambda: self.planner.next_turn_frame(clockwise),
            self.planner.cycle_frame_count,
            stop_requested,
        )
        if completed:
            self.active_action = action
        return completed


class TripodGaitPlanner:
    """Generate selectable tripod/ripple/wave frames independently from I/O.

    Simulators such as Webots can call :meth:`next_frame` on their own clock.
    Both the returned foot positions and angles are calculated by this module
    and ``IK.py``--the same path used by the physical robot.
    """

    PHASES = ((GROUP_A, GROUP_B), (GROUP_B, GROUP_A))

    POSTURE_BACKOFF_SCALES = (1.0, 0.75, 0.5, 0.25, 0.0)

    def __init__(self, posture_compensator: PostureCompensator | None = None,
                 diagnostics: PostureDiagnostics | None = None,
                 gait_mode: str = "TRIPOD") -> None:
        normalized_mode = str(gait_mode).strip().upper()
        if normalized_mode not in GAIT_PHASE_GROUPS:
            raise ValueError("gait_mode must be TRIPOD, RIPPLE, or WAVE")
        self.gait_mode = normalized_mode
        self.phase_groups = GAIT_PHASE_GROUPS[normalized_mode]
        all_legs = frozenset(range(6))
        self.PHASES = tuple(
            (group, tuple(sorted(all_legs.difference(group))))
            for group in self.phase_groups
        )
        self.foot_pos: list[tuple[float, float, float]] = []
        self.last_output_pos: list[tuple[float, float, float]] = []
        self.phase_index = 0
        self.frame_index = 0
        self.posture_compensator = (
            posture_compensator
            if posture_compensator is not None
            else PostureCompensator()
        )
        self.posture_diagnostics = (
            diagnostics if diagnostics is not None else posture_diagnostics
        )
        self.last_posture_correction = PostureCorrection()
        self.last_posture_scale = 0.0
        self._pending_posture: PostureDiagnosticSnapshot | None = None
        if self.posture_compensator.enabled:
            self.posture_diagnostics.record(
                enabled=True, state="INVALID", scale=0.0,
                roll_deg=0.0, pitch_deg=0.0,
            )
        else:
            self.posture_diagnostics.record(
                enabled=False, state="DISABLED", scale=0.0,
                roll_deg=0.0, pitch_deg=0.0,
            )
        self.reset()

    @property
    def cycle_frame_count(self) -> int:
        return STEPS * len(self.PHASES)

    def posture_snapshot(self):
        """Return the latest atomically recorded, actually applied correction."""
        return self.posture_diagnostics.snapshot()

    def _set_pending_posture(self, correction: PostureCorrection,
                             scale: float) -> None:
        # Sensor health is the root cause and therefore outranks IK degradation.
        if correction.state in ("STALE", "INVALID"):
            state = correction.state
        elif correction.state == "ACTIVE" and scale < 1.0:
            state = "DEGRADED"
        else:
            state = correction.state
        if state not in ("ACTIVE", "STALE", "INVALID", "DEGRADED"):
            state = "INVALID"
        self._pending_posture = PostureDiagnosticSnapshot(
            enabled=True,
            state=state,
            scale=scale,
            roll_deg=correction.roll_deg * scale,
            pitch_deg=correction.pitch_deg * scale,
        )

    def commit_posture(self) -> None:
        """Publish pending compensation only after the matching Arduino ACK."""
        pending = self._pending_posture
        self._pending_posture = None
        if pending is None:
            self.invalidate_posture()
            return
        self.posture_diagnostics.record(
            enabled=pending.enabled,
            state=pending.state,
            scale=pending.scale,
            roll_deg=pending.roll_deg,
            pitch_deg=pending.pitch_deg,
        )

    def invalidate_posture(self) -> None:
        """Mark control invalid while retaining the last ACK-proven correction."""
        self._pending_posture = None
        if self.posture_compensator.enabled:
            previous = self.posture_diagnostics.snapshot()
            self.posture_diagnostics.record(
                enabled=True, state="INVALID",
                scale=previous.scale if previous.enabled else 0.0,
                roll_deg=previous.roll_deg if previous.enabled else 0.0,
                pitch_deg=previous.pitch_deg if previous.enabled else 0.0,
            )
        else:
            self.posture_diagnostics.record(
                enabled=False, state="DISABLED", scale=0.0,
                roll_deg=0.0, pitch_deg=0.0,
            )

    def _solve_positions(self, positions):
        """Apply posture only to an IK input copy, with safe reachability backoff."""
        if not self.posture_compensator.enabled:
            self.last_posture_correction = PostureCorrection()
            self.last_posture_scale = 0.0
            self._pending_posture = PostureDiagnosticSnapshot(
                enabled=False, state="DISABLED", scale=0.0,
                roll_deg=0.0, pitch_deg=0.0,
            )
            return solve_all(positions)

        correction = self.posture_compensator.next_correction()
        self.last_posture_correction = correction
        for scale in self.POSTURE_BACKOFF_SCALES:
            compensated = self.posture_compensator.apply(
                positions,
                LEG_CONFIG,
                correction.scaled(scale),
            )
            angles = solve_all(compensated)
            if to_servo_commands(angles) is not None:
                self.last_posture_scale = scale
                self._set_pending_posture(correction, scale)
                return angles

        # The scale=0 attempt is the unchanged planner frame. Returning its IK
        # result preserves the existing error path only when even that is unsafe.
        self.last_posture_scale = 0.0
        self._set_pending_posture(correction, 0.0)
        return solve_all(positions)

    def level_stand_frame(self):
        """Plan one neutral stand target without advancing or resetting gait state."""
        positions = [neutral_foot(index) for index in range(6)]
        return positions, self._solve_positions(positions)

    def reset(self) -> None:
        self.foot_pos = [neutral_foot(i) for i in range(6)]
        self.last_output_pos = list(self.foot_pos)
        self.phase_index = 0
        self.frame_index = 0

    def abort_phase(self) -> None:
        """STOP 시 마지막으로 전송한 위치를 다음 동작의 시작점으로 고정한다."""
        self.foot_pos = list(self.last_output_pos)
        self.frame_index = 0

    def stand_frames(self):
        """현재 자세에서 안전 착지 후 중립으로 이동하는 IK 프레임을 생성한다."""
        starts = list(self.last_output_pos)
        touchdown = [
            (position[0], position[1], neutral_foot(index)[2])
            for index, position in enumerate(starts)
        ]
        targets = [neutral_foot(index) for index in range(6)]

        # First land in place. Dragging all six planted feet independently
        # toward neutral changes their separation and fights ground friction.
        # Reposition tripod A then B with the other feet stationary, matching
        # the mechanical-neutral grouping. STOP duration stays independent of
        # the preceding gait mode instead of taking six wave swing phases.
        stages = [(starts, touchdown, ())]
        current = touchdown
        for group in (GROUP_A, GROUP_B):
            following = list(current)
            for index in group:
                following[index] = targets[index]
            stages.append((current, following, group))
            current = following
        for stage_starts, stage_targets, swing_group in stages:
            if all(math.dist(start, end) < 1e-9
                   for start, end in zip(stage_starts, stage_targets)):
                continue
            for frame_index in range(STAND_STEPS):
                t = (frame_index + 1) / STAND_STEPS
                positions = list(stage_targets) if frame_index == STAND_STEPS - 1 else [
                    (swing_trajectory if index in swing_group else stance_trajectory)(
                        stage_starts[index], stage_targets[index], t)
                    for index in range(6)
                ]
                self.last_output_pos = list(positions)
                self.foot_pos = list(positions)
                yield positions, self._solve_positions(positions)
        # Even an already-neutral STOP needs one applied-frame ACK, and exact
        # neutral coordinates avoid carrying floating-point residue forward.
        self.last_output_pos = list(targets)
        self.foot_pos = list(targets)
        yield targets, self._solve_positions(targets)
        self.reset()

    def _next_frame(self, swing_target, stance_target, support_rotation=None) \
            -> tuple[list[tuple[float, float, float]],
                     list[tuple[float, float, float] | None]]:
        swing_group, stance_group = self.PHASES[self.phase_index]
        t = (self.frame_index + 1) / STEPS
        foot_positions = list(self.foot_pos)

        for idx in swing_group:
            foot_positions[idx] = swing_trajectory(
                self.foot_pos[idx], swing_target(idx), t
            )
        for idx in stance_group:
            if support_rotation is None:
                foot_positions[idx] = support_trajectory(
                    self.foot_pos[idx], stance_target(idx), t
                )
            else:
                foot_positions[idx] = self._rotate_position(
                    idx, self.foot_pos[idx], support_rotation * smooth_progress(t))

        angles = self._solve_positions(foot_positions)
        self.last_output_pos = list(foot_positions)
        self.frame_index += 1

        if self.frame_index == STEPS:
            self.foot_pos = list(foot_positions)
            self.frame_index = 0
            self.phase_index = (self.phase_index + 1) % len(self.PHASES)

        return foot_positions, angles

    def _vector_support_target(self, leg_idx: int, x: float, y: float) \
            -> tuple[float, float, float]:
        """Apply the same rear-limited displacement to every planted foot."""
        magnitude = math.hypot(x, y)
        unit_x, unit_y = x / magnitude, y / magnitude
        current = self.foot_pos[leg_idx]
        support_phases = max(1, len(self.PHASES) - 1)
        rear_limit = -STEP_LENGTH * magnitude * 0.5
        stance_group = self.PHASES[self.phase_index][1]
        remaining = min(
            (self.foot_pos[index][0] - neutral_foot(index)[0]) * unit_x
            + (self.foot_pos[index][1] - neutral_foot(index)[1]) * unit_y
            - rear_limit
            for index in stance_group
        )
        displacement = max(0.0, min(
            STEP_LENGTH * magnitude / support_phases, remaining))
        return (
            current[0] - unit_x * displacement,
            current[1] - unit_y * displacement,
            current[2],
        )

    @staticmethod
    def _rotate_position(leg_idx, position, angle_deg):
        _, _, body_x, body_y, _ = LEG_CONFIG[leg_idx]
        x, y = position[0] + body_x, position[1] + body_y
        angle = math.radians(angle_deg)
        return (math.cos(angle) * x - math.sin(angle) * y - body_x,
                math.sin(angle) * x + math.cos(angle) * y - body_y,
                position[2])

    def next_vector_frame(self, x: float, y: float) \
            -> tuple[list[tuple[float, float, float]],
                     list[tuple[float, float, float] | None]]:
        """Return the next frame for any normalized planner X/Y direction."""
        x, y = validate_motion_vector(x, y)
        return self._next_frame(
            lambda idx: (
                neutral_foot(idx)[0] + x * STEP_LENGTH * 0.5,
                neutral_foot(idx)[1] + y * STEP_LENGTH * 0.5,
                neutral_foot(idx)[2],
            ),
            lambda idx: self._vector_support_target(idx, x, y),
        )

    def next_frame(self, direction: float = 1.0) \
            -> tuple[list[tuple[float, float, float]],
                     list[tuple[float, float, float] | None]]:
        """Return ``(foot positions, IK angles)`` for the next gait frame."""
        return self.next_vector_frame(direction, 0.0)

    def next_turn_frame(self, clockwise: bool = True) \
            -> tuple[list[tuple[float, float, float]],
                     list[tuple[float, float, float] | None]]:
        """몸 중심을 기준으로 발끝을 회전시킨 제자리 회전 프레임."""
        # X=앞, Y=왼쪽 좌표계이므로 시계 방향은 음의 회전이다.
        direction = -1.0 if clockwise else 1.0
        half_angle = direction * TURN_ANGLE_DEG * 0.5
        remaining = []
        for idx in self.PHASES[self.phase_index][1]:
            _, _, body_x, body_y, _ = LEG_CONFIG[idx]
            neutral = neutral_foot(idx)
            current = self.foot_pos[idx]
            current_angle = math.degrees(math.atan2(
                current[1] + body_y, current[0] + body_x))
            neutral_angle = math.degrees(math.atan2(
                neutral[1] + body_y, neutral[0] + body_x))
            remaining.append(direction * normalize_degrees(
                current_angle - neutral_angle) + TURN_ANGLE_DEG * 0.5)
        rotation = -direction * max(0.0, min(
            TURN_ANGLE_DEG / max(1, len(self.PHASES) - 1), min(remaining)))
        return self._next_frame(
            lambda idx: rotated_foot_target(idx, half_angle),
            None,
            support_rotation=rotation,
        )


# ─── 진입점 ───────────────────────────────────────────────────────────────────

def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="IK 보행 각도를 Arduino main.ino로 전송합니다."
    )
    parser.add_argument(
        "action",
        nargs="?",
        default="stand",
        choices=(
            "stand", "walk", "backward", "strafe-left", "strafe-right",
            "vector", "turn-left", "turn-right",
        ),
    )
    parser.add_argument(
        "--gait-mode",
        choices=("TRIPOD", "RIPPLE", "WAVE"),
        default=DEFAULT_GAIT_MODE,
        help="보행 위상 방식 (기본값: ARES_GAIT_MODE 또는 TRIPOD)",
    )
    parser.add_argument("--vector-x", type=float, help="vector 동작 X (-1~1)")
    parser.add_argument("--vector-y", type=float, help="vector 동작 Y (-1~1)")
    parser.add_argument(
        "--cycles",
        type=int,
        default=1,
        help="동작 반복 횟수 (기본값: 1, 0: Ctrl+C까지 계속)",
    )
    return parser.parse_args()


def run_action(gait: TripodGait, action: str,
               vector_x: float | None = None,
               vector_y: float | None = None) -> None:
    if action == "stand":
        gait.stand()
    elif action == "walk":
        gait.step(direction=CAMERA_FORWARD_DIRECTION)
    elif action == "backward":
        gait.step(direction=CAMERA_BACKWARD_DIRECTION)
    elif action == "strafe-left":
        gait.move_vector(0.0, -1.0)
    elif action == "strafe-right":
        gait.move_vector(0.0, 1.0)
    elif action == "vector":
        if vector_x is None or vector_y is None:
            raise ValueError("vector 동작은 --vector-x와 --vector-y가 필요합니다.")
        gait.move_vector(vector_x, vector_y)
    elif action == "turn-left":
        gait.turn(clockwise=False)
    elif action == "turn-right":
        gait.turn(clockwise=True)


if __name__ == "__main__":
    args = parse_args()
    if args.cycles < 0:
        raise SystemExit("--cycles는 0 이상의 값이어야 합니다.")
    if args.action == "vector":
        try:
            validate_motion_vector(args.vector_x, args.vector_y)
        except (TypeError, ValueError) as exc:
            raise SystemExit(str(exc)) from exc

    ser = connect_serial()
    ack_tracker = FrameAckTracker()
    receiver = SerialLineReceiver(ser, ack_tracker)
    ack_generation = receiver.start()
    gait = TripodGait(
        ser,
        ack_tracker.waiter(ack_generation),
        gait_mode=args.gait_mode,
    )

    try:
        print(f"[Gait] main.ino로 '{args.action}' 각도 전송 시작")
        completed = 0
        while args.cycles == 0 or completed < args.cycles:
            run_action(gait, args.action, args.vector_x, args.vector_y)
            completed += 1

    except KeyboardInterrupt:
        print("\n[Gait] 전송 중단")
    except RuntimeError as e:
        print(f"\n[Gait] 오류: {e}")
    finally:
        try:
            gait.stand()
        except Exception as exc:
            print(f"[Gait] 종료 중 중립 자세 전송 실패: {exc}")
        receiver.stop()
        ser.close()
        print("[Serial] 연결 종료")
