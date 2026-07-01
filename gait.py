"""
gait.py - Tripod Gait 보행 패턴 + 아두이노 시리얼 통신
=========================================================

Tripod Gait 구조
─────────────────
한 번에 3개의 다리가 지면을 지지(Stance)하고,
나머지 3개가 공중에서 이동(Swing)한다.

  Group A (홀수 틱): LF(0), RM(4), LR(2) → Swing
  Group B (홀수 틱): RF(3), LM(1), RR(5) → Swing

  ┌─────┬──────────┬──────────┐
  │ 위상 │  Group A  │  Group B  │
  ├─────┼──────────┼──────────┤
  │  1  │  SWING   │  STANCE  │
  │  2  │  STANCE  │  SWING   │
  └─────┴──────────┴──────────┘

시리얼 통신 포맷 (라즈베리파이 → 아두이노)
───────────────────────────────────────────
  한 프레임 = JSON 한 줄
  {"seq":1,"L":[[c,f,t],[c,f,t],[c,f,t]],"R":[[c,f,t],[c,f,t],[c,f,t]]}\n

  L 인덱스: LF, LM, LR / R 인덱스: RF, RM, RR
  각 다리: coxa, femur, tibia 순
  각도 단위: 도(°), 소수점 1자리
  coxa는 다리별 기본 방향각 대비 상대각으로 전송

다리 번호:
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
import threading
from glob import glob

try:
    import serial
except ImportError:
    serial = None

try:
    from IK import solve_all, COXA_LEN, FEMUR_LEN, TIBIA_LEN
except ImportError:
    try:
        from ik import solve_all, COXA_LEN, FEMUR_LEN, TIBIA_LEN
    except ImportError:
        from .IK import solve_all, COXA_LEN, FEMUR_LEN, TIBIA_LEN

# ─── 시리얼 설정 ──────────────────────────────────────────────────────────────
SERIAL_BAUD  = 115200
SERIAL_TIMEOUT = 1.0

# ─── 보행 파라미터 ────────────────────────────────────────────────────────────
STEP_LENGTH  = 40.0    # 한 걸음 앞으로 이동 거리 (mm)
STEP_HEIGHT  = 25.0    # 발을 들어올리는 높이 (mm)
BODY_HEIGHT  = 110.0   # 지면에서 몸체까지 높이 (mm)
FOOT_DISTANCE = 120.0  # Coxa 관절 기준 기본 발끝 수평 거리 (mm)
GAIT_SPEED   = 0.03    # 프레임 최소 주기 (초)
STEPS        = 12      # Swing/Stance 분할 프레임 수
STAND_STEPS  = 12      # 현재 자세에서 중립 자세까지의 보간 프레임 수
TURN_ANGLE_DEG = 10.0  # 한 회전 사이클의 발끝 목표 각도
MAX_JOINT_SPEED_DEG_S = 240.0
FRAME_ACK_TIMEOUT = 0.25

COXA_CMD_MIN, COXA_CMD_MAX = -60.0, 60.0
FEMUR_CMD_MIN, FEMUR_CMD_MAX = -90.0, 90.0
TIBIA_CMD_MIN, TIBIA_CMD_MAX = -150.0, 0.0

# ─── 다리 그룹 (Tripod Gait) ─────────────────────────────────────────────────
GROUP_A = [0, 4, 2]   # LF, RM, LR
GROUP_B = [3, 1, 5]   # RF, LM, RR

# ─── 각 다리 Coxa 관절의 몸체 부착 위치 & 기본 방향각 (도) ──────────────────
# (body_x, body_y): 몸체 중심 기준 Coxa 위치 (mm)
# default_angle   : 다리가 뻗는 기본 방향 (0°=앞, 90°=옆, 180°=뒤)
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


# ─── Swing 궤적: 포물선 보간 ─────────────────────────────────────────────────

def smooth_progress(t: float) -> float:
    """출발/도착 속도가 0이 되는 cosine S-curve."""
    t = max(0.0, min(1.0, t))
    return 0.5 - 0.5 * math.cos(math.pi * t)

def swing_trajectory(start: tuple, end: tuple, t: float) \
        -> tuple[float, float, float]:
    """
    t ∈ [0, 1]: 0 = 출발, 1 = 도착
    x, y는 선형 보간, z는 포물선(sin)으로 들어올림
    """
    progress = smooth_progress(t)
    x = start[0] + (end[0] - start[0]) * progress
    y = start[1] + (end[1] - start[1]) * progress
    baseline_z = start[2] + (end[2] - start[2]) * progress
    # 명령 전환으로 시작점이 이미 떠 있어도 STEP_HEIGHT가 중첩되지 않는다.
    clearance_z = max(start[2], end[2], -BODY_HEIGHT + STEP_HEIGHT)
    z = baseline_z + max(0.0, clearance_z - baseline_z) \
        * math.sin(math.pi * progress)
    return x, y, z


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


def forward_swing_target(leg_idx: int, direction: float) -> tuple[float, float, float]:
    """전진/후진 swing 목표. 모든 다리는 몸체 기준 x축으로 같은 방향 이동."""
    nx, ny, nz = neutral_foot(leg_idx)
    return nx + direction * STEP_LENGTH * 0.5, ny, nz


def forward_stance_target(leg_idx: int, direction: float) -> tuple[float, float, float]:
    """전진/후진 stance 목표. 지면을 밀기 위해 swing과 반대 방향으로 이동."""
    nx, ny, nz = neutral_foot(leg_idx)
    return nx - direction * STEP_LENGTH * 0.5, ny, nz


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


def connect_serial() -> serial.Serial:
    if serial is None:
        raise RuntimeError("pyserial이 설치되어 있지 않습니다. `pip install pyserial` 후 다시 실행하세요.")

    serial_port = find_serial_port()
    print(f"[Serial] 포트 {serial_port} 연결 중...")
    try:
        ser = serial.Serial(serial_port, SERIAL_BAUD, timeout=SERIAL_TIMEOUT)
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
        perform_handshake(ser)
        print("[Serial] 연결 완료, 센서 스트림 대기")
        return ser
    except Exception:
        ser.close()
        raise


def perform_handshake(ser: serial.Serial, timeout: float = 5.0) -> None:
    """Arduino/main.ino의 HELLO 핸드셰이크를 완료한다."""
    deadline = time.time() + timeout
    if hasattr(ser, "reset_input_buffer"):
        ser.reset_input_buffer()

    while time.time() < deadline:
        ser.write(b"HELLO\n")
        ser.flush()

        read_until = min(deadline, time.time() + 0.5)
        while time.time() < read_until:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="ignore").strip()
            if line == "ACK:HELLO":
                return

    raise RuntimeError("Arduino HELLO 핸드셰이크 실패")


class FrameAckTracker:
    """Arduino의 ACK/NACK를 프레임 sequence와 연결한다."""

    def __init__(self) -> None:
        self._condition = threading.Condition()
        self._results: dict[int, tuple[bool, str | None]] = {}
        self._enabled = False

    def enable(self) -> None:
        with self._condition:
            self._enabled = True
            self._condition.notify_all()

    def disable(self) -> None:
        with self._condition:
            self._enabled = False
            self._condition.notify_all()

    def feed_line(self, line: str) -> bool:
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
            self._results[sequence] = (success, reason)
            # 오래된 응답이 무한히 쌓이지 않도록 제한한다.
            while len(self._results) > 32:
                self._results.pop(next(iter(self._results)))
            self._condition.notify_all()
        return True

    def wait(self, sequence: int, timeout: float = FRAME_ACK_TIMEOUT) \
            -> tuple[bool, str | None]:
        deadline = time.monotonic() + timeout
        with self._condition:
            if not self._enabled:
                return True, None
            while sequence not in self._results:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return False, "ACK_TIMEOUT"
                self._condition.wait(remaining)
            return self._results.pop(sequence)


class SerialLineReceiver:
    """단독 gait.py 실행 시 ACK와 상태 행을 읽는 백그라운드 수신기."""

    def __init__(self, ser: serial.Serial, ack_tracker: FrameAckTracker):
        self.ser = ser
        self.ack_tracker = ack_tracker
        self.running = False

    def start(self) -> None:
        self.running = True
        self.ack_tracker.enable()
        threading.Thread(target=self._run, daemon=True).start()

    def stop(self) -> None:
        self.running = False
        self.ack_tracker.disable()

    def _run(self) -> None:
        while self.running:
            raw = self.ser.readline()
            if not raw:
                continue
            line = raw.decode("ascii", errors="replace").strip()
            if line and not self.ack_tracker.feed_line(line):
                print(f"[Serial RX] {line}")


def send_angles(ser: serial.Serial,
                angles: list[tuple[float, float, float] | None],
                sequence: int = 0) -> bool:
    """
    Arduino/main.ino가 파싱하는 JSON 형식으로 18개 각도를 전송한다.
    도달 불가 또는 안전 범위 밖인 프레임은 전송하지 않는다.
    """
    frame = build_angle_frame(angles, sequence)
    if frame is None:
        print("[Gait] IK 결과가 안전 범위를 벗어나 프레임 전송을 건너뜀")
        return False

    ser.write(frame.encode("ascii"))
    ser.flush()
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

    return json.dumps({
        "seq": sequence,
        "L": [command_angles[0], command_angles[1], command_angles[2]],
        "R": [command_angles[3], command_angles[4], command_angles[5]],
    }, separators=(",", ":")) + "\n"


def to_servo_commands(angles: list[tuple[float, float, float] | None]) \
        -> list[list[float]] | None:
    if len(angles) != 6:
        return None

    command_angles = []
    for leg_idx, a in enumerate(angles):
        if a is None:
            return None

        coxa_abs, femur, tibia = a
        _, _, _, _, default_angle = LEG_CONFIG[leg_idx]
        coxa = normalize_degrees(coxa_abs - default_angle)

        if not (COXA_CMD_MIN <= coxa <= COXA_CMD_MAX):
            return None
        if not (FEMUR_CMD_MIN <= femur <= FEMUR_CMD_MAX):
            return None
        if not (TIBIA_CMD_MIN <= tibia <= TIBIA_CMD_MAX):
            return None

        command_angles.append([round(coxa, 1), round(femur, 1), round(tibia, 1)])

    return command_angles


def normalize_degrees(angle: float) -> float:
    while angle > 180.0:
        angle -= 360.0
    while angle < -180.0:
        angle += 360.0
    return angle


# ─── Tripod Gait 메인 루프 ────────────────────────────────────────────────────

class TripodGait:
    def __init__(self, ser: serial.Serial, ack_waiter=None):
        self.ser = ser
        self.ack_waiter = ack_waiter
        self.planner = TripodGaitPlanner()
        self.sequence = 1
        neutral_angles = solve_all([neutral_foot(i) for i in range(6)])
        self.last_commands = to_servo_commands(neutral_angles)

    @property
    def foot_pos(self) -> list[tuple[float, float, float]]:
        return self.planner.foot_pos

    @foot_pos.setter
    def foot_pos(self, value: list[tuple[float, float, float]]) -> None:
        self.planner.foot_pos = value

    def _send_frame(self, angles, stop_requested=None) -> bool:
        commands = to_servo_commands(angles)
        if commands is None:
            raise RuntimeError("IK 프레임이 안전 범위를 벗어났습니다.")

        started_at = time.monotonic()
        sequence = self.sequence
        self.sequence = (self.sequence + 1) & 0x7FFFFFFF
        if not send_angles(self.ser, angles, sequence):
            raise RuntimeError("보행 프레임 직렬화에 실패했습니다.")

        if self.ack_waiter is not None:
            accepted, reason = self.ack_waiter(sequence, FRAME_ACK_TIMEOUT)
            if not accepted:
                raise RuntimeError(
                    f"Arduino 프레임 거부/응답 지연: seq={sequence}, reason={reason}"
                )

        max_delta = 0.0
        if self.last_commands is not None:
            max_delta = max(
                abs(commands[leg][joint] - self.last_commands[leg][joint])
                for leg in range(6)
                for joint in range(3)
            )
        frame_period = max(GAIT_SPEED, max_delta / MAX_JOINT_SPEED_DEG_S)
        self.last_commands = commands

        while time.monotonic() - started_at < frame_period:
            if stop_requested is not None and stop_requested():
                return False
            time.sleep(0.002)
        return True

    def _run_frames(self, frame_factory, frame_count: int,
                    stop_requested=None) -> bool:
        for _ in range(frame_count):
            if stop_requested is not None and stop_requested():
                self.planner.abort_phase()
                return False
            _, angles = frame_factory()
            if not self._send_frame(angles, stop_requested):
                self.planner.abort_phase()
                return False
        return True

    def step(self, direction: float = 1.0, stop_requested=None) -> bool:
        """
        한 Tripod 사이클 실행
        direction: 1.0=전진, -1.0=후진
        """
        return self._run_frames(
            lambda: self.planner.next_frame(direction),
            STEPS * 2,
            stop_requested,
        )

    def stand(self, stop_requested=None) -> bool:
        """현재 발끝 위치에서 중립 위치까지 S-curve로 이동한다."""
        starts = list(self.planner.last_output_pos)
        targets = [neutral_foot(i) for i in range(6)]
        for frame_index in range(STAND_STEPS):
            if stop_requested is not None and stop_requested():
                return False
            t = (frame_index + 1) / STAND_STEPS
            positions = [
                stance_trajectory(starts[i], targets[i], t) for i in range(6)
            ]
            completed = self._send_frame(solve_all(positions), stop_requested)
            # 프레임은 중단 신호가 sleep 중 들어왔어도 이미 Arduino에 적용됐다.
            self.planner.last_output_pos = list(positions)
            self.planner.foot_pos = list(positions)
            if not completed:
                return False
        self.planner.reset()
        print("[Gait] 기립 자세 완료")
        return True

    def turn(self, clockwise: bool = True, stop_requested=None) -> bool:
        """몸 중심 회전 행렬을 사용하는 tripod 제자리 회전."""
        return self._run_frames(
            lambda: self.planner.next_turn_frame(clockwise),
            STEPS * 2,
            stop_requested,
        )


class TripodGaitPlanner:
    """Generate tripod-gait frames independently from serial I/O.

    Simulators such as Webots can call :meth:`next_frame` on their own clock.
    Both the returned foot positions and angles are calculated by this module
    and ``IK.py``--the same path used by the physical robot.
    """

    PHASES = ((GROUP_A, GROUP_B), (GROUP_B, GROUP_A))

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.foot_pos = [neutral_foot(i) for i in range(6)]
        self.last_output_pos = list(self.foot_pos)
        self.phase_index = 0
        self.frame_index = 0

    def abort_phase(self) -> None:
        """STOP 시 마지막으로 전송한 위치를 다음 동작의 시작점으로 고정한다."""
        self.foot_pos = list(self.last_output_pos)
        self.frame_index = 0

    def _next_frame(self, swing_target, stance_target) \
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
            foot_positions[idx] = stance_trajectory(
                self.foot_pos[idx], stance_target(idx), t
            )

        angles = solve_all(foot_positions)
        self.last_output_pos = list(foot_positions)
        self.frame_index += 1

        if self.frame_index == STEPS:
            self.foot_pos = list(foot_positions)
            self.frame_index = 0
            self.phase_index = (self.phase_index + 1) % len(self.PHASES)

        return foot_positions, angles

    def next_frame(self, direction: float = 1.0) \
            -> tuple[list[tuple[float, float, float]],
                     list[tuple[float, float, float] | None]]:
        """Return ``(foot positions, IK angles)`` for the next gait frame."""
        return self._next_frame(
            lambda idx: forward_swing_target(idx, direction),
            lambda idx: forward_stance_target(idx, direction),
        )

    def next_turn_frame(self, clockwise: bool = True) \
            -> tuple[list[tuple[float, float, float]],
                     list[tuple[float, float, float] | None]]:
        """몸 중심을 기준으로 발끝을 회전시킨 제자리 회전 프레임."""
        # X=앞, Y=왼쪽 좌표계이므로 시계 방향은 음의 회전이다.
        direction = -1.0 if clockwise else 1.0
        half_angle = direction * TURN_ANGLE_DEG * 0.5
        return self._next_frame(
            lambda idx: rotated_foot_target(idx, half_angle),
            lambda idx: rotated_foot_target(idx, -half_angle),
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
        choices=("stand", "walk", "backward", "turn-left", "turn-right"),
    )
    parser.add_argument(
        "--cycles",
        type=int,
        default=1,
        help="동작 반복 횟수 (기본값: 1, 0: Ctrl+C까지 계속)",
    )
    return parser.parse_args()


def run_action(gait: TripodGait, action: str) -> None:
    if action == "stand":
        gait.stand()
    elif action == "walk":
        gait.step(direction=1.0)
    elif action == "backward":
        gait.step(direction=-1.0)
    elif action == "turn-left":
        gait.turn(clockwise=False)
    elif action == "turn-right":
        gait.turn(clockwise=True)


if __name__ == "__main__":
    args = parse_args()
    if args.cycles < 0:
        raise SystemExit("--cycles는 0 이상의 값이어야 합니다.")

    ser = connect_serial()
    ack_tracker = FrameAckTracker()
    receiver = SerialLineReceiver(ser, ack_tracker)
    receiver.start()
    gait = TripodGait(ser, ack_tracker.wait)

    try:
        print(f"[Gait] main.ino로 '{args.action}' 각도 전송 시작")
        completed = 0
        while args.cycles == 0 or completed < args.cycles:
            run_action(gait, args.action)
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
