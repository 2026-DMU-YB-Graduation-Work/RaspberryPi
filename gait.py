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
  한 프레임 = 18개 각도를 콤마로 구분, 마지막 줄바꿈
  "c0,f0,t0,c1,f1,t1,c2,f2,t2,c3,f3,t3,c4,f4,t4,c5,f5,t5\n"

  인덱스 순서: leg0(LF), leg1(LM), leg2(LR), leg3(RF), leg4(RM), leg5(RR)
  각 다리: coxa, femur, tibia 순
  각도 단위: 도(°), 소수점 1자리

다리 번호:
  0: LF (Left Front)    3: RF (Right Front)
  1: LM (Left Middle)   4: RM (Right Middle)
  2: LR (Left Rear)     5: RR (Right Rear)
"""

import time
import math
import serial
import serial.tools.list_ports
from ik import solve_all, COXA_LEN, FEMUR_LEN, TIBIA_LEN

# ─── 시리얼 설정 ──────────────────────────────────────────────────────────────
SERIAL_PORT  = "/dev/ttyUSB0"   # 아두이노 연결 포트 (ls /dev/tty* 로 확인)
SERIAL_BAUD  = 115200
SERIAL_TIMEOUT = 1.0

# ─── 보행 파라미터 ────────────────────────────────────────────────────────────
STEP_LENGTH  = 40.0    # 한 걸음 앞으로 이동 거리 (mm)
STEP_HEIGHT  = 30.0    # 발을 들어올리는 높이 (mm)
BODY_HEIGHT  = 110.0   # 지면에서 몸체까지 높이 (mm)
GAIT_SPEED   = 0.03    # 한 스텝 소요 시간 (초) — 낮을수록 빠름
STEPS        = 8       # Swing/Stance 분할 스텝 수

# ─── 다리 그룹 (Tripod Gait) ─────────────────────────────────────────────────
GROUP_A = [0, 4, 2]   # LF, RM, LR
GROUP_B = [3, 1, 5]   # RF, LM, RR

# ─── 각 다리 Coxa 관절의 몸체 부착 위치 & 기본 방향각 (도) ──────────────────
# (body_x, body_y): 몸체 중심 기준 Coxa 위치 (mm)
# default_angle   : 다리가 뻗는 기본 방향 (0°=앞, 90°=옆, 180°=뒤)
LEG_CONFIG = [
    # idx  이름   body_x   body_y  default_angle
    (  0,  "LF",   80.0,   50.0,    45.0  ),
    (  1,  "LM",    0.0,   70.0,    90.0  ),
    (  2,  "LR",  -80.0,   50.0,   135.0  ),
    (  3,  "RF",   80.0,  -50.0,   -45.0  ),
    (  4,  "RM",    0.0,  -70.0,   -90.0  ),
    (  5,  "RR",  -80.0,  -50.0,  -135.0  ),
]

# ─── 유틸: 중립 발끝 좌표 계산 ───────────────────────────────────────────────

def neutral_foot(leg_idx: int) -> tuple[float, float, float]:
    """다리별 중립 발끝 위치 (Coxa 관절 기준 좌표)"""
    _, _, _, _, angle_deg = LEG_CONFIG[leg_idx]
    angle_rad = math.radians(angle_deg)
    reach = COXA_LEN + FEMUR_LEN * 0.6          # 편안한 뻗기 거리
    x = reach * math.cos(angle_rad)
    y = reach * math.sin(angle_rad)
    z = -BODY_HEIGHT
    return x, y, z


# ─── Swing 궤적: 포물선 보간 ─────────────────────────────────────────────────

def swing_trajectory(start: tuple, end: tuple, t: float) \
        -> tuple[float, float, float]:
    """
    t ∈ [0, 1]: 0 = 출발, 1 = 도착
    x, y는 선형 보간, z는 포물선(sin)으로 들어올림
    """
    x = start[0] + (end[0] - start[0]) * t
    y = start[1] + (end[1] - start[1]) * t
    z = start[2] + (end[2] - start[2]) * t + STEP_HEIGHT * math.sin(math.pi * t)
    return x, y, z


# ─── Stance 궤적: 지면 밀기 ─────────────────────────────────────────────────

def stance_trajectory(current: tuple, t: float, direction: float) \
        -> tuple[float, float, float]:
    """
    t ∈ [0, 1]: 지면을 뒤로 밀어 몸체를 앞으로 이동
    direction: 1.0=전진, -1.0=후진
    """
    x = current[0] - direction * STEP_LENGTH * (t / STEPS)
    y = current[1]
    z = current[2]   # 지면 유지
    return x, y, z


# ─── 시리얼 연결 ─────────────────────────────────────────────────────────────

def connect_serial() -> serial.Serial:
    print(f"[Serial] 포트 {SERIAL_PORT} 연결 중...")
    ser = serial.Serial(SERIAL_PORT, SERIAL_BAUD, timeout=SERIAL_TIMEOUT)
    time.sleep(2.0)   # 아두이노 리셋 대기
    print("[Serial] 연결 완료")
    return ser


def send_angles(ser: serial.Serial,
                angles: list[tuple[float, float, float] | None]) -> None:
    """
    18개 각도를 시리얼로 전송
    포맷: "c0,f0,t0,c1,f1,t1,...,c5,f5,t5\n"
    None(도달 불가) 다리는 0,0,0 으로 대체
    """
    parts = []
    for a in angles:
        if a is None:
            parts.extend(["0.0", "0.0", "0.0"])
        else:
            coxa, femur, tibia = a
            parts.extend([f"{coxa:.1f}", f"{femur:.1f}", f"{tibia:.1f}"])

    frame = ",".join(parts) + "\n"
    ser.write(frame.encode("ascii"))


# ─── Tripod Gait 메인 루프 ────────────────────────────────────────────────────

class TripodGait:
    def __init__(self, ser: serial.Serial):
        self.ser = ser
        # 각 다리 현재 발끝 위치 초기화 (중립)
        self.foot_pos = [neutral_foot(i) for i in range(6)]

    def step(self, direction: float = 1.0) -> None:
        """
        한 Tripod 사이클 실행
        direction: 1.0=전진, -1.0=후진
        """
        # ── Phase 1: Group A Swing / Group B Stance ──
        self._phase(GROUP_A, GROUP_B, direction)
        # ── Phase 2: Group B Swing / Group A Stance ──
        self._phase(GROUP_B, GROUP_A, direction)

    def _phase(self,
               swing_group: list[int],
               stance_group: list[int],
               direction: float) -> None:
        """
        Swing 그룹은 들어올려 앞으로 이동,
        Stance 그룹은 지면을 밀어 몸체를 전진시킴
        """
        # Swing 그룹의 목표 발끝 (한 보폭 앞)
        swing_targets = {}
        for idx in swing_group:
            nx, ny, nz = neutral_foot(idx)
            _, _, _, _, angle_deg = LEG_CONFIG[idx]
            angle_rad = math.radians(angle_deg)
            tx = nx + direction * STEP_LENGTH * math.cos(angle_rad) * 0.5
            ty = ny + direction * STEP_LENGTH * math.sin(angle_rad) * 0.5
            swing_targets[idx] = (tx, ty, nz)

        swing_starts = {idx: self.foot_pos[idx] for idx in swing_group}

        for step_i in range(STEPS):
            t = (step_i + 1) / STEPS   # 0 제외, 1 포함

            foot_positions = list(self.foot_pos)

            # Swing 보간
            for idx in swing_group:
                foot_positions[idx] = swing_trajectory(
                    swing_starts[idx], swing_targets[idx], t
                )

            # Stance 밀기
            for idx in stance_group:
                foot_positions[idx] = stance_trajectory(
                    self.foot_pos[idx], t, direction
                )

            # IK 풀이 & 송신
            angles = solve_all(foot_positions)
            send_angles(self.ser, angles)
            time.sleep(GAIT_SPEED)

        # 발끝 위치 업데이트
        for idx in swing_group:
            self.foot_pos[idx] = swing_targets[idx]
        for idx in stance_group:
            self.foot_pos[idx] = stance_trajectory(
                self.foot_pos[idx], 1.0, direction
            )

    def stand(self) -> None:
        """모든 다리를 중립 위치로 이동 (기립 자세)"""
        targets = [neutral_foot(i) for i in range(6)]
        angles = solve_all(targets)
        send_angles(self.ser, angles)
        self.foot_pos = list(targets)
        print("[Gait] 기립 자세 완료")

    def turn(self, clockwise: bool = True) -> None:
        """제자리 회전 — Swing 그룹의 y축 이동으로 구현"""
        sign = 1.0 if clockwise else -1.0
        for swing_group, stance_group in [(GROUP_A, GROUP_B), (GROUP_B, GROUP_A)]:
            swing_targets = {}
            for idx in swing_group:
                nx, ny, nz = neutral_foot(idx)
                swing_targets[idx] = (nx, ny + sign * 20.0, nz)

            swing_starts = {idx: self.foot_pos[idx] for idx in swing_group}

            for step_i in range(STEPS):
                t = (step_i + 1) / STEPS
                foot_positions = list(self.foot_pos)

                for idx in swing_group:
                    foot_positions[idx] = swing_trajectory(
                        swing_starts[idx], swing_targets[idx], t
                    )
                for idx in stance_group:
                    foot_positions[idx] = self.foot_pos[idx]

                angles = solve_all(foot_positions)
                send_angles(self.ser, angles)
                time.sleep(GAIT_SPEED)

            for idx in swing_group:
                self.foot_pos[idx] = swing_targets[idx]


# ─── 진입점 ───────────────────────────────────────────────────────────────────

if __name__ == "__main__":
    ser = connect_serial()
    gait = TripodGait(ser)

    try:
        print("[Gait] 기립...")
        gait.stand()
        time.sleep(1.0)

        print("[Gait] 전진 10보")
        for _ in range(10):
            gait.step(direction=1.0)

        print("[Gait] 정지 → 중립")
        gait.stand()

    except KeyboardInterrupt:
        print("\n[Gait] 중단 → 중립 자세")
        gait.stand()
    finally:
        ser.close()
        print("[Serial] 연결 종료")
