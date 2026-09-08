"""Regenerate the Arduino PROGMEM gait table from the shared planner and IK."""

from pathlib import Path

from gait import (CAMERA_BACKWARD_DIRECTION, CAMERA_FORWARD_DIRECTION,
                  STEPS, TripodGaitPlanner, to_servo_commands)


FRAME_COUNT = STEPS * 3
OUTPUT = Path(__file__).resolve().parents[1] / "Arduino" / "ARES" / "simulation_gait.h"


def generate_rows(direction: float = 1.0) -> list[list[int]]:
    planner = TripodGaitPlanner()
    rows = []
    for _ in range(FRAME_COUNT):
        _, angles = planner.next_frame(direction)
        commands = to_servo_commands(angles)
        if commands is None:
            raise RuntimeError("Planner generated an unreachable or unsafe gait frame")
        rows.append([
            round(value * 10)
            for leg_commands in commands
            for value in leg_commands
        ])
    return rows


def main() -> None:
    if STEPS != 18:
        raise RuntimeError(
            "ARES.ino 시험 테이블은 SAFE 프로필로만 생성하세요: "
            "ARES_GAIT_PROFILE=SAFE python3 generate_simulation_gait.py"
        )
    planner_positive_rows = generate_rows(CAMERA_BACKWARD_DIRECTION)
    camera_forward_rows = generate_rows(CAMERA_FORWARD_DIRECTION)
    formatted_forward_rows = "\n".join(
        "    {" + ", ".join(f"{value:4d}" for value in row) + "},"
        for row in planner_positive_rows
    )
    formatted_camera_forward_rows = "\n".join(
        "    {" + ", ".join(f"{value:4d}" for value in row) + "},"
        for row in camera_forward_rows
    )
    header = """#pragma once

#include <Arduino.h>
#include <avr/pgmspace.h>

// Generated from RaspberryPi/gait.py and RaspberryPi/IK.py with
// TripodGaitPlanner.next_frame(1.0/-1.0). Values are servo commands in 0.1 degree.
// Leg order: LF, LM, LR, RF, RM, RR. Joint order: coxa, femur, tibia.
//
// Frames 1-@STEPS@ move from neutral into the first tripod phase. The remaining
// @STEADY_FRAMES@ frames are the repeatable steady-state B/A phases and can loop
// without an angle jump.
// Swing and full-phase support paths use the same minimum-jerk interpolation
// as the Raspberry Pi and Webots controllers.
constexpr uint8_t SIM_GAIT_FRAME_COUNT = @FRAME_COUNT@;
constexpr uint8_t SIM_GAIT_LOOP_START = @STEPS@;
constexpr uint8_t SIM_GAIT_ONE_CYCLE_END = SIM_GAIT_FRAME_COUNT;
constexpr uint8_t SIM_GAIT_FIRST_LIFT_APEX = @FIRST_APEX@;

// Legacy planner +X table. On the assembled ARES this is camera-backward and
// is retained as a reverse/calibration bounds reference.
const int16_t SIM_GAIT_COMMANDS[SIM_GAIT_FRAME_COUNT][18] PROGMEM = {
"""
    header = (header
              .replace("@FRAME_COUNT@", str(FRAME_COUNT))
              .replace("@STEADY_FRAMES@", str(STEPS * 2))
              .replace("@FIRST_APEX@", str(STEPS // 2 - 1))
              .replace("@STEPS@", str(STEPS)))
    OUTPUT.write_text(
        header + formatted_forward_rows
        + "\n};\n\n"
        + "// The camera is mounted at the planner's rear. This -1.0 table is the\n"
        + "// canonical ARES forward gait for W, N, G, Pi runtime and Webots.\n"
        + "const int16_t SIM_GAIT_CAMERA_FORWARD_COMMANDS[SIM_GAIT_FRAME_COUNT][18] PROGMEM = {\n"
        + formatted_camera_forward_rows
        + "\n};\n",
        encoding="utf-8",
    )


if __name__ == "__main__":
    main()
