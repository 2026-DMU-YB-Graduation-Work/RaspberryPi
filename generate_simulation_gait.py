"""Regenerate the Arduino PROGMEM gait table from the shared planner and IK."""

from pathlib import Path

from gait import TripodGaitPlanner, to_servo_commands


FRAME_COUNT = 36
OUTPUT = Path(__file__).resolve().parents[1] / "Arduino" / "ARES" / "simulation_gait.h"


def generate_rows() -> list[list[int]]:
    planner = TripodGaitPlanner()
    rows = []
    for _ in range(FRAME_COUNT):
        _, angles = planner.next_frame(1.0)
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
    rows = generate_rows()
    formatted_rows = "\n".join(
        "    {" + ", ".join(f"{value:4d}" for value in row) + "},"
        for row in rows
    )
    OUTPUT.write_text(
        """#pragma once

#include <Arduino.h>
#include <avr/pgmspace.h>

// Generated from RaspberryPi/gait.py and RaspberryPi/IK.py with
// TripodGaitPlanner.next_frame(1.0). Values are servo commands in 0.1 degree.
// Leg order: LF, LM, LR, RF, RM, RR. Joint order: coxa, femur, tibia.
//
// Frames 1-12 move from neutral into the first tripod phase. Frames 13-36 are
// the repeatable steady-state B/A phases and can loop without an angle jump.
// Swing and full-phase support paths use the same minimum-jerk interpolation
// as the Raspberry Pi and Webots controllers.
constexpr uint8_t SIM_GAIT_FRAME_COUNT = 36;
constexpr uint8_t SIM_GAIT_LOOP_START = 12;
constexpr uint8_t SIM_GAIT_ONE_CYCLE_END = SIM_GAIT_FRAME_COUNT;
constexpr uint8_t SIM_GAIT_FIRST_LIFT_APEX = 5;

const int16_t SIM_GAIT_COMMANDS[SIM_GAIT_FRAME_COUNT][18] PROGMEM = {
"""
        + formatted_rows
        + "\n};\n",
        encoding="utf-8",
    )


if __name__ == "__main__":
    main()
