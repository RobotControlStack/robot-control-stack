"""Calibrate an SO101 arm and write a lerobot compatible calibration file.

    python -m rcs_so101.calibrate --port /dev/ttyACM0 --id follower --calibration-dir calibration

The procedure is lerobot's (as of lerobot 0.7.1): with torque off, move the arm to the middle of its range of
motion, which becomes the half turn position (count 2047) of every motor, then move every joint but the wrist
roll through its entire range while the extremes are recorded. The wrist roll turns fully, it gets the whole
encoder as its range. The homing offsets and ranges are written to the servos and to `<calibration-dir>/<id>.json`.
The result is interchangeable with a calibration made by `lerobot-calibrate`.
"""

import argparse
import logging
import threading
from pathlib import Path

import st3215_bus
from rcs_so101.hw import ALL_MOTORS, MOTOR_IDS, POSITION_MODE
from rcs_so101.utils import (
    BUS,
    COUNTS_PER_TURN,
    OFFSET_SIGN_BIT,
    MotorCalibration,
    decode_positions,
    encode_sign_magnitude,
    read_eeprom_complete,
    write_calibration_file,
    write_eeprom_checked,
)

HALF_TURN = (COUNTS_PER_TURN - 1) // 2
# Motors that turn fully, they span the whole encoder instead of a recorded range.
FULL_TURN_MOTORS = (MOTOR_IDS["wrist_roll"],)
RECORDED_MOTORS = tuple(motor for motor in ALL_MOTORS if motor not in FULL_TURN_MOTORS)
# Largest magnitude of the sign-magnitude Offset register.
MAX_OFFSET = (1 << OFFSET_SIGN_BIT) - 1


def half_turn_offset(position: int) -> int:
    """The homing offset that brings `position` to the half turn: present = actual - offset.

    Position 4095 needs 2048, one more than the register holds, so it is clamped and that motor ends one count off
    the exact half turn instead of failing the write, as in lerobot.
    """
    return max(-MAX_OFFSET, min(MAX_OFFSET, position - HALF_TURN))


def read_all(bus: st3215_bus.Buses) -> dict[int, int]:
    positions = decode_positions(bus.read_positions(list(ALL_MOTORS)).get(BUS, {}))
    missing = [motor for motor in ALL_MOTORS if motor not in positions]
    if missing:
        msg = f"Motors {missing} did not answer. Is the servo power supply on?"
        raise RuntimeError(msg)
    return positions


def record_ranges(bus: st3215_bus.Buses) -> tuple[dict[int, int], dict[int, int]]:
    """Track the extreme positions of the recorded motors until ENTER is pressed."""
    names = {motor: name for name, motor in MOTOR_IDS.items()}
    done = threading.Event()

    def wait_for_enter() -> None:
        input()
        done.set()

    threading.Thread(target=wait_for_enter, daemon=True).start()
    start = read_all(bus)
    mins = {motor: start[motor] for motor in RECORDED_MOTORS}
    maxes = dict(mins)
    first = True
    while not done.is_set():
        positions = read_all(bus)
        mins = {motor: min(mins[motor], positions[motor]) for motor in RECORDED_MOTORS}
        maxes = {motor: max(maxes[motor], positions[motor]) for motor in RECORDED_MOTORS}
        if not first:
            # move the cursor up to overwrite the previous table
            print(f"\033[{len(RECORDED_MOTORS) + 1}A", end="")
        first = False
        print(f"{'NAME':<15} | {'MIN':>6} | {'POS':>6} | {'MAX':>6}")
        for motor in RECORDED_MOTORS:
            print(f"{names[motor]:<15} | {mins[motor]:>6} | {positions[motor]:>6} | {maxes[motor]:>6}")
        done.wait(0.05)
    return mins, maxes


def calibrate(bus: st3215_bus.Buses) -> dict[str, MotorCalibration]:
    motors = list(ALL_MOTORS)
    bus.set_torque(False, motors)
    modes = read_eeprom_complete(bus, "Mode", motors)
    if any(mode != POSITION_MODE for mode in modes.values()):
        write_eeprom_checked(bus, "Mode", dict.fromkeys(motors, POSITION_MODE))
    # reset the calibration, so that the positions read below are the motors' actual positions
    write_eeprom_checked(bus, "Offset", dict.fromkeys(motors, 0))
    write_eeprom_checked(bus, "MinAngleLimit", dict.fromkeys(motors, 0))
    write_eeprom_checked(bus, "MaxAngleLimit", dict.fromkeys(motors, COUNTS_PER_TURN - 1))

    input("Move the arm to the middle of its range of motion and press ENTER...")
    # Present_Position = Actual_Position - Offset, so this offset puts the present position at the half turn
    offsets = {motor: half_turn_offset(position) for motor, position in read_all(bus).items()}
    write_eeprom_checked(
        bus, "Offset", {motor: encode_sign_magnitude(offset, OFFSET_SIGN_BIT) for motor, offset in offsets.items()}
    )

    print(
        "Move all joints but the wrist roll sequentially through their entire ranges of motion.\n"
        "Recording positions. Press ENTER to stop..."
    )
    mins, maxes = record_ranges(bus)
    for motor in FULL_TURN_MOTORS:
        mins[motor] = 0
        maxes[motor] = COUNTS_PER_TURN - 1
    collapsed = [name for name, motor in MOTOR_IDS.items() if mins[motor] >= maxes[motor]]
    if collapsed:
        msg = f"Motors {collapsed} did not move, their range is empty. Run the calibration again."
        raise RuntimeError(msg)
    write_eeprom_checked(bus, "MinAngleLimit", mins)
    write_eeprom_checked(bus, "MaxAngleLimit", maxes)
    return {
        name: MotorCalibration(
            id=motor, drive_mode=0, homing_offset=offsets[motor], range_min=mins[motor], range_max=maxes[motor]
        )
        for name, motor in MOTOR_IDS.items()
    }


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", default="/dev/ttyACM0", help="serial port of the arm (default /dev/ttyACM0)")
    parser.add_argument("--id", default="follower", help="name of the calibration file (default follower)")
    parser.add_argument("--calibration-dir", default=".", help="directory of the calibration file (default .)")
    parser.add_argument("--timeout-ms", type=int, default=20, help="timeout of a single servo request")
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO)

    path = Path(args.calibration_dir) / f"{args.id}.json"
    if path.exists() and input(f"{path} exists, overwrite it? [y/N] ").strip().lower() != "y":
        return
    with st3215_bus.Buses({BUS: args.port}, timeout_ms=args.timeout_ms) as bus:
        motors = calibrate(bus)
    path.parent.mkdir(parents=True, exist_ok=True)
    write_calibration_file(path, motors)
    print(f"Calibration saved to {path}")


if __name__ == "__main__":
    main()
