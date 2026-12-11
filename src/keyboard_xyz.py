"""Incremental SO-101 Cartesian control in the URDF base frame."""

import argparse
import curses
from pathlib import Path
import sys
from time import monotonic

import numpy as np

from cartesian_jog import JOINTS, KEYS, MAX_JOINT_STEP_DEG, jog, position
from robot import Robot

def control(screen, robot, follower, step_mm):
    screen.timeout(100)
    angles = dict.fromkeys(robot.movable, 0.0)
    arm_joints = (*JOINTS, "wrist_roll")
    message = "Ready"
    next_move = 0.0
    while True:
        if follower is not None:
            observed = follower.get_observation()
            angles.update({name: np.deg2rad(observed[f"{name}.pos"]) for name in arm_joints})
            if not all(np.isfinite(angles[name]) for name in arm_joints):
                raise ValueError("Invalid joint position received from SO-101.")

        x, y, z = position(robot, angles) * 1000
        lines = [
            "SO-101 hardware" if follower is not None else "SO-101 offline kinematics",
            f"Base XYZ (mm)   X {x:+8.2f}   Y {y:+8.2f}   Z {z:+8.2f}",
            f"W/S +X/-X   A/D +Y/-Y   R/F +Z/-Z   Step {step_mm:g} mm",
            "Q or Esc: quit",
            message,
        ]
        screen.erase()
        height, width = screen.getmaxyx()
        for row, line in enumerate(lines[:height]):
            screen.addnstr(row, 0, line, width - 1)
        screen.refresh()

        key = screen.getch()
        if key in (ord("q"), ord("Q"), 27):
            return
        if not 0 <= key < 128:
            continue
        movement = KEYS.get(chr(key).lower())
        if movement is None or monotonic() < next_move:
            continue
        next_move = monotonic() + 0.1
        axis, sign = movement
        solution = jog(robot, angles, axis, sign * step_mm / 1000)
        if solution is None:
            message = "Step rejected: unreachable within the joint limits for one step."
            continue
        if follower is None:
            angles.update(solution)
        else:
            follower.send_action({f"{name}.pos": float(np.rad2deg(value))
                                  for name, value in solution.items()})
        message = "Step commanded" if follower is not None else "Step applied"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--step-mm", type=float, default=2.0, help="Cartesian step, 0.5 to 5 mm")
    parser.add_argument("--port", help="SO-101 serial port. Omit to run offline.")
    parser.add_argument("--robot-id", help="Existing LeRobot follower calibration ID")
    parser.add_argument("--calibration-dir", type=Path, help="Override LeRobot's calibration directory")
    args = parser.parse_args()
    if not 0.5 <= args.step_mm <= 5:
        parser.error("--step-mm must be between 0.5 and 5")
    if args.port and not args.robot_id:
        parser.error("--port requires --robot-id")
    if not args.port and (args.robot_id or args.calibration_dir):
        parser.error("--robot-id and --calibration-dir require --port")
    if not sys.stdin.isatty() or not sys.stdout.isatty():
        parser.error("Run in an interactive terminal.")

    robot = Robot()
    if not args.port:
        curses.wrapper(control, robot, None, args.step_mm)
        return

    try:
        from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
    except ImportError as error:
        parser.exit(1, f"Unable to import LeRobot's SO-101 driver: {error}\n")
    follower = SO101Follower(SO101FollowerConfig(
        port=args.port, id=args.robot_id, calibration_dir=args.calibration_dir,
        use_degrees=True, max_relative_target=MAX_JOINT_STEP_DEG,
    ))
    if not follower.calibration:
        parser.exit(1, "No saved SO-101 calibration found for the specified robot ID.\n")
    try:
        follower.connect(calibrate=False)
        if not follower.is_calibrated:
            parser.exit(1, "SO-101 motor calibration differs from the saved calibration.\n")
        curses.wrapper(control, robot, follower, args.step_mm)
    finally:
        if follower.is_connected:
            follower.disconnect()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
