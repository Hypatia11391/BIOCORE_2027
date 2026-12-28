from typing import Final

from wpimath.geometry import Translation2d
from wpimath.units import meters, meters_per_second, kilogram_square_meters, amperes, ohms
from pathplannerlib.controller import PIDConstants, PPHolonomicDriveController

from src.constants import ROBOT_MASS

FL_DRIVE_ID: int = 1
FL_TURN_ID: int = 2
FL_CANCODER_ID: int = 3

FR_DRIVE_ID: int = 4
FR_TURN_ID: int = 5
FR_CANCODER_ID: int = 6

RL_DRIVE_ID: int = 7
RL_TURN_ID: int = 8
RL_CANCODER_ID: int = 9

RR_DRIVE_ID: int = 10
RR_TURN_ID: int = 11
RR_CANCODER_ID: int = 12

DRIVE_GEAR_RATIO: float = 6.02681
TURN_GEAR_RATIO: float = 26.09
WHEEL_RADIUS: meters = 0.0508
WHEEL_DIAMETER: meters = WHEEL_RADIUS * 2

FL_LOCATION: Translation2d = Translation2d(0.39, 0.4425)
FR_LOCATION: Translation2d = Translation2d(0.39, -0.4425)
RL_LOCATION: Translation2d = Translation2d(-0.39, 0.4425)
RR_LOCATION: Translation2d = Translation2d(-0.39, -0.4425)

# Phoenix 6 CANcoder magnet offsets are measured in rotations.
FL_CANCODER_OFFSET: float = -0.18
FR_CANCODER_OFFSET: float = -0.705
RL_CANCODER_OFFSET: float = -0.6433
RR_CANCODER_OFFSET: float = 0.0791

DRIVE_K_P: float = 0.0
DRIVE_K_I: float = 0.0
DRIVE_K_D: float = 0.0

DRIVE_K_S: float = 0.6
DRIVE_K_V: float = 1.5
DRIVE_K_A: float = 0.2

DRIVE_K_G: float = 0.0

TURN_K_P: float = 10.0
TURN_K_I: float = 0.0
TURN_K_D: float = 1.0

TURN_K_S: float = 0.0
TURN_K_V: float = 0.0
TURN_K_A: float = 0.0

TURN_K_G: float = 0.0

PATH_PLANNER_DRIVE_CONTROLLER: PPHolonomicDriveController = PPHolonomicDriveController(
    PIDConstants(0.0, 0.0, 0.0),
    PIDConstants(0.0, 0.0, 0.0),
)

MAX_LINEAR_SPEED: meters_per_second = 5  # Just a guess for now

DRIVE_STALL_CURRENT: amperes = 366
DRIVE_RESISTANCE: ohms = 12 / DRIVE_STALL_CURRENT

DRIVE_J: kilogram_square_meters = (1 / 4) * ROBOT_MASS * WHEEL_RADIUS * WHEEL_RADIUS
TURN_J: kilogram_square_meters = 0.004  # Just a guess for now
