from typing import Final

from wpimath.geometry import Translation2d
from wpimath.units import meters, meters_per_second
from pathplannerlib.controller import PIDConstants, PPHolonomicDriveController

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
WHEEL_RADIUS: meters = 0.1016

FL_LOCATION: Translation2d = Translation2d(0.78, 0.885)
FR_LOCATION: Translation2d = Translation2d(0.78, -0.885)
RL_LOCATION: Translation2d = Translation2d(-0.78, 0.885)
RR_LOCATION: Translation2d = Translation2d(-0.78, -0.885)

# Phoenix 6 CANcoder magnet offsets are measured in rotations.
FL_CANCODER_OFFSET: float = 0
FR_CANCODER_OFFSET: float = 0
RL_CANCODER_OFFSET: float = 0
RR_CANCODER_OFFSET: float = 0

DRIVE_K_P: float = 0
DRIVE_K_I: float = 0
DRIVE_K_D: float = 0

DRIVE_K_S: float = 0.6
DRIVE_K_V: float = 1.5
DRIVE_K_A: float = 0.2

TURN_K_P: float = 0  # If having turning issues increase
TURN_K_I: float = 0
TURN_K_D: float = 0

TURN_K_S: float = 0.6
TURN_K_V: float = 0.1
TURN_K_A: float = 0.02

PATH_PLANNER_DRIVE_CONTROLLER: PPHolonomicDriveController = PPHolonomicDriveController(
    PIDConstants(0.0, 0.0, 0.0),
    PIDConstants(0.0, 0.0, 0.0),
)

MAX_LINEAR_SPEED: meters_per_second = 5
TURN_MAX_VELOCITY: float = 5
TURN_MAX_ACCELERATION: float = 3.0
