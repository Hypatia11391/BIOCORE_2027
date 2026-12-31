from typing import Final

from wpimath.geometry import Pose3d, Rotation3d, Translation3d
from wpimath.units import kilograms, meters_per_second

MAX_TELOP_SPEED: meters_per_second = 2.0
STARTING_POSE: Pose3d = Pose3d(Translation3d(0, 0, 0), Rotation3d(0, 0, 0))  # TODO: Find correct starting pose

ROBOT_MASS: kilograms = 50
