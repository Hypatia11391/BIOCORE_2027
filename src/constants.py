from typing import Final

from wpimath.geometry import Pose3d, Rotation3d, Translation3d
from wpimath.units import kilograms

SPEED_SCALAR: Final[float] = 5
STARTING_POSE: Pose3d = Pose3d(Translation3d(0, 0, 0), Rotation3d(0, 0, 0))  # TODO: Find correct starting pose

ROBOT_MASS: kilograms = 50
