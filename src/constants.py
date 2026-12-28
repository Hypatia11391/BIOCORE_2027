from typing import Final

from wpimath.geometry import Pose3d, Rotation3d, Translation3d

import numpy as np
from wpimath.units import kilograms, meters_per_second

MAX_TELOP_SPEED: meters_per_second = 0.3
STARTING_POSE: Pose3d = Pose3d(Translation3d(0, 0, 0), Rotation3d(0, 0, 0))  # TODO: Find correct starting pose

ROBOT_POSES_IN_CAMERA = np.array([[[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]])

#_TEMP_ANGULAR_POSE_UNCERTAINTY_VISION_ = 0.0349066 # (= 2 deg) This is a temporary hard coded estimate for angular pose uncertainty

ROBOT_MASS: kilograms = 50
