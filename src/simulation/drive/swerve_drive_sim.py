from dataclasses import dataclass
import numpy as np


class SwerveDriveState:
    def __init__(self, state: np.ndarray | None = None):
        self.state_np = np.zeros(14) if state is None else state.flatten()
    
    def wheel_positions(self):
        return self.state_np[0:4]
    
    def wheel_rotations(self):
        return self.state_np[4:8]
    
    def pose(self):
        return self.state_np[8:11]
    
    def yaw(self):
        return self.state_np[10]
    
    def wheel_speeds(self):
        return self.state_np[11:15]
    
    def wheel_omegas(self):
        return self.state_np[15:19]
    
    def field_oriented_chassis_speeds(self):
        return self.state_np[19:22]
    
    def robot_relative_chassis_speeds(self):
        speeds = ChassisSpeeds.fromFieldRelativeSpeeds(ChassisSpeeds(*self.field_oriented_chassis_speeds()), self.yaw())
        return np.array([speeds.vx, speeds.vy, speeds.omega])
    
    def speeds(self):
        return self.state_np[7:14]
    
    def as_matrix(self):
        return self.state_np[:, None]


@dataclass
class SwerveDriveParams:
    drive_motor_A: np.ndarray[4, np.float64]
    drive_motor_B: np.ndarray[4, np.float64]
    steering_motor_A: np.ndarray[4, np.float64]
    steering_motor_B: np.ndarray[4, np.float64]
    
    drive_static_friction: np.ndarray[(4,2), np.float64]
    drive_dynamic_fricton: np.ndarray[(4,2), np.float64]
    drive_viscous_friction: np.ndarray[(4,2), np.float64]
    drive_rolling_friction: np.ndarray[4, np.float64]
    drive_rolling_viscous_friction: np.ndarray[4, np.float64]
    steering_static_friction: np.ndarray[4, np.float64]
    steering_dynamic_friction: np.ndarray[4, np.float64]
    steering_viscous_friction: np.ndarray[4, np.float64]


def rotate(vector: np.ndarray, angle: float):
    s,c = np.sin(angle), np.cos(angle)
    mat = np.array([[c,-s],[s,c]]).T
    return vector @ mat


class SwerveDriveSim:
    def __init__(self, params: SwerveDriveParams):
        self.params = params
    
    def derivatives(self, state: SwerveDriveState, inputs: np.ndarray):
        
    
    def step(self, dt: float, motor_inputs: list | np.ndarray):
        self.state = DriveState(RK4(self._full_derivatives, self.state.as_matrix(), np.array(motor_inputs)[:, None], dt))
