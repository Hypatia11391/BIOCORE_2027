from math import radians as to_radians
from math import degrees as to_degrees

from wpimath.geometry import Rotation2d, Rotation3d
from wpimath.kinematics import ChassisSpeeds
from wpimath.units import radians

from navx import AHRS


class Navx:
    def __init__(self) -> None:
        self.navx = AHRS(AHRS.NavXComType.kMXP_SPI)
        self.zeroed = False
    
    def get_roll_deg(self) -> float:
        return self.navx.getRoll()
    
    def get_pitch_deg(self) -> float:
        return self.navx.getPitch()
    
    def get_heading(self) -> float:
        return -self.navx.getAngle()
    
    def get_2d_rotation(self) -> Rotation2d:
        return self.navx.getRotation2d()
    
    def get_full_rotation(self) -> Rotation3d:
        return Rotation3d(
            to_radians(self.get_roll_deg()),
            to_radians(self.get_pitch_deg()),
            to_radians(self.get_heading()),
        )
    
    def is_calibrating(self) -> bool:
        return self.navx.isCalibrating()
    
    def is_connected(self) -> bool:
        return self.navx.isConnected()
    
    def reset(self) -> None:
        self.navx.reset()
    
    def zero_yaw(self, new_yaw: radians = 0) -> None:
        self.navx.setAngleAdjustment(0.0)
        current_cw_deg = self.navx.getAngle()
        target_cw_deg = -to_degrees(new_yaw)
        self.navx.setAngleAdjustment(target_cw_deg - current_cw_deg)
    
    def get_angle_deg(self) -> float:
        return -self.navx.getAngle()
    
    def get_rate_deg(self) -> float:
        return self.navx.getRate()
    
    def get_angualar_velocity(self) -> float:
        return to_radians(self.navx.getRate())
    
    def get_chassis_speeds(self) -> ChassisSpeeds:
        return ChassisSpeeds(self.navx.getVelocityX(), self.navx.getVelocityY(), self.get_angualar_velocity())
    
    def periodic(self) -> None:
        if not self.zeroed and not self.is_calibrating() and self.is_connected():
            self.zero_yaw()
            self.zeroed = True
