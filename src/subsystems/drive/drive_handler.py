from enum import Enum, auto
from math import pi
from typing import NamedTuple
from collections import deque
from collections.abc import Callable

from commands2 import Subsystem
from wpimath.kinematics import ChassisSpeeds, SwerveModuleState, SwerveModulePosition
from wpimath.trajectory import TrapezoidProfile
from wpimath.controller import ProfiledPIDController
from wpimath.estimator import SwerveDrive4PoseEstimator3d
from wpimath.geometry import Pose3d
from wpimath.units import meters_per_second, radians_per_second

from src.subsystems.drive.drive_train_swerve import DriveTrainSwerve

class DummySubsystem(Subsystem):
    pass


class RotationControlModes(Enum):
    VELOCITY_CONTROL = auto()
    POSITION_CONTROL = auto()


class ClaimCommand(NamedTuple):
    id: int
    claim_translation: bool = False
    claim_turn: bool = False


class SetRotationControlModeCommand(NamedTuple):
    id: int
    control_mode: RotationControlModes = RotationControlModes.VELOCITY_CONTROL


class DriveTranslationCommand(NamedTuple):
    """speeds should be in meters per second"""
    
    id: int
    x_speed: meters_per_second
    y_speed: meters_per_second


class DriveTurnCommand(NamedTuple):
    """turn speed should be in radians per second for turn"""
    
    id: int
    turn_speed: radians_per_second


class DriveTurnAndTranslationCommand(NamedTuple):
    """speeds should be in meters per second and radians per second for turn"""
    
    id: int
    x_speed: meters_per_second
    y_speed: meters_per_second
    turn_speed: radians_per_second


class DriveChassisSpeedsCommand(NamedTuple):
    id: int
    chassis_speeds: ChassisSpeeds


type DriveCommand = (ClaimCommand | SetRotationControlModeCommand | DriveTranslationCommand | DriveTurnCommand | DriveTurnAndTranslationCommand | DriveChassisSpeedsCommand)


class DriveHandler:
    def __init__(self, drive: DriveTrainSwerve):
        self.drive = drive
        
        self.dummy_translation = DummySubsystem()
        self.dummy_turn = DummySubsystem()
        
        self.command_buffer = deque()
        
        self.current_translation = -1
        self.current_turn = -1
        
        self.current_id = 0
        
        self.using_chassis_speeds = False
        
        self.x_speed = 0
        self.y_speed = 0
        self.turn_speed = 0
        self.rotation_target = 0.0
        
        self.chassis_speeds = ChassisSpeeds()
        
        self.rotation_control_mode = RotationControlModes.VELOCITY_CONTROL
        self.rotation_pid_controller = ProfiledPIDController(0.01, 0, 0, TrapezoidProfile.Constraints(pi, 2 * pi))
        self.rotation_pid_controller.enableContinuousInput(-pi, pi)

        self.pose_supplier: Callable[[], Pose3d] | None = None
    
    def get_id(self) -> int:
        self.current_id += 1
        
        return self.current_id
    
    def push_command(self, command: DriveCommand) -> None:
        self.command_buffer.append(command)
    
    def get_dummy_translation(self) -> Subsystem:
        return self.dummy_translation
    
    def get_dummy_turn(self) -> Subsystem:
        return self.dummy_turn
    
    def zero_encoder_distances(self) -> None:
        self.drive.zero_encoder_distances()
    
    def get_relative_speeds(self) -> ChassisSpeeds:
        return self.drive.get_relative_speeds()
    
    def get_module_states(self) -> tuple[SwerveModuleState, SwerveModuleState, SwerveModuleState, SwerveModuleState]:
        return self.drive.get_module_states()
    
    def get_module_positions(self) -> tuple[SwerveModulePosition, SwerveModulePosition, SwerveModulePosition, SwerveModulePosition]:
        return self.drive.get_module_positions()
    
    def set_pose_supplier(self, pose_supplier: Callable[[], Pose3d]) -> None:
        self.pose_supplier = pose_supplier

        self.drive.set_pose_supplier(pose_supplier)
    
    def periodic(self) -> None:
        drive_command_received = False
        
        while len(self.command_buffer) > 0:
            command = self.command_buffer.popleft()
            match command:
                case ClaimCommand(id=cmd_id, claim_translation=claim_trans, claim_turn=claim_turn):
                    if claim_trans:
                        self.current_translation = cmd_id
                    if claim_turn:
                        self.current_turn = cmd_id
                
                case SetRotationControlModeCommand(control_mode=mode):
                    self.rotation_control_mode = mode

                    if self.rotation_control_mode == RotationControlModes.POSITION_CONTROL:
                        if self.pose_supplier is not None:
                            self.rotation_target = self.pose_supplier.get_pose_2d(0).rotation().radians()
                        else:
                            self.rotation_target = 0.0
                
                case DriveTranslationCommand(id=cmd_id, x_speed=vx, y_speed=vy):
                    if self.current_translation == cmd_id:
                        self.x_speed = vx
                        self.y_speed = vy
                        self.using_chassis_speeds = False
                        drive_command_received = True
                
                case DriveTurnCommand(id=cmd_id, turn_speed=omega):
                    if self.current_turn == cmd_id and self.rotation_control_mode == RotationControlModes.VELOCITY_CONTROL:
                        self.turn_speed = omega
                        self.using_chassis_speeds = False
                        drive_command_received = True
                
                case DriveTurnAndTranslationCommand(id=cmd_id, x_speed=vx, y_speed=vy, turn_speed=omega):
                    if self.current_translation == cmd_id and self.current_turn == cmd_id:
                        self.x_speed = vx
                        self.y_speed = vy
                        self.using_chassis_speeds = False
                        drive_command_received = True
                    
                    if self.rotation_control_mode == RotationControlModes.VELOCITY_CONTROL:
                        self.turn_speed = omega
                
                case DriveChassisSpeedsCommand(id=cmd_id, chassis_speeds=speeds):
                    if self.current_translation == cmd_id and self.current_turn == cmd_id:
                        self.chassis_speeds = ChassisSpeeds(
                            speeds.vx,
                            speeds.vy,
                            0.0 if self.rotation_control_mode == RotationControlModes.POSITION_CONTROL else speeds.omega,
                        )
                        self.using_chassis_speeds = True
                        drive_command_received = True
        
        if not drive_command_received:
            return
        
        if self.rotation_control_mode == RotationControlModes.POSITION_CONTROL:
            if not self.using_chassis_speeds:
                if self.pose_supplier is not None:
                    self.turn_speed = self.rotation_pid_controller.calculate(
                        self.pose_supplier.get_pose_2d(1).rotation().radians(),
                        self.rotation_target,
                    )
                else:
                    self.turn_speed = 0
                
            else:
                if self.pose_supplier is not None:
                    self.chassis_speeds.omega = self.rotation_pid_controller.calculate(
                        self.pose_supplier.get_pose_2d(1).rotation().radians(),
                        self.rotation_target,
                    )
                else:
                    self.chassis_speeds.omega = 0
        
        if not self.using_chassis_speeds:
            self.chassis_speeds = ChassisSpeeds(self.x_speed, self.y_speed, self.turn_speed)
        
        self.drive.drive(self.chassis_speeds)
