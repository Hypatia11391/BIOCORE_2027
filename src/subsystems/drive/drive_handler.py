from enum import Enum
from math import pi
from typing import NamedTuple
from collections import deque

from commands2 import Subsystem
from wpimath.kinematics import ChassisSpeeds, SwerveModuleState, SwerveModulePosition
from wpimath.controller import ProfiledPIDController
from wpimath.trajectory import TrapezoidProfile
from wpimath.estimator import SwerveDrive4PoseEstimator3d

from src.subsystems.drive.drive_train_swerve import DriveTrainSwerve


class DummySubsystem(Subsystem):
    pass


class RotationControlModes(Enum):
    VELOCITY_CONTROL = 0
    POSITION_CONTROL = 1


class CommandTypes(Enum):
    CLAIM_COMMAND = 0
    SET_ROTATION_CONTROL_MODE_COMMAND = 1
    DRIVE_TRANSLATION_COMMAND = 2
    DRIVE_TURN_COMMAND = 3
    DRIVE_TURN_TRANSLATION_COMMAND = 4
    DRIVE_CHASSIS_SPEEDS_COMMAND = 5


class ClaimCommand(NamedTuple):
    id: int
    claim_translation: bool = False
    claim_turn: bool = False
    
    command_type: int = CommandTypes.CLAIM_COMMAND.value


class SetRotationControlModeCommand(NamedTuple):
    id: int
    control_mode: RotationControlModes = RotationControlModes.VELOCITY_CONTROL
    
    command_type: int = CommandTypes.SET_ROTATION_CONTROL_MODE_COMMAND.value


class DriveTranslationCommand(NamedTuple):
    """speeds should be in meters per second"""
    
    id: int
    x_speed: float
    y_speed: float
    
    command_type: int = CommandTypes.DRIVE_TRANSLATION_COMMAND.value


class DriveTurnCommand(NamedTuple):
    """turn speed should be in radians per second for turn"""
    
    id: int
    turn_speed: float
    
    command_type: int = CommandTypes.DRIVE_TURN_COMMAND.value


class DriveTurnAndTranslationCommand(NamedTuple):
    """speeds should be in meters per second and radians per second for turn"""
    
    id: int
    x_speed: float
    y_speed: float
    turn_speed: float
    
    command_type: int = CommandTypes.DRIVE_TURN_TRANSLATION_COMMAND.value


class DriveChassisSpeedsCommand(NamedTuple):
    id: int
    chassis_speeds: ChassisSpeeds
    
    command_type: int = CommandTypes.DRIVE_CHASSIS_SPEEDS_COMMAND.value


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
    
    def get_id(self) -> int:
        self.current_id += 1
        
        return self.current_id
    
    def push_command(self, command: ClaimCommand | SetRotationControlModeCommand | DriveTranslationCommand | DriveTurnCommand | DriveTurnAndTranslationCommand | DriveChassisSpeedsCommand) -> None:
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
    
    def set_pose_estimator(self, pose_estimator: SwerveDrive4PoseEstimator3d) -> None:
        self.drive.set_pose_estimator(pose_estimator)
    
    def periodic(self) -> None:
        drive_command_received = False
        
        while len(self.command_buffer) > 0:
            command = self.command_buffer.popleft()
            
            match command.command_type:
                case CommandTypes.CLAIM_COMMAND.value:
                    if command.claim_translation:
                        self.current_translation = command.id
                    
                    if command.claim_turn:
                        self.current_turn = command.id
                
                case CommandTypes.SET_ROTATION_CONTROL_MODE_COMMAND.value:
                    self.rotation_control_mode = command.control_mode
                    
                    if self.rotation_control_mode == RotationControlModes.POSITION_CONTROL:
                        self.rotation_target = self.drive.get_pose_2d().rotation().radians()
                
                case CommandTypes.DRIVE_TRANSLATION_COMMAND.value:
                    if self.current_translation == command.id:
                        self.x_speed = command.x_speed
                        self.y_speed = command.y_speed
                        
                        self.using_chassis_speeds = False
                        drive_command_received = True
                
                case CommandTypes.DRIVE_TURN_COMMAND.value:
                    if self.current_turn == command.id and self.rotation_control_mode == RotationControlModes.VELOCITY_CONTROL:
                        self.turn_speed = command.turn_speed
                        
                        self.using_chassis_speeds = False
                        drive_command_received = True
                
                case CommandTypes.DRIVE_TURN_TRANSLATION_COMMAND.value:
                    if self.current_translation == command.id and self.current_turn == command.id:
                        self.x_speed = command.x_speed
                        self.y_speed = command.y_speed
                        
                        self.using_chassis_speeds = False
                        drive_command_received = True
                        
                        if self.rotation_control_mode == RotationControlModes.VELOCITY_CONTROL:
                            self.turn_speed = command.turn_speed
                
                case CommandTypes.DRIVE_CHASSIS_SPEEDS_COMMAND.value:
                    if self.current_translation == command.id and self.current_turn == command.id:
                        self.chassis_speeds = ChassisSpeeds(
                            command.chassis_speeds.vx,
                            command.chassis_speeds.vy,
                            command.chassis_speeds.omega,
                        )
                        
                        self.using_chassis_speeds = True
                        drive_command_received = True
                        
                        if self.rotation_control_mode == RotationControlModes.POSITION_CONTROL:
                            self.chassis_speeds.omega = 0
        
        if not drive_command_received:
            return
        
        if self.rotation_control_mode == RotationControlModes.POSITION_CONTROL:
            if not self.using_chassis_speeds:
                self.turn_speed = self.rotation_pid_controller.calculate(
                    self.drive.get_pose_2d().rotation().radians(),
                    self.rotation_target,
                )
            else:
                self.chassis_speeds.omega = self.rotation_pid_controller.calculate(
                    self.drive.get_pose_2d().rotation().radians(),
                    self.rotation_target,
                )
        
        if not self.using_chassis_speeds:
            self.chassis_speeds = ChassisSpeeds(self.x_speed, self.y_speed, self.turn_speed)
        
        self.drive.drive(self.chassis_speeds)
