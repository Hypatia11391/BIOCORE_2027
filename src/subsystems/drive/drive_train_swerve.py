from typing import override
import traceback

from wpimath.kinematics import ChassisSpeeds, SwerveDrive4Kinematics, SwerveModuleState, SwerveModulePosition
from wpimath.geometry import Pose2d, Pose3d
from wpimath.estimator import SwerveDrive4PoseEstimator3d
from wpimath.units import volts
from commands2 import Subsystem
from pathplannerlib.auto import AutoBuilder
from pathplannerlib.config import RobotConfig
from pathplannerlib.util import DriveFeedforwards
from wpilib import DriverStation, RobotBase, Field2d

import src.subsystems.drive.swerve_constants as consts
from src.subsystems.drive.swerve_module import SwerveModule
from src.navx.navx import Navx


class DriveTrainSwerve(Subsystem):
    def __init__(self, navx: Navx, kinematics: SwerveDrive4Kinematics, field: Field2d, pose_estimator: SwerveDrive4PoseEstimator3d | None = None) -> None:
        self.pose_estimator = pose_estimator
        self.navx = navx
        self.kinematics = kinematics
        self.field = field
        
        self.fl_module = SwerveModule(
            "swerve-module",
            consts.FL_DRIVE_ID,
            consts.FL_TURN_ID,
            consts.FL_CANCODER_ID,
            consts.FL_CANCODER_OFFSET,
        )
        
        self.fr_module = SwerveModule(
            "swerve-module",
            consts.FR_DRIVE_ID,
            consts.FR_TURN_ID,
            consts.FR_CANCODER_ID,
            consts.FR_CANCODER_OFFSET,
        )
        
        self.rl_module = SwerveModule(
            "swerve-module",
            consts.RL_DRIVE_ID,
            consts.RL_TURN_ID,
            consts.RL_CANCODER_ID,
            consts.RL_CANCODER_OFFSET,
        )
        
        self.rr_module = SwerveModule(
            "swerve-module",
            consts.RR_DRIVE_ID,
            consts.RR_TURN_ID,
            consts.RR_CANCODER_ID,
            consts.RR_CANCODER_OFFSET,
        )
        
        config = RobotConfig.fromGUISettings()
        
        def pathplanner_drive(chassis_speeds: ChassisSpeeds, drive_feedforwards: DriveFeedforwards):
            amps_feedforwards = drive_feedforwards.torqueCurrentsAmps
            
            if len(amps_feedforwards) != 4:
                print(f"Feed forwards from pathplanner only have wheels = {len(drive_feedforwards.robotRelativeForcesXNewtons)}")
                self.drive(chassis_speeds)
            
            volts_feedforwards = (
                amps_feedforwards[0] * consts.DRIVE_RESISTANCE,
                amps_feedforwards[1] * consts.DRIVE_RESISTANCE,
                amps_feedforwards[2] * consts.DRIVE_RESISTANCE,
                amps_feedforwards[3] * consts.DRIVE_RESISTANCE,
            )
            
            print(f"Pathplanner Drive:\n\t{chassis_speeds = }\n\t{volts_feedforwards = }\n\t{self.get_relative_speeds() = }")
            
            self.field.getObject("target-velocity").setPose(Pose2d(chassis_speeds.vx, chassis_speeds.vy, chassis_speeds.omega))
            
            self.drive(chassis_speeds, voltage_feedforwards=volts_feedforwards)
        
        def pathplanner_zero_pose(pose: Pose2d) -> None:
            if self.pose_estimator is not None:
                self.pose_estimator.resetPose(Pose3d(pose))
            self.pending_simuation_robot_pose_zero = Pose3d(pose)
        
        AutoBuilder.configure(
            lambda: self.get_pose_2d(),
            pathplanner_zero_pose,
            lambda: self.kinematics.toChassisSpeeds(self.get_module_states()),
            pathplanner_drive,
            consts.PATH_PLANNER_DRIVE_CONTROLLER,
            config,
            lambda: DriverStation.getAlliance() != DriverStation.Alliance.kRed,
            Subsystem(),
        )
        
        self.module_states = (
            SwerveModuleState(),
            SwerveModuleState(),
            SwerveModuleState(),
            SwerveModuleState(),
        )
        
        self.module_positions = (
            SwerveModulePosition(),
            SwerveModulePosition(),
            SwerveModulePosition(),
            SwerveModulePosition(),
        )
        
        if RobotBase.isSimulation():
            self.pending_simuation_robot_pose_zero: Pose3d | None = None
    
    def drive(
            self,
            chassis_speeds: ChassisSpeeds,
            voltage_feedforwards: tuple[volts, volts, volts, volts] = (0, 0, 0, 0),
            field_relative=False,
    ) -> None:
        if field_relative:
            chassis_speeds = ChassisSpeeds.fromFieldRelativeSpeeds(
                chassis_speeds,
                self.get_pose_3d().rotation().toRotation2d(),
            )
        
        module_states = self.kinematics.toSwerveModuleStates(chassis_speeds)
        self.kinematics.desaturateWheelSpeeds(module_states, consts.MAX_LINEAR_SPEED)
        
        self.fl_module.setDesiredState(module_states[0], voltage_feedforwards[0])
        self.fr_module.setDesiredState(module_states[1], voltage_feedforwards[1])
        self.rl_module.setDesiredState(module_states[2], voltage_feedforwards[2])
        self.rr_module.setDesiredState(module_states[3], voltage_feedforwards[3])
    
    def get_module_states(self) -> tuple[SwerveModuleState, SwerveModuleState, SwerveModuleState, SwerveModuleState]:
        self.fl_module.update_state_inplace(self.module_states[0])
        self.fr_module.update_state_inplace(self.module_states[1])
        self.rl_module.update_state_inplace(self.module_states[2])
        self.rr_module.update_state_inplace(self.module_states[3])
        
        return self.module_states
    
    def get_module_positions(self) -> tuple[SwerveModulePosition, SwerveModulePosition, SwerveModulePosition, SwerveModulePosition]:
        self.fl_module.update_position_inplace(self.module_positions[0])
        self.fr_module.update_position_inplace(self.module_positions[1])
        self.rl_module.update_position_inplace(self.module_positions[2])
        self.rr_module.update_position_inplace(self.module_positions[3])
        
        return self.module_positions
    
    def get_relative_speeds(self) -> ChassisSpeeds:
        return self.kinematics.toChassisSpeeds(self.get_module_states())
    
    def get_pose_3d(self) -> Pose3d:
        if self.pose_estimator is None:
            return Pose3d()
        
        else:
            return self.pose_estimator.getEstimatedPosition()
    
    def get_pose_2d(self) -> Pose2d:
        return self.get_pose_3d().toPose2d()
    
    def zero_encoder_distances(self) -> None:
        self.fl_module.zero_encoder_distance()
        self.fr_module.zero_encoder_distance()
        self.rl_module.zero_encoder_distance()
        self.rr_module.zero_encoder_distance()
    
    def set_pose_estimator(self, pose_estimator: SwerveDrive4PoseEstimator3d) -> None:
        self.pose_estimator = pose_estimator
    
    @override
    def periodic(self) -> None:
        if self.pose_estimator is not None:
            self.pose_estimator.update(self.navx.get_full_rotation(), self.get_module_positions())
        
        self.fl_module.periodic()
        self.fr_module.periodic()
        self.rl_module.periodic()
        self.rr_module.periodic()
