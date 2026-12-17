import src.subsystems.drive.swerve_constants as consts
from src.subsystems.drive.swerve_module import SwerveModule
from src.navx.navx import Navx

from wpimath.kinematics import ChassisSpeeds, SwerveDrive4Kinematics, SwerveModuleState, SwerveModulePosition
from wpimath.geometry import Pose2d, Pose3d
from wpimath.estimator import SwerveDrive4PoseEstimator3d
from commands2 import Subsystem
from pathplannerlib.auto import AutoBuilder
from pathplannerlib.config import RobotConfig
from pathplannerlib.util import DriveFeedforwards
from wpilib import DriverStation, RobotBase

from typing import override


class DriveTrainSwerve(Subsystem):
    def __init__(self, navx: Navx, kinematics: SwerveDrive4Kinematics, pose_estimator: SwerveDrive4PoseEstimator3d | None = None) -> None:
        self.pose_estimator = pose_estimator
        self.navx = navx
        self.kinematics = kinematics
        
        self.fl_module = SwerveModule(
            consts.FL_DRIVE_ID,
            consts.FL_TURN_ID,
            consts.FL_CANCODER_ID,
            consts.FL_CANCODER_OFFSET,
        )
        
        self.fr_module = SwerveModule(
            consts.FR_DRIVE_ID,
            consts.FR_TURN_ID,
            consts.FR_CANCODER_ID,
            consts.FR_CANCODER_OFFSET,
        )
        
        self.rl_module = SwerveModule(
            consts.RL_DRIVE_ID,
            consts.RL_TURN_ID,
            consts.RL_CANCODER_ID,
            consts.RL_CANCODER_OFFSET,
        )
        
        self.rr_module = SwerveModule(
            consts.RR_DRIVE_ID,
            consts.RR_TURN_ID,
            consts.RR_CANCODER_ID,
            consts.RR_CANCODER_OFFSET,
        )
        
        config = RobotConfig.fromGUISettings()
        
        def path_planner_drive(chassis_speeds: ChassisSpeeds, drive_feedforwards: DriveFeedforwards):
            self.drive(chassis_speeds)  # NOTE: In the future if use pathplanner to run choreo paths, might be good to also use feedforwards because choreo outputs target force vectors so chassis speeds is just a conversion kind of
        
        AutoBuilder.configure(
            lambda: self.get_pose_2d(),
            lambda pose: self.pose_estimator.resetPose(Pose3d(pose)) if self.pose_estimator is not None else None,
            lambda: self.kinematics.toChassisSpeeds(self.get_module_states()),
            path_planner_drive,
            consts.PATH_PLANNER_DRIVE_CONTROLLER,
            config,
            lambda: DriverStation.getAlliance() == DriverStation.Alliance.kRed,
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
    
    def drive(self, chassis_speeds: ChassisSpeeds, field_relative=False) -> None:
        if field_relative:
            chassis_speeds = ChassisSpeeds.fromFieldRelativeSpeeds(
                chassis_speeds,
                self.get_pose_3d().rotation().toRotation2d(),
            )
        
        module_states = self.kinematics.toSwerveModuleStates(chassis_speeds)
        self.kinematics.desaturateWheelSpeeds(module_states, consts.MAX_LINEAR_SPEED)
        
        self.fl_module.setDesiredState(module_states[0])
        self.fr_module.setDesiredState(module_states[1])
        self.rl_module.setDesiredState(module_states[2])
        self.rr_module.setDesiredState(module_states[3])
    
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
        signals_ok = all((
            self.fl_module.refresh_signals(),
            self.fr_module.refresh_signals(),
            self.rl_module.refresh_signals(),
            self.rr_module.refresh_signals(),
        ))
        
        if not signals_ok:
            return
        
        if self.pose_estimator is not None:
            self.pose_estimator.update(self.navx.get_full_rotation(), self.get_module_positions())
            print(self.pose_estimator.getEstimatedPosition())
        
        if RobotBase.isSimulation():
            self.fl_module.update_sim()
            self.fr_module.update_sim()
            self.rl_module.update_sim()
            self.rr_module.update_sim()
